/*
 * ============================================================================
 * SISTEM CHOOPER — ESP32 RTOS Edition
 * ============================================================================
 * Board     : ESP32 (Arduino Core v3.0.0)
 * RTOS      : FreeRTOS (built-in ESP-IDF)
 *
 * TASK MAP:
 *  TaskRPM   Core1 Prio5  1ms   — ISR data → hitung RPM (EMA)
 *  TaskPID   Core1 Prio4  100ms — PID compute → setPWM, eksekusi command
 *  TaskUI    Core0 Prio3  50ms  — Keypad + switch scan, LCD update
 *
 * HARDWARE:
 *  GPIO 21 → SDA (LCD + Keypad I2C)
 *  GPIO 22 → SCL (LCD + Keypad I2C)
 *  GPIO 26 → Motor PWM
 *  GPIO 27 → Sensor Pulse RPM (FALLING ISR)
 *  GPIO 18 → Start Switch (active LOW, INPUT_PULLUP) — toggle start/stop
 *  GPIO 19 → Emergency Switch (active LOW, INPUT_PULLUP)
 *
 * FLOW:
 *  STOP → [START sw] → RUN (tanpa batas waktu, PID/MANUAL)
 *  RUN  → [START sw] → STOP
 *  RUN  → [ESTOP LOW] → PAUSE
 *  PAUSE → [ESTOP HIGH] → EMERG_MENU (*=STOP, #=RESUME)
 *
 * KEYPAD (saat STOP):
 *  A = input setpoint RPM
 *  B = input PWM manual
 *  C = toggle AUTO / MANUAL mode
 *
 * LIBRARY:
 *  LiquidCrystal I2C (Frank de Brabander)
 *  PCF8574 (Renzo Mischianti)
 *  PID_v1 (Brett Beauregard)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <PCF8574.h>
#include <PID_v1.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// ==================== PIN ====================
#define SDA_PIN    21
#define SCL_PIN    22
#define MOTOR_PIN  26
#define PULSE_PIN  27
#define START_PIN  18
#define ESTOP_PIN  19

// ==================== I2C ADDR ====================
#define LCD_ADDR    0x27
#define KEYPAD_ADDR 0x20

// ==================== PWM ====================
#define PWM_FREQ  5000
#define PWM_RES   10        // 10-bit → 0–1023
#define PWM_MIN   190       // minimum agar motor tidak stall saat spinup
#define PWM_MAX   1023

// ==================== RPM ====================
#define PULSE_PER_REV  2
#define DEBOUNCE_US    3000      // 3ms — aman s.d. ~5000 RPM, margin >6× di MAX_RPM 1500
#define RPM_TIMEOUT_US 1500000
#define RPM_CALIB_DEF  2.0f    // hasil kalibrasi: tacho 682 vs LCD 400 (1.34 × 682/400)
// Adaptive EMA: α besar saat transien (responsif), α kecil saat steady (smooth)
#define RPM_EMA_FAST   0.40f     // |err| > THR_HI  — spinup/deselerasi
#define RPM_EMA_MED    0.12f     // THR_LO < |err| ≤ THR_HI
#define RPM_EMA_SLOW   0.03f     // |err| ≤ THR_LO  — steady-state, smoothing sangat kuat
#define RPM_ERR_THR_HI 100.0f    // ambang transien besar (RPM)
#define RPM_ERR_THR_LO 40.0f     // ambang transien kecil (RPM)
#define RPM_MEDIAN_N   5         // ukuran window median filter (ganjil, 3/5/7)
// Pre-filter outlier: tolak sample yang lonjakannya tidak masuk akal vs nilai filter
#define RPM_OUTLIER_THR 150.0f   // |raw - filtered| > 150 RPM dianggap noise
#define RPM_OUTLIER_MAX 3        // setelah N reject beruntun, paksa accept (motor mungkin benar-benar berubah)
#define RPM_OUTLIER_MIN_FILT 50.0f // outlier check baru aktif setelah filter mencapai >50 RPM (lewati spinup)

// ==================== LIMIT ====================
#define MIN_RPM        100
#define MAX_RPM        1500      // kapasitas motor: PWM 1000 ≈ 1500 RPM
#define HYSTERESIS_RPM 50

// ==================== DEFAULT ====================
#define DEFAULT_RPM 300
// Tuning PID disesuaikan untuk filter RPM yang ber-lag (median+adaptive EMA).
// Dengan delay 200ms-2s di steady-state, gain dibuat konservatif supaya tidak
// over-correct pada data yang stale. Kd=0 karena derivative pada sinyal yang
// sudah di-smooth tidak reliable + rentan amplify noise transisi mode filter.
#define DEFAULT_KP  1.2
#define DEFAULT_KI  0.25
#define DEFAULT_KD  0.0
#define PID_SAMPLE_MS 200          // sample time PID; diset >= lag transient filter

// ==================== WIFI / WEB ====================
// STA mode — connect ke router yang sama dengan proyek bintang
#define WIFI_SSID     "Biznet"
#define WIFI_PASSWORD "12345678"
#define WIFI_TIMEOUT_S 10              // detik tunggu connect sebelum dianggap gagal
#define MDNS_HOSTNAME "raaf"           // akses via http://raaf.local
#define WEB_PORT       80

// ==================== KEYPAD ====================
#define ROWS 4
#define COLS 4
static const char KEYS[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};
static byte rowPins[ROWS] = {4, 5, 6, 7};
static byte colPins[COLS] = {0, 1, 2, 3};

// ==================== ENUMS ====================
enum SysState   { ST_STOP, ST_RUN, ST_PAUSE };
enum PendingCmd { CMD_NONE, CMD_START, CMD_STOP, CMD_RESUME, CMD_RESTART };
enum CtrlMode   { MODE_AUTO, MODE_MANUAL };

// ============================================================
// SHARED STATE — semua akses wajib pakai xMutexState
// ============================================================
struct SystemState {
  float      current_rpm;
  int        current_pwm;
  int        setpoint_rpm;
  double     kp, ki, kd;
  SysState   state;
  bool       setpoint_achieved;
  bool       estop_active;
  PendingCmd pending_cmd;
  CtrlMode   ctrl_mode;
  int        manual_pwm;
  float      calib_rpm;
};

static SystemState       g_sys;
static SemaphoreHandle_t xMutexState;

// ==================== ISR DATA ====================
// Period diakumulasi sepanjang PULSE_PER_REV pulse → 1 commit = 1 putaran penuh.
// Menghilangkan jitter akibat magnet/slot encoder yang tidak persis sama jaraknya.
static volatile unsigned long isr_last_us    = 0;
static volatile unsigned long isr_rev_period = 0;   // total period 1 putaran penuh (µs)
static volatile unsigned long isr_accum      = 0;   // akumulasi period sementara
static volatile uint8_t       isr_pulse_idx  = 0;   // counter pulse dalam revolusi berjalan
static volatile bool          isr_new_data   = false;

// ==================== OBJECTS ====================
static LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);
static PCF8574           pcf(KEYPAD_ADDR);
static Preferences       prefs;
static WebServer         server(WEB_PORT);

static double pid_input  = 0;
static double pid_output = 0;
static double pid_setpt  = 0;
static PID    pidCtrl(&pid_input, &pid_output, &pid_setpt,
                      DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, DIRECT);

// ==================== HELPER MACROS ====================
#define SNAP_BEGIN() \
  SystemState snap; \
  xSemaphoreTake(xMutexState, portMAX_DELAY); \
  snap = g_sys; \
  xSemaphoreGive(xMutexState)

#define SYS_WRITE(field, val) \
  xSemaphoreTake(xMutexState, portMAX_DELAY); \
  g_sys.field = (val); \
  xSemaphoreGive(xMutexState)

// ============================================================
// ISR — IRAM_ATTR, seminimal mungkin
// ============================================================
void IRAM_ATTR pulseISR() {
  unsigned long now  = micros();
  unsigned long diff = now - isr_last_us;
  if (diff < DEBOUNCE_US) return;
  // Skip pulse pertama setelah boot/timeout — tidak ada referensi waktu valid.
  if (isr_last_us != 0) {
    isr_accum += diff;
    if (++isr_pulse_idx >= PULSE_PER_REV) {
      isr_rev_period = isr_accum;
      isr_accum      = 0;
      isr_pulse_idx  = 0;
      isr_new_data   = true;
    }
  }
  isr_last_us = now;
}

// ============================================================
// PWM helper — panggil dari TaskPID saja
// ============================================================
static void hw_setPWM(int pwm) {
  pwm = constrain(pwm, 0, PWM_MAX);
  ledcWrite(MOTOR_PIN, pwm);
  SYS_WRITE(current_pwm, pwm);
}

// ============================================================
// TASK 1: TaskRPM  (Core1, Prio5, 1ms)
// ============================================================
static void TaskRPM(void* pvParam) {
  float   rpm_filtered = 0.0f;
  float   med_buf[RPM_MEDIAN_N] = {0};         // median filter ring
  uint8_t med_count             = 0;
  uint8_t outlier_count         = 0;           // counter reject beruntun

  while (true) {
    xSemaphoreTake(xMutexState, portMAX_DELAY);
    float calib = g_sys.calib_rpm;
    xSemaphoreGive(xMutexState);

    noInterrupts();
    bool          nd = isr_new_data;
    unsigned long p  = isr_rev_period;
    unsigned long t  = isr_last_us;
    if (nd) isr_new_data = false;
    interrupts();

    if (micros() - t > RPM_TIMEOUT_US) {
      // Motor berhenti → reset agar pulse berikutnya mulai akumulasi dari nol
      rpm_filtered  = 0.0f;
      med_count     = 0;
      outlier_count = 0;
      for (int i = 0; i < RPM_MEDIAN_N; i++) med_buf[i] = 0.0f;
      noInterrupts();
      isr_accum     = 0;
      isr_pulse_idx = 0;
      isr_last_us   = 0;
      interrupts();
    } else if (nd && p > 0) {
      // p = waktu 1 putaran penuh → RPM = 60_000_000 / p
      float rpm_raw = (60000000.0f / (float)p) * calib;

      // ── Pre-filter: tolak sample yang tidak masuk akal ──
      bool reject = false;
      if (rpm_raw > MAX_RPM * 1.5f) {
        reject = true;                          // di atas batas fisik motor
      } else if (rpm_filtered > RPM_OUTLIER_MIN_FILT &&
                 fabsf(rpm_raw - rpm_filtered) > RPM_OUTLIER_THR &&
                 outlier_count < RPM_OUTLIER_MAX) {
        reject = true;                          // lonjakan abnormal dari nilai stabil
        outlier_count++;
      }

      // Sample diterima → lanjut ke median + EMA. Kalau ditolak, biarkan
      // rpm_filtered tetap di nilai terakhir (tidak ada update).
      if (!reject) {
        outlier_count = 0;

        // ── Stage 1: Median filter (buang outlier sampai (N-1)/2 sample beruntun) ──
        for (int i = RPM_MEDIAN_N - 1; i > 0; i--) med_buf[i] = med_buf[i - 1];
        med_buf[0] = rpm_raw;
        float median;
        if (med_count < RPM_MEDIAN_N - 1) {
          med_count++;
          median = rpm_raw;          // belum cukup data — pakai raw
        } else {
          // Insertion sort kecil pada buffer copy → ambil elemen tengah
          float tmp[RPM_MEDIAN_N];
          for (int i = 0; i < RPM_MEDIAN_N; i++) tmp[i] = med_buf[i];
          for (int i = 1; i < RPM_MEDIAN_N; i++) {
            float v = tmp[i];
            int j = i;
            while (j > 0 && tmp[j - 1] > v) { tmp[j] = tmp[j - 1]; j--; }
            tmp[j] = v;
          }
          median = tmp[RPM_MEDIAN_N / 2];
        }

        // ── Stage 2: Adaptive EMA (responsif saat transien, smooth saat steady) ──
        if (rpm_filtered < 1.0f) {
          rpm_filtered = median;     // inisialisasi pertama
        } else {
          float err = fabsf(median - rpm_filtered);
          float alpha = (err > RPM_ERR_THR_HI) ? RPM_EMA_FAST
                      : (err > RPM_ERR_THR_LO) ? RPM_EMA_MED
                                               : RPM_EMA_SLOW;
          rpm_filtered = alpha * median + (1.0f - alpha) * rpm_filtered;
        }
      }
    }

    xSemaphoreTake(xMutexState, portMAX_DELAY);
    g_sys.current_rpm = rpm_filtered;
    xSemaphoreGive(xMutexState);

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// ============================================================
// TASK 2: TaskPID  (Core1, Prio4, 100ms)
// ============================================================
static void TaskPID(void* pvParam) {
  double   prev_kp = -1, prev_ki = -1, prev_kd = -1;
  CtrlMode prev_ctrl_mode = MODE_AUTO;

  while (true) {
    SNAP_BEGIN();

    // ── Eksekusi pending command ───────────────────────────
    if (snap.pending_cmd != CMD_NONE) {
      PendingCmd cmd = snap.pending_cmd;
      xSemaphoreTake(xMutexState, portMAX_DELAY);
      g_sys.pending_cmd = CMD_NONE;
      xSemaphoreGive(xMutexState);

      switch (cmd) {
        case CMD_START:
          if (snap.estop_active) break;
          hw_setPWM(0);
          if (snap.ctrl_mode == MODE_AUTO) {
            pid_setpt  = snap.setpoint_rpm;
            pid_input  = snap.current_rpm;
            pid_output = 0;
            pidCtrl.SetMode(AUTOMATIC);
            pidCtrl.SetTunings(snap.kp, snap.ki, snap.kd, P_ON_M);
            prev_kp = snap.kp; prev_ki = snap.ki; prev_kd = snap.kd;
            prev_ctrl_mode = MODE_AUTO;
            Serial.printf("[ENGINE] START AUTO: setpt=%d RPM\n", snap.setpoint_rpm);
          } else {
            pidCtrl.SetMode(MANUAL);
            pid_output = 0;
            prev_ctrl_mode = MODE_MANUAL;
            Serial.printf("[ENGINE] START MANUAL: pwm=%d\n", snap.manual_pwm);
          }
          xSemaphoreTake(xMutexState, portMAX_DELAY);
          g_sys.state             = ST_RUN;
          g_sys.setpoint_achieved = false;
          xSemaphoreGive(xMutexState);
          break;

        case CMD_STOP:
          hw_setPWM(0);
          pidCtrl.SetMode(MANUAL);
          pid_output = 0;
          xSemaphoreTake(xMutexState, portMAX_DELAY);
          g_sys.state             = ST_STOP;
          g_sys.setpoint_achieved = false;
          xSemaphoreGive(xMutexState);
          Serial.println("[ENGINE] STOP");
          break;

        case CMD_RESUME:
          if (snap.estop_active) break;
          hw_setPWM(0);
          if (snap.ctrl_mode == MODE_AUTO) {
            pid_setpt  = snap.setpoint_rpm;
            pid_input  = snap.current_rpm;
            pid_output = 0;
            pidCtrl.SetMode(AUTOMATIC);
            pidCtrl.SetTunings(snap.kp, snap.ki, snap.kd, P_ON_M);
            prev_kp = snap.kp; prev_ki = snap.ki; prev_kd = snap.kd;
            prev_ctrl_mode = MODE_AUTO;
          } else {
            pidCtrl.SetMode(MANUAL);
            pid_output = 0;
            prev_ctrl_mode = MODE_MANUAL;
          }
          xSemaphoreTake(xMutexState, portMAX_DELAY);
          g_sys.state             = ST_RUN;
          g_sys.setpoint_achieved = false;
          xSemaphoreGive(xMutexState);
          Serial.println("[ENGINE] RESUME");
          break;

        case CMD_RESTART:
          Serial.println("[ENGINE] RESTART");
          delay(500);
          ESP.restart();
          break;

        default: break;
      }

      // Refresh snapshot setelah command
      xSemaphoreTake(xMutexState, portMAX_DELAY);
      snap = g_sys;
      xSemaphoreGive(xMutexState);
    }

    // ── ESTOP check ───────────────────────────────────────
    bool estop_now = (digitalRead(ESTOP_PIN) == HIGH);
    if (estop_now != snap.estop_active) {
      SYS_WRITE(estop_active, estop_now);
      if (estop_now && snap.state == ST_RUN) {
        hw_setPWM(0);
        pidCtrl.SetMode(MANUAL);
        pid_output = 0;
        xSemaphoreTake(xMutexState, portMAX_DELAY);
        g_sys.state = ST_PAUSE;
        xSemaphoreGive(xMutexState);
        snap.state = ST_PAUSE;
        Serial.println("[ENGINE] ESTOP → PAUSE");
      }
    }

    // ── State machine ─────────────────────────────────────
    switch (snap.state) {

      case ST_STOP:
        hw_setPWM(0);
        break;

      case ST_RUN:
        // Deteksi perubahan mode saat RUN
        if (snap.ctrl_mode != prev_ctrl_mode) {
          if (snap.ctrl_mode == MODE_MANUAL) {
            pidCtrl.SetMode(MANUAL);
            pid_output = 0;
            Serial.println("[ENGINE] Mode → MANUAL");
          } else {
            pid_input  = snap.current_rpm;
            pid_output = 0;
            pid_setpt  = snap.setpoint_rpm;
            pidCtrl.SetMode(AUTOMATIC);
            pidCtrl.SetTunings(snap.kp, snap.ki, snap.kd, P_ON_M);
            prev_kp = snap.kp; prev_ki = snap.ki; prev_kd = snap.kd;
            Serial.println("[ENGINE] Mode → AUTO");
          }
          prev_ctrl_mode = snap.ctrl_mode;
        }

        if (snap.ctrl_mode == MODE_MANUAL) {
          hw_setPWM(snap.manual_pwm);

        } else {
          pid_setpt = snap.setpoint_rpm;
          if (snap.kp != prev_kp || snap.ki != prev_ki || snap.kd != prev_kd) {
            pidCtrl.SetTunings(snap.kp, snap.ki, snap.kd, P_ON_M);
            prev_kp = snap.kp; prev_ki = snap.ki; prev_kd = snap.kd;
          }
          pid_input = snap.current_rpm;
          if (pidCtrl.Compute()) {
            int pwm = (int)pid_output;
            if (snap.setpoint_rpm > 0 && pwm > 0 && pwm < PWM_MIN && snap.current_rpm < 30.0f)
              pwm = PWM_MIN;
            hw_setPWM(pwm);
          }
          bool at_sp = (snap.current_rpm >= (snap.setpoint_rpm - HYSTERESIS_RPM)) &&
                       (snap.current_rpm <= (snap.setpoint_rpm + HYSTERESIS_RPM));
          if (at_sp != snap.setpoint_achieved)
            SYS_WRITE(setpoint_achieved, at_sp);
        }
        break;

      case ST_PAUSE:
        hw_setPWM(0);
        break;
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ============================================================
// KEYPAD helpers (non-blocking, hanya TaskUI)
// ============================================================
static char kp_scan() {
  static bool key_down = false;
  char detected = '\0';
  for (int r = 0; r < ROWS && detected == '\0'; r++) {
    pcf.write(rowPins[r], LOW);
    delayMicroseconds(20);
    for (int c = 0; c < COLS; c++) {
      if (pcf.read(colPins[c]) == LOW) { detected = KEYS[r][c]; break; }
    }
    pcf.write(rowPins[r], HIGH);
  }
  char ret = '\0';
  if (detected != '\0') { if (!key_down) { key_down = true; ret = detected; } }
  else { key_down = false; }
  return ret;
}

// ============================================================
// LCD helpers (panggil hanya dari TaskUI)
// ============================================================
static void lcdClear() { lcd.clear(); }

static void lcdPrint(int col, int row, const char* fmt, ...) {
  char buf[17];
  va_list ap; va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  lcd.setCursor(col, row);
  lcd.print(buf);
}

static void lcdCentered(int row, const char* text) {
  int pos = max(0, (16 - (int)strlen(text)) / 2);
  lcdPrint(0, row, "                ");
  lcd.setCursor(pos, row);
  lcd.print(text);
}

// ============================================================
// SERIAL COMMAND HANDLER (panggil dari TaskUI)
//
// Daftar perintah:
//   help / h / ?          — tampilkan daftar perintah
//   status / st           — tampilkan status sistem saat ini
//   start / s             — jalankan motor
//   stop / x              — hentikan motor
//   resume                — lanjut setelah emergency
//   r / restart           — restart ESP32
//   rpm=<100-4000>        — set setpoint RPM (mode AUTO)
//   pwm=<0-1023>          — set nilai PWM manual
//   mode=auto             — ganti ke mode PID otomatis
//   mode=manual           — ganti ke mode PWM manual
//   kp=<nilai>            — set PID Kp  (0.1 – 10.0)
//   ki=<nilai>            — set PID Ki  (0.0 – 5.0)
//   kd=<nilai>            — set PID Kd  (0.0 – 2.0)
//   calib=<nilai>         — set faktor kalibrasi RPM (0.1 – 5.0)
// ============================================================

static void serialHelp() {
  Serial.println(F("╔══════════════════════════════════════════╗"));
  Serial.println(F("║       SISTEM CHOOPER — Serial CMD        ║"));
  Serial.println(F("╠══════════════════════════════════════════╣"));
  Serial.println(F("║  help / h / ?     tampilkan ini          ║"));
  Serial.println(F("║  status / st      status sistem          ║"));
  Serial.println(F("║  start / s        jalankan motor         ║"));
  Serial.println(F("║  stop / x         hentikan motor         ║"));
  Serial.println(F("║  resume           lanjut setelah estop   ║"));
  Serial.println(F("║  r / restart      restart ESP32          ║"));
  Serial.println(F("║  rpm=<100-4000>   set setpoint RPM       ║"));
  Serial.println(F("║  pwm=<0-1023>     set PWM manual         ║"));
  Serial.println(F("║  mode=auto        mode PID otomatis      ║"));
  Serial.println(F("║  mode=manual      mode PWM langsung      ║"));
  Serial.println(F("║  kp=<0.1-10>      PID proportional gain  ║"));
  Serial.println(F("║  ki=<0.0-5.0>     PID integral gain      ║"));
  Serial.println(F("║  kd=<0.0-2.0>     PID derivative gain    ║"));
  Serial.println(F("║  calib=<0.1-5.0>  faktor kalibrasi RPM   ║"));
  Serial.println(F("╚══════════════════════════════════════════╝"));
}

static void serialStatus() {
  SNAP_BEGIN();
  const char* st_str   = (snap.state == ST_RUN)   ? "RUN"   :
                         (snap.state == ST_PAUSE)  ? "PAUSE" : "STOP";
  const char* mode_str = (snap.ctrl_mode == MODE_AUTO) ? "AUTO" : "MANUAL";
  Serial.println(F("--- STATUS ---"));
  Serial.printf("  State       : %s\n",    st_str);
  Serial.printf("  Mode        : %s\n",    mode_str);
  Serial.printf("  Current RPM : %.1f\n",  snap.current_rpm);
  Serial.printf("  Setpoint RPM: %d\n",    snap.setpoint_rpm);
  Serial.printf("  Current PWM : %d\n",    snap.current_pwm);
  Serial.printf("  Manual PWM  : %d\n",    snap.manual_pwm);
  Serial.printf("  SP Achieved : %s\n",    snap.setpoint_achieved ? "YES" : "NO");
  Serial.printf("  ESTOP Active: %s\n",    snap.estop_active ? "YES" : "NO");
  Serial.printf("  Start SW(18): %s\n",    digitalRead(START_PIN) == HIGH ? "PRESSED" : "RELEASED");
  Serial.printf("  Emerg SW(19): %s\n",    digitalRead(ESTOP_PIN) == HIGH ? "PRESSED" : "RELEASED");
  Serial.printf("  Kp / Ki / Kd: %.3f / %.3f / %.3f\n", snap.kp, snap.ki, snap.kd);
  Serial.printf("  Calib RPM   : %.3f\n",  snap.calib_rpm);
  Serial.println(F("--------------"));
}

static void processSerial() {
  static char  line_buf[64];
  static int   line_idx = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n' || line_idx >= (int)sizeof(line_buf) - 1) {
      line_buf[line_idx] = '\0';
      line_idx = 0;

      // Lowercase & trim
      String cmd = String(line_buf);
      cmd.trim();
      cmd.toLowerCase();

      if (cmd.length() == 0) continue;

      // ── Perintah tanpa argumen ─────────────────────────
      if (cmd == "help" || cmd == "h" || cmd == "?") {
        serialHelp();

      } else if (cmd == "status" || cmd == "st") {
        serialStatus();

      } else if (cmd == "start" || cmd == "s") {
        xSemaphoreTake(xMutexState, portMAX_DELAY);
        bool estop = g_sys.estop_active;
        SysState st = g_sys.state;
        if (!estop && st != ST_RUN) g_sys.pending_cmd = CMD_START;
        xSemaphoreGive(xMutexState);
        if (estop)          Serial.println(F("[CMD] ESTOP aktif — lepas dulu"));
        else if (st==ST_RUN) Serial.println(F("[CMD] Sistem sudah RUN"));
        else                Serial.println(F("[CMD] START"));

      } else if (cmd == "stop" || cmd == "x") {
        SYS_WRITE(pending_cmd, CMD_STOP);
        Serial.println(F("[CMD] STOP"));

      } else if (cmd == "resume") {
        xSemaphoreTake(xMutexState, portMAX_DELAY);
        bool estop = g_sys.estop_active;
        if (!estop) g_sys.pending_cmd = CMD_RESUME;
        xSemaphoreGive(xMutexState);
        if (estop) Serial.println(F("[CMD] ESTOP masih aktif"));
        else       Serial.println(F("[CMD] RESUME"));

      } else if (cmd == "r" || cmd == "restart") {
        Serial.println(F("[CMD] Restarting ESP32..."));
        Serial.flush();
        delay(200);
        ESP.restart();

      // ── Perintah dengan argumen (key=value) ────────────
      } else if (cmd.startsWith("rpm=")) {
        int val = constrain(cmd.substring(4).toInt(), MIN_RPM, MAX_RPM);
        SYS_WRITE(setpoint_rpm, val);
        prefs.putInt("setrpm", val);
        Serial.printf("[CMD] setpoint RPM → %d\n", val);

      } else if (cmd.startsWith("pwm=")) {
        int val = constrain(cmd.substring(4).toInt(), 0, PWM_MAX);
        SYS_WRITE(manual_pwm, val);
        prefs.putInt("manpwm", val);
        Serial.printf("[CMD] manual PWM → %d\n", val);

      } else if (cmd == "mode=auto") {
        SYS_WRITE(ctrl_mode, MODE_AUTO);
        prefs.putInt("ctrlmode", MODE_AUTO);
        Serial.println(F("[CMD] mode → AUTO"));

      } else if (cmd == "mode=manual") {
        SYS_WRITE(ctrl_mode, MODE_MANUAL);
        prefs.putInt("ctrlmode", MODE_MANUAL);
        Serial.println(F("[CMD] mode → MANUAL"));

      } else if (cmd.startsWith("kp=")) {
        float v = cmd.substring(3).toFloat();
        if (v >= 0.1f && v <= 10.0f) {
          SYS_WRITE(kp, v);
          prefs.putFloat("pidkp", v);
          Serial.printf("[CMD] Kp → %.3f\n", v);
        } else {
          Serial.println(F("[CMD] Kp harus 0.1 – 10.0"));
        }

      } else if (cmd.startsWith("ki=")) {
        float v = cmd.substring(3).toFloat();
        if (v >= 0.0f && v <= 5.0f) {
          SYS_WRITE(ki, v);
          prefs.putFloat("pidki", v);
          Serial.printf("[CMD] Ki → %.3f\n", v);
        } else {
          Serial.println(F("[CMD] Ki harus 0.0 – 5.0"));
        }

      } else if (cmd.startsWith("kd=")) {
        float v = cmd.substring(3).toFloat();
        if (v >= 0.0f && v <= 2.0f) {
          SYS_WRITE(kd, v);
          prefs.putFloat("pidkd", v);
          Serial.printf("[CMD] Kd → %.3f\n", v);
        } else {
          Serial.println(F("[CMD] Kd harus 0.0 – 2.0"));
        }

      } else if (cmd.startsWith("calib=")) {
        float v = cmd.substring(6).toFloat();
        if (v >= 0.1f && v <= 5.0f) {
          SYS_WRITE(calib_rpm, v);
          prefs.putFloat("calibrpm", v);
          Serial.printf("[CMD] calib RPM → %.3f\n", v);
        } else {
          Serial.println(F("[CMD] calib harus 0.1 – 5.0"));
        }

      } else {
        Serial.printf("[CMD] Perintah tidak dikenal: '%s'  (ketik 'help')\n", line_buf);
      }

    } else {
      line_buf[line_idx++] = c;
    }
  }
}

// ============================================================
// TASK 3: TaskUI  (Core0, Prio3, 50ms)
// ============================================================
enum UIMode { UI_NORMAL, UI_INPUT_RPM, UI_INPUT_PWM, UI_EMERG_MENU, UI_CONFIRM };

static void TaskUI(void* pvParam) {
  UIMode   ui_mode    = UI_NORMAL;
  char     inp_buf[8] = "";
  int      inp_idx    = 0;
  char     msg1[17]   = "";
  char     msg2[17]   = "";
  uint32_t conf_end   = 0;
  uint32_t last_lcd   = 0;
  bool     prev_estop = (digitalRead(ESTOP_PIN) == HIGH);
  bool     prev_start = (digitalRead(START_PIN) == HIGH);

  vTaskDelay(pdMS_TO_TICKS(500));
  serialHelp();  // tampilkan daftar perintah saat boot

  while (true) {
    processSerial();  // baca & proses input Serial

    uint32_t now = millis();
    SNAP_BEGIN();

    // ── Start switch edge (FALLING = press) ───────────────
    bool start_now  = (digitalRead(START_PIN) == HIGH);
    bool start_edge = (!prev_start && start_now);
    prev_start = start_now;

    if (start_edge && !snap.estop_active && ui_mode == UI_NORMAL) {
      if (snap.state == ST_STOP) {
        SYS_WRITE(pending_cmd, CMD_START);
        Serial.println("[UI-SW] START");
      } else if (snap.state == ST_RUN) {
        SYS_WRITE(pending_cmd, CMD_STOP);
        Serial.println("[UI-SW] STOP");
      }
    }

    // ── Emergency released → tampilkan menu ───────────────
    if (prev_estop && !snap.estop_active && snap.state == ST_PAUSE) {
      if (ui_mode != UI_EMERG_MENU) {
        ui_mode = UI_EMERG_MENU;
        lcdClear();
        lcdCentered(0, "ESTOP RELEASED");
        lcdCentered(1, "*=STOP  #=RESUME");
      }
    }
    prev_estop = snap.estop_active;

    // ── Keypad scan ───────────────────────────────────────
    char key = '\0';
    if (!snap.estop_active || ui_mode == UI_EMERG_MENU)
      key = kp_scan();

    if (key != '\0') {
      switch (ui_mode) {

        // ── NORMAL: hanya di ST_STOP ──────────────────────
        case UI_NORMAL:
          if (snap.state == ST_STOP) {
            if (key == 'A') {
              ui_mode = UI_INPUT_RPM;
              memset(inp_buf, 0, sizeof(inp_buf)); inp_idx = 0;
              lcdClear();
              lcdPrint(0, 0, "RPM:%d->    ", snap.setpoint_rpm);
              lcdPrint(0, 1, "*:BS C:CLR D:OK");
            } else if (key == 'B') {
              ui_mode = UI_INPUT_PWM;
              memset(inp_buf, 0, sizeof(inp_buf)); inp_idx = 0;
              lcdClear();
              lcdPrint(0, 0, "PWM:%d->    ", snap.manual_pwm);
              lcdPrint(0, 1, "*:BS C:CLR D:OK");
            } else if (key == 'C') {
              CtrlMode nm = (snap.ctrl_mode == MODE_AUTO) ? MODE_MANUAL : MODE_AUTO;
              SYS_WRITE(ctrl_mode, nm);
              prefs.putInt("ctrlmode", (int)nm);
              snprintf(msg1, 17, nm == MODE_AUTO ? "  MODE: AUTO    " : "  MODE: MANUAL  ");
              snprintf(msg2, 17, "                ");
              ui_mode = UI_CONFIRM; conf_end = now + 1000;
            }
          }
          break;

        // ── INPUT RPM ─────────────────────────────────────
        case UI_INPUT_RPM:
          if (key >= '0' && key <= '9') {
            if (inp_idx < 4) { inp_buf[inp_idx++] = key; inp_buf[inp_idx] = '\0'; }
          } else if (key == '*') {
            if (inp_idx > 0) { inp_buf[--inp_idx] = '\0'; }
            else { snprintf(msg1, 17, "  CANCELLED     "); snprintf(msg2, 17, "                ");
                   ui_mode = UI_CONFIRM; conf_end = now + 800; }
          } else if (key == 'C') {
            inp_idx = 0; memset(inp_buf, 0, sizeof(inp_buf));
          } else if (key == 'D') {
            if (inp_idx > 0) {
              int val = constrain(atoi(inp_buf), MIN_RPM, MAX_RPM);
              SYS_WRITE(setpoint_rpm, val);
              prefs.putInt("setrpm", val);
              snprintf(msg1, 17, "  RPM SAVED!    ");
              snprintf(msg2, 17, "  Set: %d RPM  ", val);
            } else {
              snprintf(msg1, 17, "  NO CHANGE     ");
              snprintf(msg2, 17, "                ");
            }
            ui_mode = UI_CONFIRM; conf_end = now + 1200;
          }
          if (ui_mode == UI_INPUT_RPM) {
            lcdClear();
            lcdPrint(0, 0, "RPM:%d->%s_  ", snap.setpoint_rpm, inp_buf);
            lcdPrint(0, 1, "*:BS C:CLR D:OK");
          }
          break;

        // ── INPUT PWM MANUAL ──────────────────────────────
        case UI_INPUT_PWM:
          if (key >= '0' && key <= '9') {
            if (inp_idx < 4) { inp_buf[inp_idx++] = key; inp_buf[inp_idx] = '\0'; }
          } else if (key == '*') {
            if (inp_idx > 0) { inp_buf[--inp_idx] = '\0'; }
            else { snprintf(msg1, 17, "  CANCELLED     "); snprintf(msg2, 17, "                ");
                   ui_mode = UI_CONFIRM; conf_end = now + 800; }
          } else if (key == 'C') {
            inp_idx = 0; memset(inp_buf, 0, sizeof(inp_buf));
          } else if (key == 'D') {
            if (inp_idx > 0) {
              int val = constrain(atoi(inp_buf), 0, PWM_MAX);
              SYS_WRITE(manual_pwm, val);
              prefs.putInt("manpwm", val);
              snprintf(msg1, 17, "  PWM SAVED!    ");
              snprintf(msg2, 17, "  Set: %d PWM  ", val);
            } else {
              snprintf(msg1, 17, "  NO CHANGE     ");
              snprintf(msg2, 17, "                ");
            }
            ui_mode = UI_CONFIRM; conf_end = now + 1200;
          }
          if (ui_mode == UI_INPUT_PWM) {
            lcdClear();
            lcdPrint(0, 0, "PWM:%d->%s_  ", snap.manual_pwm, inp_buf);
            lcdPrint(0, 1, "*:BS C:CLR D:OK");
          }
          break;

        // ── EMERGENCY MENU ────────────────────────────────
        case UI_EMERG_MENU:
          if (key == '*') {
            SYS_WRITE(pending_cmd, CMD_STOP);
            ui_mode = UI_NORMAL;
            Serial.println("[UI-KP] EMERG MENU → STOP");
          } else if (key == '#') {
            SYS_WRITE(pending_cmd, CMD_RESUME);
            ui_mode = UI_NORMAL;
            Serial.println("[UI-KP] EMERG MENU → RESUME");
          }
          break;

        case UI_CONFIRM:
          break;
      }
    }

    // ── Timeout CONFIRM ───────────────────────────────────
    if (ui_mode == UI_CONFIRM && now >= conf_end)
      ui_mode = UI_NORMAL;

    // ── LCD Update (200ms interval, saat NORMAL) ──────────
    if (ui_mode == UI_NORMAL && now - last_lcd >= 200) {
      last_lcd = now;
      SNAP_BEGIN();
      switch (snap.state) {
        case ST_STOP:
          lcdPrint(0, 0, " SISTEM CHOOPER ");
          if (snap.ctrl_mode == MODE_AUTO)
            lcdPrint(0, 1, "SP:%04d  [AUTO] ", snap.setpoint_rpm);
          else
            lcdPrint(0, 1, "PW:%04d  [MANU] ", snap.manual_pwm);
          break;
        case ST_RUN:
          lcdPrint(0, 0, "%s %4d/%4dRPM",
                   (snap.ctrl_mode == MODE_AUTO) ? "RUN" : "MAN",
                   (int)snap.current_rpm, snap.setpoint_rpm);
          lcdPrint(0, 1, "PWM:%04d  %-6s ",
                   snap.current_pwm,
                   (snap.ctrl_mode == MODE_AUTO) ? "AUTO" : "MANUAL");
          break;
        case ST_PAUSE:
          lcdPrint(0, 0, "  ** PAUSED **  ");
          lcdPrint(0, 1, " ESTOP AKTIF    ");
          break;
      }
    }

    // ── CONFIRM display ───────────────────────────────────
    if (ui_mode == UI_CONFIRM && (now - last_lcd >= 50 || last_lcd == 0)) {
      last_lcd = now;
      lcdClear();
      lcdCentered(0, msg1);
      lcdCentered(1, msg2);
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ============================================================
// TASK 4: TaskWebSvr (Core0, Prio2, yield)
// HTTP polling-based API + static file serving via LittleFS
// Pattern sama dengan serial command: tulis g_sys + simpan NVS.
// ============================================================

static void wsJson(int code, const String& body) {
  server.send(code, "application/json", body);
}

// ---- GET /api/status — dipanggil polling oleh frontend tiap ~500ms ----
static void apiStatus() {
  SNAP_BEGIN();
  StaticJsonDocument<384> doc;
  doc["state"]        = (snap.state == ST_RUN)  ? "RUN"
                      : (snap.state == ST_PAUSE) ? "PAUSE" : "STOP";
  doc["mode"]         = (snap.ctrl_mode == MODE_AUTO) ? "AUTO" : "MANUAL";
  doc["current_rpm"]  = (int)snap.current_rpm;
  doc["setpoint_rpm"] = snap.setpoint_rpm;
  doc["current_pwm"]  = snap.current_pwm;
  doc["manual_pwm"]   = snap.manual_pwm;
  doc["sp_achieved"]  = snap.setpoint_achieved;
  doc["estop"]        = snap.estop_active;
  doc["kp"]           = snap.kp;
  doc["ki"]           = snap.ki;
  doc["kd"]           = snap.kd;
  doc["calib"]        = snap.calib_rpm;
  doc["uptime_ms"]    = millis();
  String out; serializeJson(doc, out);
  wsJson(200, out);
}

// ---- POST /api/start ----
static void apiStart() {
  xSemaphoreTake(xMutexState, portMAX_DELAY);
  bool estop = g_sys.estop_active;
  SysState st = g_sys.state;
  if (!estop && st != ST_RUN) g_sys.pending_cmd = CMD_START;
  xSemaphoreGive(xMutexState);
  StaticJsonDocument<96> doc;
  doc["ok"] = !estop && st != ST_RUN;
  doc["msg"] = estop ? "ESTOP aktif" : (st == ST_RUN ? "Sudah RUN" : "Started");
  String out; serializeJson(doc, out);
  wsJson(200, out);
}

// ---- POST /api/stop ----
static void apiStop() {
  SYS_WRITE(pending_cmd, CMD_STOP);
  wsJson(200, "{\"ok\":true,\"msg\":\"Stopped\"}");
}

// ---- POST /api/resume ----
static void apiResume() {
  xSemaphoreTake(xMutexState, portMAX_DELAY);
  bool estop = g_sys.estop_active;
  if (!estop) g_sys.pending_cmd = CMD_RESUME;
  xSemaphoreGive(xMutexState);
  StaticJsonDocument<96> doc;
  doc["ok"]  = !estop;
  doc["msg"] = estop ? "ESTOP masih aktif" : "Resumed";
  String out; serializeJson(doc, out);
  wsJson(200, out);
}

// ---- GET /api/setpoint?value=500 ----
static void apiSetpoint() {
  if (!server.hasArg("value")) { wsJson(400, "{\"ok\":false,\"msg\":\"missing value\"}"); return; }
  int val = constrain(server.arg("value").toInt(), MIN_RPM, MAX_RPM);
  SYS_WRITE(setpoint_rpm, val);
  prefs.putInt("setrpm", val);
  StaticJsonDocument<96> doc;
  doc["ok"] = true; doc["setpoint_rpm"] = val;
  String out; serializeJson(doc, out);
  wsJson(200, out);
}

// ---- GET /api/manpwm?value=600 ----
static void apiManPwm() {
  if (!server.hasArg("value")) { wsJson(400, "{\"ok\":false,\"msg\":\"missing value\"}"); return; }
  int val = constrain(server.arg("value").toInt(), 0, PWM_MAX);
  SYS_WRITE(manual_pwm, val);
  prefs.putInt("manpwm", val);
  StaticJsonDocument<96> doc;
  doc["ok"] = true; doc["manual_pwm"] = val;
  String out; serializeJson(doc, out);
  wsJson(200, out);
}

// ---- GET /api/mode?value=auto|manual ----
static void apiMode() {
  if (!server.hasArg("value")) { wsJson(400, "{\"ok\":false,\"msg\":\"missing value\"}"); return; }
  String v = server.arg("value"); v.toLowerCase();
  CtrlMode m = (v == "manual") ? MODE_MANUAL : MODE_AUTO;
  SYS_WRITE(ctrl_mode, m);
  prefs.putInt("ctrlmode", (int)m);
  StaticJsonDocument<96> doc;
  doc["ok"] = true; doc["mode"] = (m == MODE_AUTO ? "AUTO" : "MANUAL");
  String out; serializeJson(doc, out);
  wsJson(200, out);
}

// ---- GET /api/pid?kp=2.0&ki=0.5&kd=0.1  (semua optional) ----
static void apiPID() {
  xSemaphoreTake(xMutexState, portMAX_DELAY);
  double kp = g_sys.kp, ki = g_sys.ki, kd = g_sys.kd;
  xSemaphoreGive(xMutexState);
  bool changed = false;
  if (server.hasArg("kp")) { double v = server.arg("kp").toDouble(); if (v>=0.1 && v<=10.0) { kp=v; changed=true; } }
  if (server.hasArg("ki")) { double v = server.arg("ki").toDouble(); if (v>=0.0 && v<=5.0)  { ki=v; changed=true; } }
  if (server.hasArg("kd")) { double v = server.arg("kd").toDouble(); if (v>=0.0 && v<=2.0)  { kd=v; changed=true; } }
  if (changed) {
    xSemaphoreTake(xMutexState, portMAX_DELAY);
    g_sys.kp = kp; g_sys.ki = ki; g_sys.kd = kd;
    xSemaphoreGive(xMutexState);
    prefs.putFloat("pidkp", kp);
    prefs.putFloat("pidki", ki);
    prefs.putFloat("pidkd", kd);
  }
  StaticJsonDocument<128> doc;
  doc["ok"] = true; doc["kp"] = kp; doc["ki"] = ki; doc["kd"] = kd;
  String out; serializeJson(doc, out);
  wsJson(200, out);
}

// ---- GET /api/calib?value=2.0 ----
static void apiCalib() {
  if (!server.hasArg("value")) {
    xSemaphoreTake(xMutexState, portMAX_DELAY);
    float c = g_sys.calib_rpm;
    xSemaphoreGive(xMutexState);
    StaticJsonDocument<64> doc;
    doc["calib"] = c;
    String out; serializeJson(doc, out);
    wsJson(200, out);
    return;
  }
  float v = server.arg("value").toFloat();
  if (v < 0.1f || v > 5.0f) { wsJson(400, "{\"ok\":false,\"msg\":\"calib 0.1-5.0\"}"); return; }
  SYS_WRITE(calib_rpm, v);
  prefs.putFloat("calibrpm", v);
  StaticJsonDocument<64> doc;
  doc["ok"] = true; doc["calib"] = v;
  String out; serializeJson(doc, out);
  wsJson(200, out);
}

// ---- POST /api/restart ----
static void apiRestart() {
  wsJson(200, "{\"ok\":true,\"msg\":\"Restarting...\"}");
  delay(200);
  ESP.restart();
}

// ---- Static file serving via LittleFS ----
static String webMime(const String& path) {
  if (path.endsWith(".html")) return "text/html";
  if (path.endsWith(".css"))  return "text/css";
  if (path.endsWith(".js"))   return "application/javascript";
  if (path.endsWith(".json")) return "application/json";
  if (path.endsWith(".ico"))  return "image/x-icon";
  if (path.endsWith(".svg"))  return "image/svg+xml";
  return "text/plain";
}

static bool serveFile(String path) {
  if (path == "/") path = "/index.html";
  if (!LittleFS.exists(path)) return false;
  File f = LittleFS.open(path, "r");
  server.streamFile(f, webMime(path));
  f.close();
  return true;
}

// ---- TaskWebSvr: handle requests, yield to scheduler ----
static void TaskWebSvr(void* pvParam) {
  vTaskDelay(pdMS_TO_TICKS(300));
  while (true) {
    server.handleClient();
    taskYIELD();
  }
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("========================================");
  Serial.println("=== SISTEM CHOOPER — RTOS EDITION   ===");
  Serial.println("========================================");

  xMutexState = xSemaphoreCreateMutex();
  configASSERT(xMutexState);
  memset(&g_sys, 0, sizeof(g_sys));

  // NVS
  prefs.begin("chooper", false);
  g_sys.setpoint_rpm = prefs.getInt  ("setrpm",   DEFAULT_RPM);
  g_sys.kp           = prefs.getFloat("pidkp",    DEFAULT_KP);
  g_sys.ki           = prefs.getFloat("pidki",    DEFAULT_KI);
  g_sys.kd           = prefs.getFloat("pidkd",    DEFAULT_KD);
  g_sys.calib_rpm    = prefs.getFloat("calibrpm", RPM_CALIB_DEF);
  g_sys.ctrl_mode    = (CtrlMode)prefs.getInt("ctrlmode", MODE_AUTO);
  g_sys.manual_pwm   = prefs.getInt  ("manpwm",   0);

  g_sys.setpoint_rpm = constrain(g_sys.setpoint_rpm, MIN_RPM, MAX_RPM);
  g_sys.manual_pwm   = constrain(g_sys.manual_pwm,   0,       PWM_MAX);

  g_sys.state        = ST_STOP;
  g_sys.pending_cmd  = CMD_NONE;
  g_sys.estop_active = (digitalRead(ESTOP_PIN) == HIGH);

  // GPIO
  pinMode(PULSE_PIN, INPUT_PULLUP);
  pinMode(ESTOP_PIN, INPUT);
  pinMode(START_PIN, INPUT);

  // PWM
  ledcAttach(MOTOR_PIN, PWM_FREQ, PWM_RES);
  ledcWrite(MOTOR_PIN, 0);

  // I2C
  Wire.begin(SDA_PIN, SCL_PIN);

  // LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcdCentered(0, "SISTEM CHOOPER");
  lcdCentered(1, "RTOS EDITION");
  delay(2000);
  lcd.clear();

  // Keypad PCF8574
  pcf.begin();
  for (int i = 0; i < 8; i++) pcf.write(i, HIGH);

  // ISR RPM
  attachInterrupt(digitalPinToInterrupt(PULSE_PIN), pulseISR, FALLING);

  // PID
  pidCtrl.SetMode(MANUAL);
  pidCtrl.SetSampleTime(PID_SAMPLE_MS);
  pidCtrl.SetOutputLimits(0, PWM_MAX);    // anti-windup built-in: integrator dikunci saat output saturasi
  // P_ON_M (proportional on measurement) — kurangi overshoot saat setpoint berubah,
  // lebih cocok untuk sistem dengan delay feedback dibanding P_ON_E default
  pidCtrl.SetTunings(g_sys.kp, g_sys.ki, g_sys.kd, P_ON_M);

  Serial.printf("[INIT] RPM=%d  mode=%s  manPWM=%d  Kp=%.2f Ki=%.2f Kd=%.2f\n",
                g_sys.setpoint_rpm,
                g_sys.ctrl_mode == MODE_AUTO ? "AUTO" : "MANUAL",
                g_sys.manual_pwm,
                g_sys.kp, g_sys.ki, g_sys.kd);

  // LittleFS
  if (!LittleFS.begin(true)) {
    Serial.println("[FS] LittleFS FAILED — web tetap jalan tapi tanpa UI");
  } else {
    Serial.println("[FS] LittleFS OK");
  }

  // WiFi STA — connect ke router (sama dengan proyek bintang)
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[WiFi] Connecting to \"%s\"", WIFI_SSID);
  for (int i = 0; i < WIFI_TIMEOUT_S * 2 && WiFi.status() != WL_CONNECTED; i++) {
    delay(500); Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] Connected — IP: %s  RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
    // mDNS: akses via http://raaf.local
    if (MDNS.begin(MDNS_HOSTNAME)) {
      MDNS.addService("http", "tcp", WEB_PORT);
      Serial.printf("[mDNS] http://%s.local berjalan\n", MDNS_HOSTNAME);
    } else {
      Serial.println("[mDNS] Gagal start — pakai IP langsung");
    }
  } else {
    Serial.println("\n[WiFi] FAILED — web tidak bisa diakses. Periksa SSID/password.");
  }

  // Web routes
  server.on("/",              HTTP_GET,  []{ if (!serveFile("/")) server.send(404, "text/plain", "index.html missing — upload LittleFS"); });
  server.on("/api/status",    HTTP_GET,  apiStatus);
  server.on("/api/start",     HTTP_POST, apiStart);
  server.on("/api/start",     HTTP_GET,  apiStart);     // izinkan GET juga supaya simpel di tes
  server.on("/api/stop",      HTTP_POST, apiStop);
  server.on("/api/stop",      HTTP_GET,  apiStop);
  server.on("/api/resume",    HTTP_POST, apiResume);
  server.on("/api/resume",    HTTP_GET,  apiResume);
  server.on("/api/setpoint",  HTTP_GET,  apiSetpoint);
  server.on("/api/manpwm",    HTTP_GET,  apiManPwm);
  server.on("/api/mode",      HTTP_GET,  apiMode);
  server.on("/api/pid",       HTTP_GET,  apiPID);
  server.on("/api/calib",     HTTP_GET,  apiCalib);
  server.on("/api/restart",   HTTP_POST, apiRestart);
  server.onNotFound([]{ if (!serveFile(server.uri())) server.send(404, "text/plain", "Not found"); });
  server.begin();
  Serial.printf("[WEB] HTTP server listening on port %d\n", WEB_PORT);

  // RTOS Tasks
  xTaskCreatePinnedToCore(TaskRPM,    "TaskRPM",    2048, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(TaskPID,    "TaskPID",    4096, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(TaskUI,     "TaskUI",     4096, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(TaskWebSvr, "TaskWebSvr", 6144, NULL, 2, NULL, 0);

  Serial.println("[RTOS] All tasks created. loop() will idle.");
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}
