# Sistem Chooper — Dokumentasi Lengkap

Sistem kendali motor berbasis **PID** menggunakan **ESP32 + FreeRTOS**. Mesin berputar pada setpoint RPM yang ditentukan tanpa batas waktu — berhenti hanya ketika operator menghentikannya secara manual atau melalui tombol emergency.

---

## Daftar Isi

1. [Gambaran Umum](#1-gambaran-umum)
2. [Komponen Hardware](#2-komponen-hardware)
3. [Skema Wiring](#3-skema-wiring)
4. [Instalasi Software](#4-instalasi-software)
5. [Upload Firmware](#5-upload-firmware)
6. [Tutorial Operasi Alat](#6-tutorial-operasi-alat)
7. [Referensi LCD & Keypad](#7-referensi-lcd--keypad)
8. [Serial Command](#8-serial-command)
9. [Arsitektur Software](#9-arsitektur-software)
10. [Konfigurasi & Tuning PID](#10-konfigurasi--tuning-pid)
11. [Kalibrasi RPM](#11-kalibrasi-rpm)
12. [Troubleshooting](#12-troubleshooting)
13. [Referensi Konstanta](#13-referensi-konstanta)

---

## 1. Gambaran Umum

| Item | Keterangan |
|---|---|
| Nama sistem | Sistem Chooper |
| Mikrokontroler | ESP32 (dual-core 240 MHz) |
| OS | FreeRTOS (built-in ESP-IDF) |
| Kendali | PID otomatis **atau** PWM manual |
| Batas waktu | **Tidak ada** — berjalan terus sampai distop |
| Antarmuka | Keypad 4×4 I2C + LCD 16×2 I2C |
| Kontrol fisik | Start switch + Emergency switch |

### Diagram Blok

```
┌─────────────────────────────────────────────────────────────┐
│                        ESP32                                │
│                                                             │
│  [ISR pin27] ──→ TaskRPM ──→  g_sys.current_rpm            │
│                                      │                      │
│  [Start sw]  ──→ TaskUI  ──→  pending_cmd                   │
│  [ESTOP sw]  ──→ TaskPID ──→  PID compute ──→ PWM pin26     │
│  [Keypad]    ──→ TaskUI  ──→  LCD pin21/22                  │
└─────────────────────────────────────────────────────────────┘
```

---

## 2. Komponen Hardware

| No | Komponen | Spesifikasi | Jumlah |
|---|---|---|---|
| 1 | ESP32 Dev Board | 38-pin, dual-core | 1 |
| 2 | LCD 16×2 I2C | Modul dengan PCF8574, alamat `0x27` | 1 |
| 3 | Keypad 4×4 I2C | Modul dengan PCF8574, alamat `0x20` | 1 |
| 4 | Push button (Start) | Normally Open, active LOW | 1 |
| 5 | Push button (Emergency) | Normally Open, active LOW | 1 |
| 6 | Driver motor PWM | Sesuai spesifikasi motor | 1 |
| 7 | Sensor RPM | Hall effect / encoder, output pulse | 1 |
| 8 | Motor | Sesuai kebutuhan | 1 |
| 9 | Power supply | 5V untuk ESP32, tegangan motor sesuai driver | 1 |

---

## 3. Skema Wiring

### Pin ESP32

```
ESP32 GPIO    Terhubung ke
─────────     ────────────────────────────────────
GPIO 21   →   SDA  (LCD I2C + Keypad I2C, parallel)
GPIO 22   →   SCL  (LCD I2C + Keypad I2C, parallel)
GPIO 26   →   Input sinyal PWM motor driver
GPIO 27   →   Output sensor RPM (Hall effect / encoder)
GPIO 18   →   Start switch  (pin lain ke GND)
GPIO 19   →   Emergency switch  (pin lain ke GND)
3.3V / 5V →   VCC LCD, VCC Keypad
GND       →   GND LCD, GND Keypad, GND semua komponen
```

### Wiring I2C Bus

Karena LCD dan keypad berbagi bus I2C yang sama, sambungkan keduanya secara **paralel**:

```
ESP32 GPIO21 (SDA) ──┬── SDA LCD (0x27)
                     └── SDA Keypad (0x20)

ESP32 GPIO22 (SCL) ──┬── SCL LCD (0x27)
                     └── SCL Keypad (0x20)
```

> Pull-up 4.7kΩ ke 3.3V pada SDA dan SCL diperlukan jika modul belum menyertakannya.

### Wiring Start Switch (GPIO 18)

```
GPIO 18 ──[Push Button]── GND
```
Pin dikonfigurasi `INPUT_PULLUP`. Saat tombol ditekan → LOW → terdeteksi sebagai "pressed".

### Wiring Emergency Switch (GPIO 19)

```
GPIO 19 ──[Emergency Button]── GND
```
Prinsip sama dengan start switch. Gunakan tombol yang mudah dijangkau operator.

### Wiring Sensor RPM (GPIO 27)

```
GPIO 27 ──── Output sensor Hall effect / encoder
             (pastikan level tegangan 3.3V atau gunakan resistor pembagi)
```

Sensor menghasilkan **2 pulse per putaran** (sesuai `PULSE_PER_REV`). ISR dipicu pada **FALLING edge**.

### Wiring Motor PWM (GPIO 26)

```
GPIO 26 ──── Signal PWM → Input driver motor
```

PWM 5 kHz, resolusi 10-bit (0–1023). Pastikan driver motor mendukung frekuensi ini.

---

## 4. Instalasi Software

### 4.1 Arduino IDE

1. Download dan install [Arduino IDE 2.x](https://www.arduino.cc/en/software)
2. Buka **File → Preferences**, tambahkan URL board ESP32:
   ```
   https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
   ```
3. Buka **Tools → Board → Boards Manager**, cari `esp32` oleh Espressif, install versi **3.x.x**

### 4.2 Library yang Dibutuhkan

Buka **Tools → Manage Libraries** dan install:

| Library | Author | Versi |
|---|---|---|
| `LiquidCrystal I2C` | Frank de Brabander | ≥ 1.1.2 |
| `PCF8574` | Renzo Mischianti | ≥ 2.3.x |
| `PID` | Brett Beauregard | ≥ 1.2.1 |

> Library FreeRTOS, Wire, dan Preferences sudah **built-in** di Arduino ESP32 core, tidak perlu install terpisah.

### 4.3 Setting Board Arduino IDE

| Setting | Nilai |
|---|---|
| Board | `ESP32 Dev Module` |
| CPU Frequency | `240MHz (WiFi/BT)` |
| Flash Frequency | `80MHz` |
| Flash Mode | `QIO` |
| Flash Size | `4MB (32Mb)` |
| Partition Scheme | `Default 4MB with spiffs` |
| Upload Speed | `921600` |
| Port | Sesuai port COM / `/dev/ttyUSBx` |

---

## 5. Upload Firmware

1. Hubungkan ESP32 ke komputer via USB
2. Buka file `raaf.ino` di Arduino IDE
3. Pilih board dan port yang benar (lihat 4.3)
4. Klik tombol **Upload** (→)
5. Jika gagal upload, tahan tombol **BOOT** di ESP32 saat proses upload dimulai
6. Setelah selesai, buka **Serial Monitor** (Ctrl+Shift+M), set baud rate **115200**
7. Output yang diharapkan:
   ```
   ========================================
   === SISTEM CHOOPER — RTOS EDITION   ===
   ========================================
   [INIT] RPM=300  mode=AUTO  manPWM=0  Kp=2.00 Ki=0.50 Kd=0.10
   [RTOS] All tasks created. loop() will idle.
   ```
8. LCD menampilkan splash screen "SISTEM CHOOPER / RTOS EDITION" selama 2 detik, kemudian masuk tampilan utama

---

## 6. Tutorial Operasi Alat

### 6.1 Tampilan Utama (State: STOP)

Setelah booting, LCD menampilkan:

```
 SISTEM CHOOPER          ← baris 0 (tidak berubah)
SP:0300  [AUTO]          ← baris 1 (mode AUTO, setpoint 300 RPM)
```

atau jika mode MANUAL:

```
 SISTEM CHOOPER
PW:0512  [MANU]          ← nilai PWM manual yang tersimpan
```

---

### 6.2 Mengatur Setpoint RPM (Mode AUTO)

Lakukan sebelum menjalankan mesin:

1. Pastikan sistem dalam state **STOP**
2. Tekan tombol **`A`** pada keypad
3. LCD berubah menjadi:
   ```
   RPM:300->_
   *:BS C:CLR D:OK
   ```
4. Ketik angka RPM yang diinginkan (misalnya `500`):
   ```
   RPM:300->500_
   *:BS C:CLR D:OK
   ```
5. Tekan **`D`** untuk menyimpan:
   ```
     RPM SAVED!
     Set: 500 RPM
   ```
6. Nilai disimpan ke **NVS** (tidak hilang saat restart)

> **Range valid:** 100 – 4000 RPM. Nilai di luar range otomatis dikonstrain.  
> Tekan `*` untuk hapus digit terakhir (backspace). Tekan `C` untuk clear semua.  
> Tekan `*` saat input kosong untuk batal.

---

### 6.3 Mengatur PWM Manual (Mode MANUAL)

1. Pastikan sistem dalam state **STOP**
2. Tekan tombol **`B`** pada keypad
3. LCD berubah:
   ```
   PWM:0->_
   *:BS C:CLR D:OK
   ```
4. Ketik nilai PWM (misalnya `600`):
   ```
   PWM:0->600_
   *:BS C:CLR D:OK
   ```
5. Tekan **`D`** untuk menyimpan

> **Range valid:** 0 – 1023 (resolusi 10-bit).  
> PWM 190 setara dengan tegangan minimum untuk motor mulai berputar (bisa berbeda tergantung motor).

---

### 6.4 Mengganti Mode Kontrol (AUTO ↔ MANUAL)

1. Pastikan sistem dalam state **STOP**
2. Tekan **`C`** pada keypad
3. LCD menampilkan konfirmasi:
   ```
     MODE: MANUAL
   ```
   atau `MODE: AUTO` jika sebelumnya MANUAL
4. Mode tersimpan ke NVS, berlaku hingga diganti lagi

> Mode bisa diganti kapan saja saat **STOP**, tetapi **tidak** saat RUN. Jika ingin ganti mode saat sedang berjalan, hentikan dulu dengan start switch.

---

### 6.5 Menjalankan Mesin

1. Pastikan emergency switch **tidak aktif** (tidak ditekan)
2. Pastikan setpoint RPM atau PWM sudah diatur
3. Tekan **Start Switch (GPIO 18)** sekali
4. Mesin langsung berputar

**Tampilan saat RUN mode AUTO:**
```
RUN  280/ 300RPM         ← RPM saat ini / setpoint
PWM:0387  AUTO           ← nilai PWM saat ini + label mode
```

**Tampilan saat RUN mode MANUAL:**
```
MAN    0/ 300RPM         ← RPM aktual (tidak dikontrol PID)
PWM:0600 MANUAL          ← nilai PWM tetap sesuai setting
```

> Di mode AUTO, PID akan otomatis menaikkan/menurunkan PWM untuk mempertahankan RPM pada setpoint ± 50 RPM (hysteresis).

---

### 6.6 Menghentikan Mesin

Tekan **Start Switch (GPIO 18)** sekali lagi (toggle).

Motor berhenti, tampilan kembali ke:
```
 SISTEM CHOOPER
SP:0300  [AUTO]
```

---

### 6.7 Menggunakan Emergency Stop

**Saat mesin berjalan (RUN):**

1. Tekan **Emergency Switch (GPIO 19)**
2. Motor **langsung berhenti** (PWM = 0)
3. LCD menampilkan:
   ```
     ** PAUSED **
    ESTOP AKTIF
   ```
4. Tidak ada aksi yang bisa dilakukan selama tombol emergency masih ditekan

**Setelah emergency dilepas:**

5. Lepas Emergency Switch
6. LCD otomatis menampilkan menu:
   ```
   ESTOP RELEASED
   *=STOP  #=RESUME
   ```
7. Pilih tindakan:
   - Tekan **`*`** → sistem kembali ke **STOP** (tidak lanjut berputar)
   - Tekan **`#`** → sistem kembali **RUN** dari awal (melanjutkan di RPM setpoint yang sama)

> **Penting:** Jika sistem di-start saat emergency aktif, perintah start akan diabaikan secara otomatis.

---

### 6.8 Alur Lengkap (Diagram)

```
                    ┌─────────────────┐
                    │   STOP / IDLE   │
                    │  SISTEM CHOOPER │
                    │  SP:XXXX [AUTO] │
                    └────────┬────────┘
                             │  Tekan Start Switch (pin 18)
                             ▼
                    ┌─────────────────┐
                    │      RUN        │◄─────────────────┐
                    │ RUN XXXX/XXXXRPM│                  │
                    │ PWM:XXXX  AUTO  │                  │ Tekan # (RESUME)
                    └──┬──────────────┘                  │
                       │                                 │
          Tekan        │          Emergency               │
        Start Switch   │          ditekan                │
                       │          (pin 19)               │
                       ▼          ▼                      │
                    ┌─────────────────┐        ┌─────────┴───────┐
                    │     STOP        │        │     PAUSE       │
                    │  (motor off)    │        │  ** PAUSED **   │
                    └─────────────────┘        │  ESTOP AKTIF    │
                             ▲                 └────────┬────────┘
                             │                         │
                             │  Tekan * (STOP)         │ Emergency
                             │                         │ dilepas
                             │  ┌──────────────────┐   │
                             └──┤  EMERG MENU       │◄──┘
                                │  ESTOP RELEASED   │
                                │  *=STOP  #=RESUME │
                                └──────────────────┘
```

---

## 7. Referensi LCD & Keypad

### Tampilan LCD Per State

| State | Baris 0 | Baris 1 |
|---|---|---|
| STOP (AUTO) | ` SISTEM CHOOPER ` | `SP:0300  [AUTO] ` |
| STOP (MANUAL) | ` SISTEM CHOOPER ` | `PW:0512  [MANU] ` |
| RUN (AUTO) | `RUN  280/ 300RPM` | `PWM:0387  AUTO  ` |
| RUN (MANUAL) | `MAN    0/ 300RPM` | `PWM:0600 MANUAL ` |
| PAUSE | `  ** PAUSED **  ` | ` ESTOP AKTIF    ` |
| EMERG_MENU | ` ESTOP RELEASED ` | `*=STOP  #=RESUME` |

### Layout Keypad 4×4

```
┌───┬───┬───┬───┐
│ 1 │ 2 │ 3 │ A │  ← A: Input RPM (saat STOP)
├───┼───┼───┼───┤
│ 4 │ 5 │ 6 │ B │  ← B: Input PWM Manual (saat STOP)
├───┼───┼───┼───┤
│ 7 │ 8 │ 9 │ C │  ← C: Toggle AUTO/MANUAL (saat STOP)
├───┼───┼───┼───┤
│ * │ 0 │ # │ D │  ← D: Konfirmasi input
└───┴───┴───┴───┘    *: Backspace / Batal
                     #: Resume (di EMERG_MENU)
                     *: Stop   (di EMERG_MENU)
```

### Fungsi Keypad Per State

| Tombol | State STOP | State RUN | EMERG_MENU | Input mode |
|---|---|---|---|---|
| `A` | Masuk input RPM | - | - | - |
| `B` | Masuk input PWM | - | - | - |
| `C` | Toggle AUTO/MANUAL | - | - | Clear semua digit |
| `D` | - | - | - | Konfirmasi simpan |
| `*` | - | - | STOP | Hapus digit / Batal |
| `#` | - | - | RESUME | - |
| `0`-`9` | - | - | - | Input angka |

---

## 8. Serial Command

Firmware mendukung kendali penuh melalui **Serial Monitor** (baud 115200). Semua perintah dikirim dengan menekan **Enter** setelah mengetik.

Daftar perintah ditampilkan otomatis di Serial Monitor saat ESP32 selesai boot.

### 8.1 Daftar Perintah

| Perintah | Contoh | Keterangan |
|---|---|---|
| `help` / `h` / `?` | `help` | Tampilkan daftar semua perintah |
| `status` / `st` | `status` | Tampilkan status sistem saat ini |
| `start` / `s` | `start` | Jalankan motor |
| `stop` / `x` | `stop` | Hentikan motor |
| `resume` | `resume` | Lanjutkan setelah emergency dilepas |
| `r` / `restart` | `r` | Restart ESP32 |
| `rpm=<nilai>` | `rpm=500` | Set setpoint RPM (100–4000) |
| `pwm=<nilai>` | `pwm=600` | Set nilai PWM manual (0–1023) |
| `mode=auto` | `mode=auto` | Ganti ke mode PID otomatis |
| `mode=manual` | `mode=manual` | Ganti ke mode PWM langsung |
| `kp=<nilai>` | `kp=2.5` | Set PID Kp (0.1–10.0) |
| `ki=<nilai>` | `ki=0.3` | Set PID Ki (0.0–5.0) |
| `kd=<nilai>` | `kd=0.05` | Set PID Kd (0.0–2.0) |
| `calib=<nilai>` | `calib=1.46` | Set faktor kalibrasi RPM (0.1–5.0) |

> Perintah tidak case-sensitive. `RPM=500`, `rpm=500`, `Rpm=500` semua valid.

### 8.2 Contoh Output `status`

```
--- STATUS ---
  State       : RUN
  Mode        : AUTO
  Current RPM : 297.3
  Setpoint RPM: 300
  Current PWM : 412
  Manual PWM  : 0
  SP Achieved : YES
  ESTOP Active: NO
  Kp / Ki / Kd: 2.000 / 0.500 / 0.100
  Calib RPM   : 1.340
--------------
```

### 8.3 Sesi Tuning PID via Serial

Contoh sesi tuning lengkap tanpa perlu upload ulang firmware:

```
status                   → lihat kondisi awal
rpm=400                  → set target 400 RPM
start                    → jalankan motor
status                   → pantau RPM vs setpoint
kp=3.0                   → naikkan Kp jika respon lambat
ki=0.2                   → turunkan Ki jika osilasi
kd=0.05                  → tambah Kd jika overshoot
status                   → verifikasi hasil
stop                     → hentikan
```

> Semua perubahan via serial langsung tersimpan ke **NVS** — tidak hilang saat restart.

### 8.4 Sesi Kalibrasi RPM via Serial

```
start                    → jalankan motor
status                   → catat "Current RPM" yang terbaca firmware
                         → ukur RPM aktual dengan tachometer
calib=1.46               → masukkan nilai baru (lihat rumus di Bab 11)
status                   → verifikasi apakah RPM sudah mendekati aktual
stop
```

---

## 9. Arsitektur Software

### 8.1 Struktur RTOS

Firmware menggunakan 3 FreeRTOS task yang berjalan paralel:

```
Core 1                          Core 0
──────────────────────          ──────────────────────
TaskRPM  (Prio 5, 1ms)         TaskUI   (Prio 3, 50ms)
  └─ Baca ISR data               └─ Scan keypad + switch
  └─ Hitung RPM (EMA)            └─ Update LCD
  └─ Update g_sys.current_rpm    └─ Kirim pending_cmd

TaskPID  (Prio 4, 100ms)
  └─ Eksekusi pending_cmd
  └─ Baca ESTOP
  └─ PID Compute → hw_setPWM
  └─ Update g_sys.state
```

### 8.2 Shared State (g_sys)

Semua data sistem tersimpan dalam satu struct `SystemState g_sys` yang dilindungi oleh `xMutexState`:

```cpp
struct SystemState {
  float      current_rpm;       // RPM aktual (dari TaskRPM)
  int        current_pwm;       // PWM yang sedang dipakai
  int        setpoint_rpm;      // target RPM (mode AUTO)
  double     kp, ki, kd;        // parameter PID
  SysState   state;             // ST_STOP / ST_RUN / ST_PAUSE
  bool       setpoint_achieved; // true jika RPM sudah di range setpoint
  bool       estop_active;      // true jika emergency ditekan
  PendingCmd pending_cmd;       // command dari UI ke TaskPID
  CtrlMode   ctrl_mode;         // MODE_AUTO / MODE_MANUAL
  int        manual_pwm;        // nilai PWM manual
  float      calib_rpm;         // faktor kalibrasi sensor
};
```

### 8.3 Snapshot Pattern

Tidak ada task yang memegang mutex lebih dari ~50µs. Pola yang digunakan:

```
1. Ambil mutex → copy g_sys ke local snap → lepas mutex
2. Proses snap di luar mutex (boleh lambat)
3. Tulis hasil → ambil mutex → update g_sys → lepas mutex
```

Macro `SNAP_BEGIN()` mengimplementasikan langkah 1, `SYS_WRITE(field, val)` mengimplementasikan langkah 3.

### 8.4 Perhitungan RPM

ISR `pulseISR()` mencatat waktu antar pulse menggunakan `micros()`. TaskRPM mengkonversi ke RPM dan menerapkan **EMA (Exponential Moving Average)** untuk smoothing:

```
rpm_raw      = (60_000_000 / (period_µs × PULSE_PER_REV)) × calib_factor
rpm_filtered = α × rpm_raw + (1 - α) × rpm_filtered_prev
```

- `α = 0.15` → smoothing kuat, lag ~7 update
- Jika tidak ada pulse selama 1.5 detik → RPM di-set ke 0
- Pulse yang menghasilkan RPM > 1.5× MAX_RPM ditolak sebagai noise

### 8.5 State Machine

```
ST_STOP  ──[CMD_START]──→  ST_RUN
ST_RUN   ──[CMD_STOP]───→  ST_STOP
ST_RUN   ──[ESTOP LOW]──→  ST_PAUSE
ST_PAUSE ──[CMD_STOP]───→  ST_STOP
ST_PAUSE ──[CMD_RESUME]─→  ST_RUN
```

Transisi hanya dilakukan oleh **TaskPID**. TaskUI dan TaskRPM hanya membaca state, tidak mengubahnya langsung.

### 8.6 NVS (Non-Volatile Storage)

Parameter tersimpan otomatis di flash ESP32 menggunakan namespace `"chooper"`:

| Key NVS | Field | Default |
|---|---|---|
| `setrpm` | setpoint_rpm | 300 |
| `pidkp` | kp | 2.0 |
| `pidki` | ki | 0.5 |
| `pidkd` | kd | 0.1 |
| `calibrpm` | calib_rpm | 1.34 |
| `ctrlmode` | ctrl_mode | AUTO (0) |
| `manpwm` | manual_pwm | 0 |

---

## 10. Konfigurasi & Tuning PID

### 9.1 Parameter Default

```cpp
#define DEFAULT_KP  2.0
#define DEFAULT_KI  0.5
#define DEFAULT_KD  0.1
```

### 9.2 Cara Mengubah Parameter PID

Parameter PID saat ini hanya bisa diubah melalui kode (di bagian `#define DEFAULT_*`), kemudian **upload ulang firmware**. Setelah diubah, nilai baru disimpan ke NVS dan dipakai pada sesi berikutnya.

Untuk mengubah dari Serial Monitor tanpa upload ulang, gunakan perintah berikut (jika ditambahkan handler serial — belum ada di versi ini):

```
Kp=2.5 Ki=0.3 Kd=0.05
```

### 9.3 Panduan Tuning PID Manual

Metode **Ziegler-Nichols** yang disederhanakan:

**Langkah 1 — Temukan Ku (ultimate gain):**
1. Set `Ki = 0`, `Kd = 0`
2. Naikkan `Kp` perlahan-lahan
3. Catat nilai `Kp` di mana RPM mulai **osilasi stabil** (Ku)
4. Catat periode osilasi (Tu) dalam detik

**Langkah 2 — Hitung parameter:**

| Tipe Kontrol | Kp | Ki | Kd |
|---|---|---|---|
| P only | `0.5 × Ku` | 0 | 0 |
| PI | `0.45 × Ku` | `0.54 × Ku / Tu` | 0 |
| PID | `0.6 × Ku` | `1.2 × Ku / Tu` | `0.075 × Ku × Tu` |

**Tanda parameter tidak optimal:**

| Gejala | Kemungkinan Penyebab | Solusi |
|---|---|---|
| RPM overshoot besar | Kp terlalu tinggi | Turunkan Kp |
| RPM naik lambat | Kp terlalu rendah | Naikkan Kp |
| RPM tidak pernah pas, selalu error | Ki terlalu rendah | Naikkan Ki |
| RPM osilasi setelah stabil | Ki terlalu tinggi | Turunkan Ki |
| RPM bereaksi kasar saat noise | Kd terlalu tinggi | Turunkan Kd |

### 9.4 PWM Minimum (Spinup)

Konstanta `PWM_MIN = 190` mencegah motor stall saat spinup awal. Saat `current_rpm < 30 RPM` dan PID menghasilkan output kecil, PWM dinaikkan paksa ke 190 agar motor bisa berputar melewati inersia statis. Setelah motor berputar, PID bebas mengatur PWM tanpa floor.

Jika motor Anda membutuhkan nilai minimum berbeda:
```cpp
#define PWM_MIN   190   // ubah nilai ini
```

---

## 11. Kalibrasi RPM

Faktor kalibrasi `calib_rpm` digunakan untuk mengkoreksi perbedaan antara RPM yang dihitung firmware dengan RPM aktual (diukur dengan tachometer eksternal).

### Formula Koreksi

```
calib_baru = calib_lama × (rpm_aktual / rpm_terbaca)
```

**Contoh:**
- Tachometer menunjukkan: 350 RPM
- LCD menampilkan: 320 RPM
- `calib_lama = 1.34`
- `calib_baru = 1.34 × (350 / 320) = 1.466`

### Cara Mengubah Nilai Kalibrasi

Ubah konstanta di kode:
```cpp
#define RPM_CALIB_DEF  1.34f   // ubah ke nilai baru
```

Kemudian upload ulang firmware. Nilai akan tersimpan ke NVS pada sesi pertama.

---

## 12. Troubleshooting

### LCD tidak menampilkan apapun

| Kemungkinan | Solusi |
|---|---|
| Alamat I2C salah | Scan I2C bus, pastikan LCD ada di `0x27`. Coba juga `0x3F` |
| Kontras terlalu rendah | Putar trimmer di belakang modul LCD |
| Kabel SDA/SCL tertukar | Periksa wiring GPIO 21 (SDA) dan GPIO 22 (SCL) |
| VCC kurang | Pastikan LCD mendapat 5V |

### Keypad tidak merespon

| Kemungkinan | Solusi |
|---|---|
| Alamat I2C salah | Pastikan keypad ada di `0x20` |
| Konflik alamat I2C | Pastikan LCD `0x27` ≠ keypad `0x20` |
| Pull-up I2C tidak ada | Tambahkan resistor pull-up 4.7kΩ ke SDA & SCL |

### RPM selalu 0 atau tidak stabil

| Kemungkinan | Solusi |
|---|---|
| Sensor tidak menghasilkan pulse | Periksa wiring GPIO 27 dan power sensor |
| Tegangan sensor bukan 3.3V | Gunakan pembagi tegangan atau level shifter |
| Debounce terlalu ketat | Turunkan `DEBOUNCE_US` (default 8000µs) |
| `PULSE_PER_REV` salah | Sesuaikan dengan jumlah magnet/slot encoder |

### Motor tidak mau berputar

| Kemungkinan | Solusi |
|---|---|
| Emergency aktif | Lepas emergency switch |
| `PWM_MIN` terlalu kecil | Naikkan nilai `PWM_MIN` |
| Driver motor tidak mendapat sinyal | Periksa wiring GPIO 26 ke driver |
| Setpoint RPM terlalu rendah | Set minimal 100 RPM |

### Motor berputar kencang tidak terkontrol (mode AUTO)

| Kemungkinan | Solusi |
|---|---|
| Kp terlalu besar | Turunkan Kp, mulai dari `0.5` |
| Sensor RPM tidak terbaca | RPM input PID = 0, PID memaksimalkan output |
| Setpoint sangat tinggi | Verifikasi MAX_RPM sesuai kapasitas motor |

### Upload firmware gagal

```
error: Failed to open COM port
```

1. Tahan tombol **BOOT** di ESP32 saat klik Upload
2. Setelah progress bar muncul, lepas tombol BOOT
3. Pastikan tidak ada program lain yang menggunakan COM port tersebut
4. Coba kabel USB yang berbeda

### Serial Monitor menampilkan karakter aneh

Pastikan baud rate Serial Monitor di-set ke **115200**.

---

## 13. Referensi Konstanta

Semua konstanta yang bisa disesuaikan ada di bagian atas `raaf.ino`:

### Pin

```cpp
#define SDA_PIN    21    // I2C data
#define SCL_PIN    22    // I2C clock
#define MOTOR_PIN  26    // output PWM ke driver motor
#define PULSE_PIN  27    // input dari sensor RPM
#define START_PIN  18    // tombol start/stop
#define ESTOP_PIN  19    // tombol emergency
```

### I2C Address

```cpp
#define LCD_ADDR    0x27   // alamat I2C modul LCD
#define KEYPAD_ADDR 0x20   // alamat I2C modul keypad
```

### PWM Motor

```cpp
#define PWM_FREQ  5000    // frekuensi PWM dalam Hz
#define PWM_RES   10      // resolusi bit (10-bit = 0–1023)
#define PWM_MIN   190     // PWM minimum saat spinup (anti-stall)
#define PWM_MAX   1023    // PWM maksimum
```

### Sensor RPM

```cpp
#define PULSE_PER_REV  2        // jumlah pulse per putaran
#define DEBOUNCE_US    8000     // debounce ISR dalam mikrodetik
#define RPM_TIMEOUT_US 1500000  // timeout tanpa pulse → RPM = 0
#define RPM_CALIB_DEF  1.34f    // faktor kalibrasi default
#define RPM_EMA_ALPHA  0.15f    // bobot EMA (0.0–1.0, makin besar makin responsif)
```

### Batas RPM

```cpp
#define MIN_RPM        100    // setpoint minimum yang bisa diinput
#define MAX_RPM        4000   // setpoint maksimum
#define HYSTERESIS_RPM 50     // toleransi ±RPM untuk deteksi "setpoint achieved"
```

### Nilai Default

```cpp
#define DEFAULT_RPM  300    // setpoint RPM saat pertama kali (sebelum diubah)
#define DEFAULT_KP   2.0    // Proportional gain default
#define DEFAULT_KI   0.5    // Integral gain default
#define DEFAULT_KD   0.1    // Derivative gain default
```

---

## Catatan Versi

| Versi | Keterangan |
|---|---|
| 1.0 | Rilis pertama — kontrol PID tanpa batas waktu, mode AUTO + MANUAL, RTOS 3 task |

---

*Dokumentasi ini dibuat untuk firmware `raaf.ino` — Sistem Chooper ESP32 RTOS Edition.*
