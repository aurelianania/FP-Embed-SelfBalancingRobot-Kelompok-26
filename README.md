# Self-Balancing Robot

## 1. Judul & Identitas Kelompok

**Proyek:** Self-Balancing Robot, Final Project Praktikum Sistem Tertanam 2026/2027
**Kelompok:** [ISI: nomor kelompok]

| No | Nama Lengkap | NRP |
|---|---|---|
| 1 | Nania Aurelia Dewi Cahyani | 5024241059 |
| 2 | Anisa Hasna Mufida | 5024241071 |
| 3 | Vinsen Dwi Putra | 5024241094 |

## 2. Latar Belakang & Tujuan

Robot dua roda adalah sistem *inverted pendulum*: pusat massanya berada di atas poros roda, sehingga secara alami tidak stabil. Sedikit saja miring, gravitasi memperbesar kemiringan tersebut. Agar tetap berdiri, roda harus bergerak ke arah jatuhnya badan sehingga titik tumpu kembali berada di bawah pusat massa. Masalahnya, koreksi harus dilakukan sangat cepat (konstanta waktu jatuh bebas robot ini sekitar 83 ms) dan dengan motor DC murah yang punya keterbatasan torsi dan *deadzone*.

**Tujuan:**
1. Robot berdiri seimbang tanpa jatuh.
2. Robot dapat dikendalikan dari ponsel melalui WiFi (web gamepad: maju, mundur, belok).
3. Robot berjalan maju tanpa jatuh.

**Target dan capaian performa:**

| Besaran | Target | Capaian |
|---|---|---|
| Jarak tempuh maju tanpa jatuh | [ISI: target (m)] | [ISI: jarak terjauh (m), dari Tabel 6.1] |
| Kecepatan rata-rata maju | [ISI: target (m/s)] | [ISI: kecepatan rata-rata (m/s), dari Tabel 6.1] |

## 3. Spesifikasi Hardware & Bill of Materials

| Komponen | Spesifikasi | Jumlah | Harga satuan (Rp) | Subtotal (Rp) |
|---|---|---|---|---|
| Mikrokontroler | ESP32 NodeMCU-32S (38 pin) | 1 | Rp75,000 | Rp75,000 |
| Adapter terminal ESP | Adapter/terminal screw untuk ESP32 38 pin | 1 | Rp19,850 | Rp19,850 |
| Sensor IMU | MPU6500 (I2C) | 1 | Rp32,000 | Rp32,000 |
| Motor driver | L293D mini dual H-bridge | 1 | Rp28,500 | Rp28,500 |
| Motor DC | TT gearmotor 1:48 | 2 | [ISI] | [ISI] |
| Roda | Diameter 65 mm | 2 | [ISI] | [ISI] |
| Baterai | 18650, disusun 2S (7,4 V) + holder | 2 | Rp7,000 | Rp14,000 |
| Regulator | LM2596 step-down, diset 5 V | 1 | Rp30,000 | Rp30,000 |
| Kapasitor | 1000 µF | 1 | Rp2,000 | Rp2,000 |
| Sasis | Rangka 3 tingkat hasil cetak 3D (filamen: [ISI: jenis, mis. PLA]) + bracket motor | 1 set | Rp90,000 | Rp90,000 |
| Mur | Mur Stainless Steel M3 | 40 | Rp650 | Rp26,000 |
| Baut | Baut 12 mm | 1 pack | Rp12,000 | Rp12,000 |
| Baut | Baut 25 mm | 10 | Rp374 | Rp3,740 |
| **Total biaya riil** | | | | **[ISI]** |

## 4. Arsitektur Sistem & Wiring Diagram

### 4.1 Blok Diagram Sistem

```mermaid
flowchart LR
    HP["Ponsel (WiFi, web gamepad)"] -->|perintah gerak, tuning| ESP
    IMU["MPU6500"] -->|accel + gyro, I2C| ESP
    subgraph ESP["ESP32, controlTask 200 Hz (Core 1)"]
        F["Complementary filter (accel-gated)"] --> C["Kontrol H1 Hybrid: PID sudut + estimator kecepatan roda + auto-trim"]
    end
    C -->|PWM 1 kHz| D["L293D"]
    D --> M["2 motor TT + roda"]
    M -->|badan robot bergerak| IMU
```

### 4.2 Skematik Wiring

![Skematik wiring](assets/wiring.png)

### 4.3 Power Management

| Jalur | Sumber | Tegangan | Beban |
|---|---|---|---|
| Daya motor | Baterai 2S langsung | 7,4 V (penuh 8,4 V) | L293D (daya motor), motor |
| Daya logika | Output LM2596 | 5,0 V | ESP32, logika L293D |
| Daya sensor | Regulator onboard ESP32 | 3,3 V | MPU6500 |

Daya motor dan logika dipisah agar lonjakan arus serta penurunan tegangan akibat motor tidak mudah membuat ESP32 *reset* atau mengganggu pembacaan sensor. Semua GND disatukan agar sinyal punya referensi yang sama.

**Catatan keselamatan:** jangan menghubungkan USB selagi baterai menyuplai pin 5V ESP32.

### 4.4 Tabel Pinout

| Dari | Ke | Fungsi |
|---|---|---|
| Baterai (+) | LM2596 IN+ dan L293D VCC motor | Sumber daya |
| Baterai (−) | GND bersama | Referensi |
| LM2596 OUT+ | ESP32 5V/VIN dan L293D +5V | Daya logika |
| LM2596 IN−/OUT− | GND bersama | Referensi |
| ESP32 3V3 | MPU6500 VCC | Daya sensor |
| ESP32 GND | GND bersama | Referensi |
| ESP32 GPIO32 | MPU6500 SDA | Data I2C |
| ESP32 GPIO33 | MPU6500 SCL | Clock I2C |
| MPU6500 GND, AD0 | GND bersama | Referensi, alamat 0x68 |
| ESP32 GPIO26 | L293D IN1 | Motor 1 (kiri) |
| ESP32 GPIO27 | L293D IN2 | Motor 1 (kiri) |
| ESP32 GPIO14 | L293D IN3 | Motor 2 (kanan) |
| ESP32 GPIO13 | L293D IN4 | Motor 2 (kanan) |
| L293D GND | GND bersama | Referensi |
| L293D OUT1, OUT2 | Motor 1 | Output motor |
| L293D OUT3, OUT4 | Motor 2 | Output motor |

Jumper EN1 dan EN2 pada L293D terpasang; PWM 1 kHz diberikan langsung ke pin IN. Arah putar motor dikoreksi di kode (`MOTOR_L_DIR = -1`, `MOTOR_R_DIR = -1`).

### 4.5 Struktur Repositori

| Path | Isi |
|---|---|
| `src/main.cpp` | Firmware: WiFi AP `BalanceBot` + HTTP server, `controlTask` 200 Hz di Core 1, penyimpanan NVS, telemetri |
| `src/web_ui.h` | Halaman web gamepad dan panel tuning (disajikan di `http://192.168.4.1`) |
| `test/sim_balance.py`, `test/sim_balance_l293d.m` | Simulasi fisika Python dan MATLAB untuk driver L293D |
| `assets/cad/` | STL desain sasis v8 (3 tingkat + bracket motor) |

## 5. Implementasi Metode

### 5.1 Akuisisi Data & Filtering

MPU6500 dibaca melalui I2C (400 kHz) setiap 5 ms (200 Hz) oleh `controlTask`, yang menjadi satu-satunya pemilik I2C dan PWM. Rentang akselerometer ±2 g, gyroscope ±500 °/s, dengan *low-pass filter* internal sekitar 41 Hz pada keduanya. Selang waktu `dt` dihitung dari waktu nyata (`micros()`), bukan nilai tetap, sehingga tidak terjadi lonjakan integrasi bila loop sempat terlambat.

**Kalibrasi bias gyro:** saat dinyalakan, 400 sampel dirata-rata untuk mendapat offset gyro pitch dan yaw. Robot harus diam pada saat itu. Hasilnya disimpan ke NVS dan dapat diulang lewat perintah `o`.

- Akselerometer memberi sudut absolut, tetapi sangat terpengaruh getaran motor dan percepatan mendadak.
- Gyroscope halus dan cepat, tetapi hasil integrasinya mengalami *drift*.

Keduanya digabung dengan **Complementary Filter** yang diberi gerbang akselerometer (*accel-gated*): bila besar vektor percepatan menyimpang lebih dari 0,12 g dari 1 g (misalnya saat tabrakan atau pengereman mendadak), bobot gyro dinaikkan sehingga sudut palsu dari akselerometer ditolak.

```cpp
accAngle = atan2f(ay, az) * RAD_TO_DEG;
aMag     = sqrtf(ax*ax + ay*ay + az*az);
alphaEff = (fabsf(aMag - 1.0f) > 0.12f) ? 0.9995f : ALPHA;     // ALPHA = 0.995
angle    = alphaEff * (angle + gyroRate * dt) + (1.0f - alphaEff) * accAngle;
```

Nilai `ALPHA` = 0,995 pada 200 Hz setara konstanta waktu sekitar 1 s, dan dinaikkan dari 0,98 agar sudut tidak mudah terganggu getaran motor.

### 5.2 Sistem Kontrol (H1 Hybrid)

Kontrol berjalan di `controlTask` 200 Hz (Core 1, prioritas 5) dan memakai sudut kemiringan dengan struktur PID ditambah peredam kecepatan roda. Karena robot **tidak memiliki encoder**, kecepatan roda ditaksir dari model motor.

```cpp
err      = angle - targetAngle;
integral = constrain(integral + err * dt, -iLimit, iLimit);
output   = Kp*err + Ki*integral + Kd*gyroRate + vTerm;   // dibatasi -255..255
vTerm    = Kv*vhat + kvSlow*vhatLpf;                     // dibatasi ±225
```

**Setpoint keseimbangan:** **-0,60°**, titik seimbang hasil pengukuran di lantai keramik (rentang kemiringan terukur -0,38° sampai -0,77°). Perintah `h` menyetel setpoint sama dengan sudut saat ini.

Komponen kontrol:

1. **Suku P, I, D.** Suku D memakai kecepatan sudut gyro langsung agar tidak memperbesar noise. Integral dibatasi (`iLimit`) dan dikempiskan (dikali 0,95 tiap siklus) saat robot berjalan atau kecepatan tinggi, agar berhenti lebih sigap.
2. **Estimator kecepatan roda `vhat`.** Dihitung dari model motor (konstanta `MOTOR_K1`, `MOTOR_K2`, gesekan Coulomb, inersia efektif dari CAD v8) dengan tegangan efektif 4,8 V (7,4 V dikurangi drop L293D sekitar 2,6 V). Hasilnya diumpankan sebagai suku peredam `Kv * vhat`, sehingga robot tidak melaju menjauh lalu jatuh.
3. **Peredam frekuensi terpisah.** `Kv` (cepat) dijaga rendah agar riak osilasi 3 sampai 5 Hz tidak memompa ayunan. Tambahan peredam `kvDrive` saat berjalan dan rem darurat pasca-tabrakan bekerja pada `vhatLpf` (versi terfilter dari `vhat`).
4. **Trim otomatis.** Saat robot berdiri diam, titik tegak digeser pelan-pelan oleh `kt * vhat` (batas ±1,0°) agar robot tidak merayap. Trim dibekukan saat berjalan.
5. **Gerak maju/mundur.** Dilakukan dengan memiringkan `targetAngle` (maksimum `maxLean` = 1,40° pada kecepatan 100%) secara bertahap (4,5 °/s saat mulai, 12 °/s saat berhenti). *Speed governor* mengurangi kemiringan bila kecepatan taksiran sudah mencapai kecepatan jelajah.
6. **Belok.** Selisih PWM kiri dan kanan (maksimum `maxTurn` = 75), diramp halus 350 PWM/s dan diskalakan 0,6 saat sambil berjalan. Saat tidak belok, pengunci arah dari gyro-Z (`yawKp`) mencegah robot berputar pada satu roda.
7. **Kompensasi deadzone.** Motor TT baru berputar pada PWM besar, sehingga perintah dipetakan ke rentang `dz`..255 secara terpisah untuk motor kiri dan kanan. Zona 0 sampai 10 PWM di-ramp halus untuk mengurangi celah asimetri.

**Pengaman:**
- Motor mati bila kemiringan terhadap setpoint melebihi 40°. Kontrol aktif kembali otomatis saat robot ditegakkan dalam ±5°.
- Motor mati bila pembacaan I2C gagal lebih dari 5 kali berturut-turut.
- *Dead-man's switch* WiFi: bila perintah gerak berhenti diterima lebih dari 600 ms, robot berhenti berjalan tetapi tetap menyeimbangkan diri.
- Tombol `stop` atau perintah `e` mematikan motor seketika.

### 5.3 Proses Tuning

| Tahap | Perubahan | Hasil pengamatan |
|---|---|---|
| 1 | Kp=15, Kd=0 | Motor terlalu aktif, robot tidak stabil |
| 2 | Menambah Kd, menaikkan Kp (15–40), Ki=0 | Lebih responsif, tetapi tetap jatuh |
| 3 | Membalik arah motor | Roda mengejar arah jatuh |
| 4 | IMU dipindah dari tepi ke tengah | Posisi sensor diperbaiki, tuning diulang |
| 5 | Menambah Ki=80–120, I_LIMIT=3, deadzone 65 | Robot berdiri tanpa jatuh |
| 6 | Menambah trim otomatis | Robot lebih jarang berpindah, masih sedikit merayap |
| 7 | Menambah estimator kecepatan `vhat` dan peredam `Kv`, parameter dicari dengan simulasi *digital twin* 3-DOF | Mengurangi robot melaju menjauh lalu jatuh (versi H1 Hybrid) |
| 8 | Auto-tuning memakai telemetri 50 Hz (`GET /tel`, 5 detik terakhir), hasil iterasi ke-2: Kp=56 | Respons lebih kuat terhadap kemiringan |
| 9 | Deadzone dinaikkan ke 110 sesuai *breakaway* motor nyata (kiri 120/135, kanan 125/130), Ki=20, iLimit=1,0, `kSpeed` dan `kTrim` dimatikan | `kSpeed` memicu umpan balik positif saat deadzone tinggi, sehingga dimatikan |
| 10 | Setpoint disetel ke -0,60° dan `yawKp` = -0,40 | Titik seimbang sesuai lantai uji, robot tidak berputar pada satu roda |

### 5.4 Parameter Akhir

| Parameter | Nilai | Keterangan |
|---|---|---|
| Kp | 56 | Proporsional sudut |
| Ki | 20 | Integral sudut |
| Kd | 1,00 | Derivatif dari gyro |
| iLimit | 1,0 | Batas integral |
| Kv | 15 | Peredam cepat pada `vhat` |
| kvDrive | 26 | Total peredam saat berjalan |
| kt | -0,15 | Gain auto-trim dari `vhat` |
| kSpeed, kTrim | 0, 0 | Dimatikan |
| **Setpoint sudut** | **-0,60°** | Titik seimbang |
| maxLean | 1,40° | Kemiringan maksimum saat berjalan |
| maxTurn | 75 | Tambahan PWM belok maksimum |
| dzL / dzR | 110 / 110 | Deadzone motor kiri / kanan |
| yawKp | -0,40 | Penahan arah gyro-Z |
| ALPHA | 0,995 | Complementary filter |
| Frekuensi kontrol | 200 Hz | `CTRL_MS` = 5 ms |
| PWM | 1 kHz, 8 bit | Langsung di pin IN L293D |

Parameter dapat diubah langsung saat robot berjalan dan disimpan ke NVS (perintah `f`).

### 5.5 Kontrol WiFi & Perintah

Bluetooth Classic dimatikan sepenuhnya agar hanya satu radio aktif, sehingga ESP32 lebih adem dan bebas jitter. Robot membuat *access point* WiFi:

| Item | Nilai |
|---|---|
| SSID | `BalanceBot` |
| Password | `balance123` |
| URL web gamepad | `http://192.168.4.1` |
| API | `GET /status` (JSON), `GET /tel` (CSV 50 Hz, 5 detik), `POST /command` |

Perintah melalui `POST /command` (atau tombol di halaman web):

| Perintah | Fungsi |
|---|---|
| `move <maju> <belok>` | Gerak, masing-masing -1, 0, atau 1 (berlaku 600 ms) |
| `speed <30..100>` | Level kecepatan (%) |
| `arm` / `stop` | Motor ON / OFF |
| `zero` | Setpoint disamakan dengan sudut saat ini |
| `calib` | Kalibrasi ulang gyro (motor harus OFF dan robot diam) |
| `save` / `default` | Simpan ke NVS / pulihkan default ke RAM |
| `tune ...` | Terapkan 11 parameter sekaligus secara langsung |
| perintah teks (tabel di bawah) | Diteruskan ke antarmuka perintah |

Perintah teks (USB Serial Monitor 115200 atau `POST /command`):

| Perintah | Fungsi | Perintah | Fungsi |
|---|---|---|---|
| `p` / `i` / `d` | Kp / Ki / Kd | `s` | Setpoint (°) |
| `n` | Kv | `h` | Set zero |
| `nd` | kvDrive | `a` / `t` | maxLean / maxTurn |
| `j` | kt (trim) | `z` / `zl` / `zr` | Deadzone semua / kiri / kanan |
| `k` / `g` | kSpeed / kTrim | `y` | yawKp |
| `b` | iLimit | `e` | Motor ON/OFF |
| `m` / `ml` / `mr` | Tes motor | `o` | Kalibrasi gyro ulang |
| `l` / `r` | Log CSV / raw IMU | `c` / `f` / `f 0` | Config / simpan NVS / default |

Karakter gerak satu huruf kompatibel dengan aplikasi *Arduino Bluetooth RC Car* (`F/B/L/R/G/I/H/J`, `S/D`, `0..9`, `q`) hanya diterima lewat USB Serial.

## 6. Hasil Pengujian & Data Eksperimen

### 6.1 Uji Performa

| Percobaan | Parameter (Kp / Ki / Kd / setpoint) | Jarak (m) | Waktu (s) | Kecepatan rata-rata (m/s) | Status | Catatan |
|---|---|---|---|---|---|---|
| 1 | 15 / 0 / 0 / 0 | – | – | – | Tidak stabil | Motor terlalu aktif, tidak ada peredaman |
| 2 | 30 / 0 / 1,2 / 0 | – | – | – | Jatuh | Ngeluyur lalu jatuh |
| 3 | 40 / 0 / 1,8 / 1,0 | – | – | – | Jatuh | Jatuh ke sisi sudut negatif |
| 4 | 40 / 0 / 1,2 / -0,15 | – | – | – | Jatuh | Jatuh ke sisi sudut positif |
| 5 | 35 / 120 / 1,2 / -0,1 | – | – | – | Berhasil berdiri | Tidak jatuh, tetapi masih berpindah-pindah |
| 6 | 35 / 120 / 1,2 / -0,1 + trim otomatis 0,6 | – | – | – | Berhasil berdiri | Lebih jarang berpindah, belum diam sempurna |
| 7 (lintasan) | [ISI] | [ISI] | [ISI] | [ISI] | [ISI: berhasil/jatuh] | [ISI] |
| 8 (lintasan) | [ISI] | [ISI] | [ISI] | [ISI] | [ISI] | [ISI] |
| 9 (lintasan) | [ISI] | [ISI] | [ISI] | [ISI] | [ISI] | [ISI] |
| 10 (lintasan) | [ISI] | [ISI] | [ISI] | [ISI] | [ISI] | [ISI] |

Percobaan 1 sampai 6 adalah uji keseimbangan di tempat dengan PID dasar (sebelum estimator kecepatan ditambahkan), sehingga jarak dan waktu tidak diukur ("–"). Percobaan lintasan memakai firmware H1 Hybrid dengan parameter pada Bagian 5.4 (Kp 56 / Ki 20 / Kd 1,0 / setpoint -0,60°) bila tidak dicatat lain. Kecepatan rata-rata = jarak ÷ waktu. Panjang lintasan uji: [ISI: panjang lintasan (m)].

**Hasil keseimbangan dasar:**
- **Berdiri:** sudah mampu berdiri tanpa jatuh.
- **Diam di tempat:** belum sempurna, robot masih merayap maju-mundur karena tidak memakai encoder.
- **Bergerak:** [ISI: sudah/belum stabil saat maju, mundur, dan belok]

**Ringkasan lintasan:** jarak terjauh [ISI] m, kecepatan rata-rata [ISI] m/s, tingkat keberhasilan [ISI] dari [ISI] percobaan.

## 7. Analisis Kendala & Evaluasi

| Kendala | Penyebab | Solusi |
|---|---|---|
| Robot berosilasi dan overshoot | Kd = 0, tidak ada peredaman | Menambah suku D dari gyro (Kd = 1,0 meredam getaran sekitar 10 Hz tanpa membuat robot berayun) |
| Robot selalu jatuh walau PID diubah | Arah motor terbalik | Membalik arah motor di kode (`MOTOR_L_DIR`, `MOTOR_R_DIR` = -1) |
| Roda terlambat bergerak saat miring kecil (*deadzone* motor) | Motor TT tidak berputar pada PWM kecil; *breakaway* nyata 120/135 (kiri) dan 125/130 (kanan) | Deadzone dinaikkan 40 → 65 → 110, dipisah kiri/kanan (`dzL`, `dzR`), perintah dipetakan ke rentang deadzone..255 dengan zona halus 0–10 PWM |
| Roda kalah cepat dengan jatuhnya badan | Koreksi PD saja kurang kuat; motor TT terbatas | Menambah suku Ki dengan batas integral, lalu peredam kecepatan `Kv` |
| Robot melaju menjauh lalu jatuh, serta merayap saat diam | Tanpa encoder, kecepatan roda tidak diketahui | Estimator kecepatan `vhat` dari model motor, peredam `Kv`/`kvDrive`, auto-trim `kt` (±1°), *speed governor* saat berjalan |
| Umpan balik positif saat deadzone tinggi | Rem dari `kSpeed` (proxy kecepatan dari output) ikut memperkuat osilasi | `kSpeed` dan `kTrim` dimatikan (0) |
| Getaran motor mengganggu sudut dari akselerometer | Akselerometer sensitif terhadap getaran dan percepatan mendadak | `ALPHA` dinaikkan 0,98 → 0,995, filter internal MPU ±41 Hz, dan *accel-gated* filter yang menolak lonjakan sudut palsu saat tabrakan atau pengereman |
| Robot berputar pada satu roda saat diam | Selisih karakteristik motor kiri dan kanan | Pengunci arah gyro-Z (`yawKp`) dan deadzone terpisah |
| Jitter loop kontrol akibat WiFi dan Bluetooth | Dua radio aktif membebani ESP32 | Bluetooth dimatikan, hanya WiFi AP; `controlTask` dipasang di Core 1 prioritas 5, `dt` dihitung dari waktu nyata |
| Posisi IMU di tepi | Diduga memengaruhi pembacaan sudut | IMU dipindah ke tengah |
| Titik berat (CoG) cukup tinggi | Estimasi CAD: pusat massa sekitar 68 mm di atas as roda, massa total sekitar 425 g | Rangka 3 tingkat; loop kontrol 200 Hz agar cukup cepat terhadap laju jatuh (sekitar 12 rad/s) |
| Tegangan efektif motor turun | Drop L293D sekitar 2,6 V dan tegangan baterai 2S yang menurun | Drop L293D dimasukkan ke model estimator (tegangan efektif 4,8 V) |
| L293D panas bila motor stall/osilasi lama | Batas arus sekitar 600 mA per kanal kontinyu, tanpa heatsink | Motor mati otomatis bila miring melebihi 40°; hindari osilasi berkepanjangan |

**Evaluasi:** pada sudut besar, output PWM sering mencapai batas 255, sehingga kemampuan pemulihan dibatasi oleh motor dan catu daya. Estimator kecepatan berbasis model hanya perkiraan, sehingga robot belum bisa diam presisi di satu titik. Pengembangan berikutnya: motor ber-encoder untuk kontrol posisi dan kecepatan, serta driver motor dengan drop tegangan lebih kecil (MOSFET).

## 8. Kesimpulan & Video Demonstrasi

- Complementary filter dengan gerbang akselerometer dan kontrol H1 Hybrid (PID sudut + estimator kecepatan roda + auto-trim) pada ESP32 (200 Hz) berhasil membuat robot berdiri seimbang.
- Arah motor, setpoint (-0,60°), deadzone yang disetel per motor, dan peredam kecepatan `Kv` adalah faktor yang paling menentukan.
- Tanpa encoder, robot masih dapat bergeser perlahan dan tidak dapat mempertahankan satu titik secara presisi.
- Robot dapat dikendalikan dari ponsel melalui WiFi (web gamepad di `http://192.168.4.1`) untuk maju, mundur, dan belok, serta dapat dituning langsung saat berjalan.
- Performa berjalan maju: [ISI: ringkasan, mis. "menempuh X m dalam Y s (Z m/s) tanpa jatuh pada N dari M percobaan"]

**Video demo:** [ISI: tautan YouTube/Drive]