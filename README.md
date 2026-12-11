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
2. Robot dapat dikendalikan dari ponsel melalui Bluetooth (maju, mundur, belok).
3. Robot berjalan maju tanpa jatuh.
 
**Target dan capaian performa:**
 
| Besaran | Target | Capaian |
|---|---|---|
| Jarak tempuh maju tanpa jatuh | [ISI: target (m)] | [ISI: jarak terjauh (m), dari Tabel 6.1] |
| Kecepatan rata-rata maju | [ISI: target (m/s)] | [ISI: kecepatan rata-rata (m/s), dari Tabel 6.1] |
 
## 3. Spesifikasi Hardware & Bill of Materials
 
| Komponen | Spesifikasi | Jumlah | Harga satuan (Rp) | Subtotal (Rp) |
|---|---|---|---|---|
| Mikrokontroler | ESP32 NodeMCU-32S (38 pin) + adapter terminal | 1 | Rp75,000 | Rp75,000 |
| Adapter terminal esp | [ISI] | 1 | Rp19,850 | Rp19,850 |
| Sensor IMU | MPU6500 (I2C) | 1 | Rp32,000 | Rp32,000 |
| Motor driver | L293D mini dual H-bridge | 1 | Rp28,500 | Rp28,500 |
| Motor DC | TT gearmotor 1:48 | 2 | [ISI] | [ISI] |
| Roda | Diameter 65 mm | 2 | [ISI] | [ISI] |
| Baterai | 18650, disusun 2S (7,4 V) + holder | 2 | Rp7,000 | Rp14,000 |
| Regulator | LM2596 step-down, diset 5 V | 1 | Rp30,000 | Rp30,000 |
| Kapasitor | 1000 µF | 1 | Rp2,000 | Rp2,000 |
| Sasis | Rangka 3 tingkat hasil cetak 3D (filamen: [ISI: jenis, mis. PLA]) + bracket motor | 1 set | Rp90,000 | Rp90,000 |
| Mur | Mur Stainless Steel M3 | 40 | Rp650 | Rp26,000 |
| Baut | Baut 12mm | 1 pack | Rp12,000 | Rp12,000 |
| Baut | Baut 25mm | 10 | Rp374 | Rp3,740 |
| **Total biaya riil** | | | | **[ISI]** |
 
## 4. Arsitektur Sistem & Wiring Diagram
 
### 4.1 Blok Diagram Sistem
 
```mermaid
flowchart LR
    HP["Ponsel (Bluetooth Classic)"] -->|perintah gerak| ESP
    IMU["MPU6500"] -->|accel + gyro, I2C| ESP
    subgraph ESP["ESP32, loop 200 Hz"]
        F["Complementary filter"] --> C["PID + trim otomatis"]
    end
    C -->|PWM| D["L293D"]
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
 
### 4.5 Struktur Repositori
 
| Path | Isi |
|---|---|
| `src/main.cpp` | Firmware (Bluetooth Classic `BalanceBot`, `controlTask` 200 Hz di Core 1) |
| `src/web_ui.h` | Antarmuka web opsional (tidak dipakai saat mode Bluetooth aktif) |
| `test/sim_balance.py`, `test/sim_balance_l293d.m` | Simulasi fisika Python dan MATLAB untuk driver L293D |
| `assets/cad/` | STL desain sasis v8 (3 tingkat + bracket motor) |
 
## 5. Implementasi Metode
 
### 5.1 Akuisisi Data & Filtering
 
MPU6500 dibaca melalui I2C (400 kHz) setiap 5 ms (200 Hz). Rentang akselerometer ±2 g, gyroscope ±500 °/s, dengan *low-pass filter* internal sekitar 41 Hz. Bias gyro dikalibrasi dari 500 sampel saat robot dinyalakan, sehingga robot harus diam pada saat itu.
 
- Akselerometer memberi sudut absolut, tetapi sangat terpengaruh getaran motor.
- Gyroscope halus dan cepat, tetapi hasil integrasinya mengalami *drift*.
 
Keduanya digabung dengan **Complementary Filter**: gyro dipercaya untuk perubahan cepat (*high-pass*), akselerometer untuk koreksi jangka panjang (*low-pass*), sehingga noise getaran teredam dan drift gyro terkoreksi.
 
```cpp
accAngle = atan2(ay, az) * RAD_TO_DEG;
angle = ALPHA * (angle + gyroRate * DT) + (1.0 - ALPHA) * accAngle;   // ALPHA = 0.995, DT = 0.005
```
 
Nilai `ALPHA` dinaikkan dari 0,98 menjadi 0,995 agar sudut tidak mudah terganggu getaran motor.
 
### 5.2 Sistem Kontrol (PID)
 
Kontrol berupa PID sudut yang dijalankan pada task `controlTask` 200 Hz. Keluaran dipakai sebagai PWM kedua motor (dibatasi -255..255).
 
```cpp
err      = angle - targetAngle;
integral = constrain(integral + err * DT, -I_LIMIT, I_LIMIT);
output   = Kp * err + Ki * integral + Kd * gyroRate;
```
 
Suku D memakai kecepatan sudut gyro secara langsung agar tidak memperbesar noise.
 
**Setpoint keseimbangan:** -0,1° (sudut saat badan robot tegak setimbang).
 
**Kompensasi deadzone:** motor TT belum berputar pada PWM kecil, sehingga setiap perintah dipetakan ke rentang `MOTOR_DEADZONE`..255.
 
**Trim otomatis** (mengurangi robot merayap tanpa encoder), aktif saat tidak ada perintah gerak:
 
```cpp
if (output > 10)       trim -= TRIM_RATE * DT;
else if (output < -10) trim += TRIM_RATE * DT;
trim = constrain(trim, -3.0f, 3.0f);
targetAngle = setpoint + leanCur + trim;
```
 
**Gerak:** maju/mundur dilakukan dengan memiringkan `targetAngle` secara bertahap, belok dengan selisih PWM kiri dan kanan.
 
**Pengaman:** arming hanya saat robot tegak (±3°) dan diam selama 1 s; motor mati bila kemiringan melebihi 40°, bila Bluetooth terputus, atau bila baterai di bawah batas cut-off.
 
### 5.3 Proses Tuning
 
| Tahap | Perubahan | Hasil pengamatan |
|---|---|---|
| 1 | Kp=15, Kd=0 | Motor terlalu aktif, robot tidak stabil |
| 2 | Menambah Kd, menaikkan Kp (15–40), Ki=0 | Lebih responsif, tetapi tetap jatuh |
| 3 | Membalik arah motor | Roda mengejar arah jatuh |
| 4 | IMU dipindah dari tepi ke tengah | Posisi sensor diperbaiki, tuning diulang |
| 5 | Menambah Ki=80–120, I_LIMIT=3, deadzone 65 | Robot berdiri tanpa jatuh |
| 6 | Menambah trim otomatis | Robot lebih jarang berpindah, masih sedikit merayap |
 
### 5.4 Parameter Akhir
 
| Parameter | Nilai |
|---|---|
| Kp | 35 |
| Ki | 120 |
| Kd | 1,2 |
| Setpoint sudut | -0,1° |
| I_LIMIT | 3 |
| MOTOR_DEADZONE | 65 |
| ALPHA | 0,995 |
| TRIM_RATE | 0,6 |
 
### 5.5 Kontrol Bluetooth
 
Pairing melalui Bluetooth Classic dengan nama **`BalanceBot`**, kompatibel dengan aplikasi *Arduino Bluetooth RC Car* dan *Serial Bluetooth Terminal*.
 
| Perintah | Fungsi |
|---|---|
| `F` / `B` | Maju / mundur |
| `L` / `R` | Belok kiri / kanan |
| `G` / `I` / `H` / `J` | Diagonal |
| `S` / `D` | Berhenti |
| `0`..`9`, `q` | Level kecepatan |
| `p`, `i`, `d`, ... + angka | Tuning parameter real-time lewat terminal teks (akhiri Enter) |
| `f` | Simpan konfigurasi ke NVS |
 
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
 
Tanda "–" berarti tidak diukur, karena percobaan 1–6 adalah uji keseimbangan di tempat. Kecepatan rata-rata = jarak ÷ waktu. Panjang lintasan uji: [ISI: panjang lintasan (m)].
 
**Hasil keseimbangan dasar:**
- **Berdiri:** sudah mampu berdiri tanpa jatuh.
- **Diam di tempat:** belum sempurna, robot masih merayap maju-mundur karena tidak memakai encoder.
- **Bergerak:** [ISI: sudah/belum stabil saat maju, mundur, dan belok]
 
**Ringkasan lintasan:** jarak terjauh [ISI] m, kecepatan rata-rata [ISI] m/s, tingkat keberhasilan [ISI] dari [ISI] percobaan.
 
## 7. Analisis Kendala & Evaluasi
 
| Kendala | Penyebab | Solusi |
|---|---|---|
| Robot berosilasi dan overshoot | Kd = 0, tidak ada peredaman | Menambah suku D dari gyro |
| Robot selalu jatuh walau PID diubah | Arah motor terbalik | Membalik arah motor di kode |
| Roda terlambat bergerak saat miring kecil (*deadzone* motor) | Motor TT tidak berputar pada PWM kecil | `MOTOR_DEADZONE` dinaikkan dari 40 ke 65 dan perintah dipetakan ke rentang deadzone..255 |
| Roda kalah cepat dengan jatuhnya badan | Koreksi PD saja kurang kuat; motor TT terbatas | Menambah Ki dengan batas integral |
| Getaran motor mengganggu sudut dari akselerometer | Akselerometer sensitif terhadap getaran mekanis | `ALPHA` complementary filter dinaikkan 0,98 → 0,995, filter internal MPU ±41 Hz |
| Posisi IMU di tepi | Diduga memengaruhi pembacaan sudut | IMU dipindah ke tengah |
| Titik berat (CoG) cukup tinggi | Estimasi CAD: pusat massa sekitar 68 mm di atas as roda, massa total sekitar 425 g | Rangka 3 tingkat; loop kontrol 200 Hz agar cukup cepat terhadap laju jatuh (sekitar 12 rad/s) |
| Tegangan efektif motor turun | Drop L293D sekitar 2,6 V dan tegangan baterai 2S yang menurun | Pemantauan tegangan baterai (pembagi tegangan di GPIO36), cut-off 6,0 V |
| L293D panas bila motor stall/osilasi lama | Batas arus sekitar 600 mA per kanal kontinyu, tanpa heatsink | Hindari osilasi berkepanjangan; motor mati otomatis bila miring berlebihan |
| Robot merayap maju-mundur | Tidak ada encoder, posisi roda tidak diketahui | Penyetelan setpoint dan trim otomatis |
 
**Evaluasi:** pada sudut besar, output PWM sering mencapai batas 255, sehingga kemampuan pemulihan dibatasi oleh motor dan catu daya. Pengembangan berikutnya: motor ber-encoder untuk kontrol posisi dan kecepatan, serta driver motor dengan drop tegangan lebih kecil (MOSFET).
 
## 8. Kesimpulan & Video Demonstrasi
 
- Complementary filter dan PID pada ESP32 (200 Hz) berhasil membuat robot berdiri seimbang.
- Arah motor, setpoint, suku integral, dan kompensasi deadzone adalah faktor yang paling menentukan.
- Tanpa encoder, robot masih dapat bergeser perlahan dan tidak dapat mempertahankan satu titik secara presisi.
- Robot dapat dikendalikan dari ponsel melalui Bluetooth (maju, mundur, belok).
- Performa berjalan maju: [ISI: ringkasan, mis. "menempuh X m dalam Y s (Z m/s) tanpa jatuh pada N dari M percobaan"]
 
**Video demo:** [ISI: tautan YouTube/Drive]
 