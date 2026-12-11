# Self-Balancing Robot

## 1. Judul & Identitas Kelompok

**Proyek:** Self-Balancing Robot — Final Project Praktikum Sistem Tertanam 2026/2027
**Kelompok:** [ISI: nomor kelompok]

| No | Nama Lengkap | NRP |
|---|---|---|
| 1 | Nania Aurelia Dewi Cahyani | 5024241059 |
| 2 | Anisa Hasna Mufida | 5024241071 |
| 3 | Vinsen Dwi Putra | 5024241094 |

## 2. Latar Belakang & Tujuan

Robot dua roda adalah sistem *inverted pendulum*: pusat massanya berada di atas poros roda, sehingga secara alami tidak stabil. Sedikit saja miring, gravitasi memperbesar kemiringan tersebut. Agar tetap berdiri, roda harus bergerak ke arah jatuhnya badan sehingga titik tumpu kembali berada di bawah pusat massa.

**Tujuan:**
1. Robot berdiri seimbang tanpa jatuh.
2. Robot dapat dikendalikan dari ponsel melalui Bluetooth (maju, mundur, belok).
3. Robot berjalan maju tanpa jatuh.

**Capaian jarak dan kecepatan:** [ISI: jarak terjauh (m) dan kecepatan rata-rata (m/s) dari tabel pengujian]

## 3. Spesifikasi Hardware & Bill of Materials

| Komponen | Spesifikasi | Jumlah | Harga satuan (Rp) | Subtotal (Rp) |
|---|---|---|---|---|
| Mikrokontroler | ESP32 NodeMCU (38 pin) + adapter terminal | 1 | [ISI] | [ISI] |
| Sensor IMU | MPU6500 (I2C) | 1 | [ISI] | [ISI] |
| Motor driver | L298N dual H-bridge | 1 | [ISI] | [ISI] |
| Motor DC | TT gearmotor 1:48 | 2 | [ISI] | [ISI] |
| Roda | Diameter 65 mm | 2 | [ISI] | [ISI] |
| Baterai | 18650, disusun 2S (7,4 V) + holder | 2 | [ISI] | [ISI] |
| Regulator | LM2596 step-down, diset 5 V | 1 | [ISI] | [ISI] |
| Kapasitor | 470–1000 µF | 2 | [ISI] | [ISI] |
| Sasis | Rangka 3 tingkat, cetak 3D + bracket motor | 1 set | [ISI] | [ISI] |
| Lain-lain | Kabel, zip tie, baut, spacer | – | [ISI] | [ISI] |
| **Total** | | | | **[ISI]** |

## 4. Arsitektur Sistem & Wiring Diagram

### 4.1 Blok Diagram Sistem

```mermaid
flowchart LR
    HP["Ponsel (Bluetooth Classic)"] -->|perintah gerak| ESP
    IMU["MPU6500"] -->|accel + gyro, I2C| ESP
    subgraph ESP["ESP32, loop 200 Hz"]
        F["Complementary filter"] --> C["PID + trim otomatis"]
    end
    C -->|PWM| D["L298N"]
    D --> M["2 motor TT + roda"]
    M -->|badan robot bergerak| IMU
```

### 4.2 Wiring dan Power Management

```mermaid
flowchart LR
    BAT["Baterai 2S 7,4 V"] -->|daya motor| L298["L298N (VS)"]
    BAT --> BUCK["LM2596, output 5 V"]
    BUCK -->|daya logika| ESP["ESP32 (5V)"]
    BUCK -->|"+5V logika"| L298
    ESP -->|3V3| IMU["MPU6500"]
    ESP -->|"SDA 32, SCL 33"| IMU
    ESP -->|"GPIO 26, 27, 14, 13"| L298
    L298 --> ML["Motor 1"]
    L298 --> MR["Motor 2"]
```

Daya motor diambil langsung dari baterai, sedangkan daya logika (ESP32) melalui regulator LM2596 agar lonjakan arus motor tidak mengganggu mikrokontroler. Seluruh GND disatukan. Jumper ENA dan ENB pada L298N terpasang, sehingga kecepatan diatur dengan PWM pada pin IN.

**Catatan keselamatan:** jangan menghubungkan USB selagi baterai menyuplai pin 5V ESP32.

### 4.3 Tabel Pinout

| Pin ESP32 | Terhubung ke | Fungsi |
|---|---|---|
| GPIO 32 | MPU6500 SDA | Data I2C |
| GPIO 33 | MPU6500 SCL | Clock I2C |
| 3V3 | MPU6500 VCC | Daya sensor |
| GND | MPU6500 AD0 | Alamat I2C 0x68 |
| GPIO 26 | L298N IN1 | Motor 1 |
| GPIO 27 | L298N IN2 | Motor 1 |
| GPIO 14 | L298N IN3 | Motor 2 |
| GPIO 13 | L298N IN4 | Motor 2 |
| 5V / VIN | LM2596 output | Daya ESP32 |
| GND | Common ground | Referensi |

## 5. Implementasi Metode

### 5.1 Akuisisi Data & Filtering

MPU6500 dibaca melalui I2C (400 kHz) setiap 5 ms (200 Hz). Rentang akselerometer ±2 g, gyroscope ±500 °/s, dengan *low-pass filter* internal sekitar 41 Hz. Bias gyro dikalibrasi dari 500 sampel saat robot dinyalakan, sehingga robot harus diam pada saat itu.

- Akselerometer memberi sudut absolut, tetapi sangat terpengaruh getaran motor.
- Gyroscope halus dan cepat, tetapi hasil integrasinya mengalami *drift*.

Keduanya digabung dengan **Complementary Filter**:

```cpp
accAngle = atan2(ay, az) * RAD_TO_DEG;
angle = ALPHA * (angle + gyroRate * DT) + (1.0 - ALPHA) * accAngle;   // ALPHA = 0.995, DT = 0.005
```

Nilai `ALPHA` dinaikkan dari 0,98 menjadi 0,995 agar sudut tidak mudah terganggu getaran motor.

### 5.2 Sistem Kontrol (PID)

```cpp
err      = angle - targetAngle;
integral = constrain(integral + err * DT, -I_LIMIT, I_LIMIT);
output   = Kp * err + Ki * integral + Kd * gyroRate;   // dibatasi -255..255
```

Suku D memakai kecepatan sudut gyro secara langsung agar tidak memperbesar noise.

**Kompensasi deadzone:** motor TT belum berputar pada PWM kecil, sehingga setiap perintah dipetakan ke rentang `MOTOR_DEADZONE`..255.

**Trim otomatis** (mengurangi robot merayap tanpa encoder), aktif saat tidak ada perintah gerak:

```cpp
if (output > 10)       trim -= TRIM_RATE * DT;
else if (output < -10) trim += TRIM_RATE * DT;
trim = constrain(trim, -3.0f, 3.0f);
targetAngle = setpoint + leanCur + trim;
```

**Gerak:** maju/mundur dilakukan dengan memiringkan `targetAngle` secara bertahap, belok dengan selisih PWM kiri dan kanan. Robot berhenti otomatis bila Bluetooth terputus, dan motor mati bila kemiringan melebihi 40°.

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
| Setpoint | -0,1° |
| I_LIMIT | 3 |
| MOTOR_DEADZONE | 65 |
| ALPHA | 0,995 |
| TRIM_RATE | 0,6 |

## 6. Hasil Pengujian & Data Eksperimen

### 6.1 Sudut Raw vs Filtered

[ISI: sisipkan gambar `assets/raw_vs_filtered.png` dari Serial Plotter]

### 6.2 Respon Sudut Saat Menyeimbangkan

![Respon sudut sebelum dan sesudah tuning](assets/respon_sudut.png)

![Sudut dan output motor setelah tuning](assets/sudut_vs_output.png)

| Data log | Durasi | Rentang sudut | RMS sudut |
|---|---|---|---|
| Sebelum (tanpa Ki) | 22 s | -16,7° s.d. 20,2° | 6,0° |
| Sesudah tuning | 29 s | -4,6° s.d. 4,4° | 1,6° |

Grafik dibuat dari log Bluetooth (sekitar 5 sampel per detik), sehingga osilasi yang sangat cepat tidak tergambar utuh.

### 6.3 Uji Performa di Lintasan

| Percobaan | Jarak (m) | Waktu (s) | Kecepatan (m/s) | Status |
|---|---|---|---|---|
| 1 | [ISI] | [ISI] | [ISI] | [ISI: berhasil/jatuh] |
| 2 | [ISI] | [ISI] | [ISI] | [ISI] |
| 3 | [ISI] | [ISI] | [ISI] | [ISI] |
| 4 | [ISI] | [ISI] | [ISI] | [ISI] |
| 5 | [ISI] | [ISI] | [ISI] | [ISI] |

## 7. Analisis Kendala & Evaluasi

| Kendala | Penyebab | Solusi |
|---|---|---|
| Robot berosilasi dan overshoot | Kd = 0, tidak ada peredaman | Menambah suku D dari gyro |
| Robot selalu jatuh walau PID diubah | Arah motor terbalik | Membalik arah motor di kode |
| Roda terlambat bergerak saat miring kecil | Deadzone motor TT | MOTOR_DEADZONE dinaikkan dari 40 ke 65 |
| Roda kalah cepat dengan jatuhnya badan | Koreksi PD saja kurang kuat; motor TT terbatas | Menambah Ki dengan batas integral |
| Posisi IMU di tepi | Diduga memengaruhi pembacaan sudut | IMU dipindah ke tengah |
| Robot merayap maju-mundur | Tidak ada encoder, posisi roda tidak diketahui | Penyetelan setpoint dan trim otomatis |

**Evaluasi:** pada sudut besar, output PWM sering mencapai batas 255, sehingga kemampuan pemulihan dibatasi oleh motor dan catu daya. Pengembangan berikutnya: motor ber-encoder untuk kontrol posisi dan kecepatan.

## 8. Kesimpulan & Video Demonstrasi

- Complementary filter dan PID pada ESP32 (200 Hz) berhasil membuat robot berdiri seimbang.
- Arah motor, setpoint, suku integral, dan kompensasi deadzone adalah faktor yang paling menentukan.
- Tanpa encoder, robot masih dapat bergeser perlahan dan tidak dapat mempertahankan satu titik secara presisi.
- Performa berjalan maju: [ISI: ringkasan hasil uji lintasan]

**Video demo:** [ISI: tautan YouTube/Drive]