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
| Motor driver | L293D dual H-bridge | 1 | [ISI] | [ISI] |
| Motor DC | TT gearmotor 1:48 | 2 | [ISI] | [ISI] |
| Roda | Diameter 65 mm | 2 | [ISI] | [ISI] |
| Baterai | 18650, disusun 2S (7,4 V) + holder | 2 | [ISI] | [ISI] |
| Regulator | LM2596 step-down, diset 5 V | 1 | [ISI] | [ISI] |
| Kapasitor | 1000 µF | 1 | [ISI] | [ISI] |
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
| ESP32 GPIO26 | L293D IN1 | Motor 1 |
| ESP32 GPIO27 | L293D IN2 | Motor 1 |
| ESP32 GPIO14 | L293D IN3 | Motor 2 |
| ESP32 GPIO13 | L293D IN4 | Motor 2 |
| L293D GND | GND bersama | Referensi |
| L293D OUT1, OUT2 | Motor 1 | Output motor |
| L293D OUT3, OUT4 | Motor 2 | Output motor |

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

### 6.3 Uji Keseimbangan Dasar & Uji Coba Mandiri

**Status keseimbangan dasar**

| Kemampuan | Status | Keterangan |
|---|---|---|
| Berdiri tanpa jatuh | Sudah mampu | Setelah menambahkan suku integral (Ki) |
| Diam di satu titik | Belum stabil penuh | Masih bergeser maju-mundur karena tidak ada encoder |
| Bergerak dengan kontrol ponsel | [ISI: sudah/belum] | [ISI: hasil uji maju, mundur, belok] |

**Catatan uji coba mandiri**

| Percobaan | Parameter (Kp / Ki / Kd) | Jarak (m) | Durasi data (s) | Rentang sudut | Status |
|---|---|---|---|---|---|
| 1 | ±30 / 0 / 1,2 | Tidak diukur | 22 | -16,7° s.d. 20,2° | Tidak stabil, osilasi besar |
| 2 | 30 / 0 / 1,2 | Tidak diukur | 17 | -8,8° s.d. 38,6° | Tidak stabil, merayap |
| 3 | 40 / 0 / 1,8 | Tidak diukur | – | – | Jatuh ke sisi negatif |
| 4 | 40 / 0 / 1,2 | Tidak diukur | – | – | Jatuh ke sisi positif |
| 5 | 35 / 120 / 1,2 | Tidak diukur | 29 | -4,6° s.d. 4,4° | Berdiri, masih berpindah-pindah |
| 6 | 35 / 120 / 1,2 + trim otomatis | Tidak diukur | 45 | -4,7° s.d. 6,1° | Berdiri, pergeseran berkurang |

Durasi adalah panjang rekaman log, bukan batas maksimal robot mampu berdiri.

**Kesimpulan sementara:** robot sudah mampu menjaga keseimbangan dasar. Perubahan yang paling berpengaruh adalah membetulkan arah motor dan menambahkan Ki. Robot belum mampu diam presisi di satu titik.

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
