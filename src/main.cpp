/*
 * SELF BALANCING ROBOT + KONTROL WIFI WEB GAMEPAD & AUTO-TUNING (BBT8 — H1 HYBRID)
 * ESP32 NodeMCU-32S + MPU6500 (I2C) + L293D Dual H-Bridge
 *
 * Wiring terverifikasi di robot nyata:
 *   MPU6500 : SDA=32, SCL=33, VCC=3.3V, GND, AD0=GND
 *   L293D   : IN1=26, IN2=27 (Motor 1 / Kiri), IN3=14, IN4=13 (Motor 2 / Kanan)
 *             PWM 1 kHz langsung di pin IN, jumper EN1 & EN2 terpasang.
 *
 * Arsitektur anti-stall:
 *   - controlTask 200 Hz di Core 1 (priority 5, single owner I2C & PWM).
 *   - WiFi AP + HTTP WebServer + USB Serial di loop() (Core 1 priority 1 / WiFi Core 0).
 *   - Bluetooth Classic DIMATIKAN total (1 radio saja agar ESP32 adem & bebas jitter).
 *
 * WIFI AP & WEB GAMEPAD:
 *   SSID     : BalanceBot
 *   Password : balance123
 *   URL      : http://192.168.4.1
 *   API      : GET /status (JSON), GET /tel (CSV 50 Hz / 5 detik), POST /command
 *
 * PERINTAH TEKS (USB Serial Monitor 115200 atau POST /command):
 *   p 56    -> Kp              i 20    -> Ki              d 1.00  -> Kd
 *   n 15    -> Kv cepat (vhat) nd 26   -> kvDrive (jalan) j -0.15 -> kt (trim)
 *   k 0     -> kSpeed          g 0     -> kTrim           b 1.0   -> iLimit
 *   s -0.60 -> setpoint (°)    h       -> set zero        y -0.40 -> yawKp (-5..+5)
 *   a 1.40  -> maxLean (°)     t 75    -> maxTurn (PWM)
 *   z 110   -> dzL=dzR=110     zl 110  -> dz kiri         zr 110  -> dz kanan
 *   e       -> motor ON/OFF    o       -> kalibrasi gyro ulang (robot harus diam!)
 *   m       -> tes kedua motor ml 125  -> tes motor kiri  mr 125  -> tes motor kanan
 *   l       -> log CSV ON/OFF  r       -> raw IMU ON/OFF
 *   c       -> tampilkan config  f     -> simpan ke NVS   f 0     -> pulihkan default ke RAM
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <stdarg.h>
#include <math.h>
#include "web_ui.h"

WebServer server(80);
Preferences prefs;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

const char *AP_SSID = "BalanceBot";
const char *AP_PASS = "balance123";

// ================== PIN (TERVERIFIKASI DI ROBOT NYATA) ==================
constexpr int PIN_SDA = 32;
constexpr int PIN_SCL = 33;

constexpr int IN1 = 26;    // motor 1 / kiri (terminal MOTOR 1)
constexpr int IN2 = 27;
constexpr int IN3 = 14;    // motor 2 / kanan (terminal MOTOR 2)
constexpr int IN4 = 13;

// ================== ORIENTASI & ARAH (TERVERIFIKASI DI ROBOT NYATA) ==================
constexpr bool  USE_AXIS_X  = true;   // true = sumbu X sensor (atan2(ay, az), gx)
constexpr float ANGLE_SIGN  = 1.0f;   // +1 jika condong ke depan bernilai positif
constexpr int   MOTOR_L_DIR = -1;     // arah motor kiri (+1 atau -1)
constexpr int   MOTOR_R_DIR = -1;     // arah motor kanan (+1 atau -1)
constexpr int   TURN_SIGN   = 1;      // arah belok (+1 atau -1)

// ================== KONSTANTA PWM & MPU6500 ==================
constexpr int      PWM_FREQ     = 1000;   // <=5 kHz aman & dingin untuk L293D Darlington
constexpr int      PWM_RES      = 8;      // 0..255
constexpr int      PWM_MAX      = 255;
constexpr int      CH_IN1 = 0, CH_IN2 = 1, CH_IN3 = 2, CH_IN4 = 3;

constexpr float    ACCEL_SCALE  = 16384.0f; // +-2g
constexpr float    GYRO_SCALE   = 65.5f;    // +-500 dps
constexpr float    ALPHA        = 0.995f;   // complementary filter @ 200 Hz (tau ~ 1.0 s)
constexpr uint32_t CTRL_MS      = 5;        // 200 Hz

// ================== MODEL MOTOR CAD v8 + L293D (untuk estimator vhat) ==================
constexpr float MOTOR_K1   = 0.013083f;  // N.m / V per motor
constexpr float MOTOR_K2   = 0.003738f;  // N.m / (rad/s) per motor
constexpr float MOTOR_TC   = 0.01413f;   // gesekan Coulomb gearbox per motor
constexpr float INERTIA_A  = 0.0013156f; // inersia efektif sisi roda (CAD v8 + L293D)
constexpr float V_NET_NOM  = 4.8f;       // 7.4V - 2.6V drop L293D
constexpr float VHAT_MAX   = 15.0f;      // rad/s

// ================== PENGAMAN & GERAK ==================
constexpr float    FALL_ANGLE       = 40.0f;  // > 40 deg -> motor mati (sama dgn kode lama)
constexpr float    RESTART_ANGLE    = 5.0f;   // aktif langsung saat ditegakkan dalam +-5 deg
constexpr float    LEAN_START_SLEW  = 4.5f;   // deg/s saat mulai jalan (lembut agar tidak terjungkal)
constexpr float    LEAN_STOP_SLEW   = 12.0f;  // deg/s saat berhenti / kendurkan lean (sigap)
constexpr float    TURN_SLEW        = 350.0f; // PWM/s ramping belok halus untuk lintasan sinusoidal
constexpr float    TRIM_MAX         = 1.0f;   // batas auto-trim (+-1.0 deg, dibekukan saat |vhat| tinggi/tabrakan)
constexpr float    VTERM_MAX        = 225.0f; // batas suku vTerm (cepat + lambat)
constexpr float    KV_BRAKE_MAX     = 52.0f;  // total Kv darurat (via vhatLpf) saat berhenti/pasca-tabrakan
constexpr float    BRAKE_MAX        = 6.0f;   // batas sudut rem speedEst (+-6 deg)
constexpr float    DZ_SOFT_ZONE     = 10.0f;  // ramp halus 0..10 PWM (minimalkan celah asimetri 120..135 & tebing G/I)
constexpr float    TURN_FWD_SCALE   = 0.60f;  // skala belok saat jalan maju/mundur agar roda dalam melambat mulus

// ================== PARAMETER TUNABLE (HASIL TUNING NYATA + DIGITAL TWIN 3-DOF) ==================
constexpr uint32_t PARAMS_MAGIC = 0x42425438; // 'BBT8'

struct Params {
  uint32_t magic    = PARAMS_MAGIC;
  float Kp          = 56.0f;    // proporsional sudut (hasil auto-tuning 50 Hz iterasi #2)
  float Ki          = 20.0f;    // integral sudut
  float Kd          = 1.00f;    // derivatif gyro (redam getaran 10 Hz tanpa swaying)
  float iLimit      = 1.0f;     // batas integral (deg.s)
  float Kv          = 15.0f;    // peredam cepat pada vhat (di bawah ambang osilasi 3-5 Hz)
  float kvDrive     = 26.0f;    // total peredam saat JALAN (tambahan kvDrive-Kv bekerja pada vhatLpf!)
  float kt          = -0.15f;   // auto-trim halus dari vhat
  float kSpeed      = 0.0f;     // dimatikan (memicu positive feedback saat dz tinggi)
  float kTrim       = 0.0f;     // dimatikan
  float setpoint    = -0.60f;   // titik seimbang nyata (tengah kemiringan keramik -0.38..-0.77)
  float maxLean     = 1.40f;    // sudut condong pada speed 100%
  float maxTurn     = 75.0f;    // tambahan PWM belok pada speed 100%
  int   dzL         = 110;      // deadzone motor kiri (breakaway nyata 120/135)
  int   dzR         = 110;      // deadzone motor kanan (breakaway nyata 125/130)
  float yawKp       = -0.40f;   // penahan arah+putaran gyro-Z (-5..+5; cegah muter 1 roda, 'y 0' untuk matikan)
};

Params P;

// ================== STATUS ANTAR-TASK ==================
volatile int      driveFwd      = 0;     // -1 mundur, 0 diam, 1 maju
volatile int      driveTurn     = 0;     // -1 kiri, 0 lurus, 1 kanan
volatile int      speedPct      = 80;    // 30..100%
volatile uint32_t driveLeaseMs  = 0;     // 600 ms dead-man's switch untuk WiFi (0 = tanpa batas utk USB Serial)
volatile bool     motorsEnabled = true;

volatile bool  reqResetInt   = false;
volatile bool  reqResetTrim  = false;
volatile bool  reqZero       = false;
volatile bool  reqCalib      = false;
volatile bool  reqMotorTest  = false;
volatile bool  reqSingleTest = false;
volatile uint8_t singleMask  = 0;     // bit0=L, bit1=R
volatile int   singlePwm     = 0;
volatile bool  biasDirty     = false;

volatile float gyroOffset    = 0.0f;
volatile float gzOffset      = 0.0f;

// Snapshot telemetri dari controlTask -> loop()
struct TelSnap {
  uint32_t ms;
  float ang, tgt, rate, yawRate, out;
  float pTerm, iTerm, dTerm, vTerm;
  float vhat, vhatLpf, spdEst, trim, lean;
  int   pwmL, pwmR;
  uint32_t dtMaxUs;
  int8_t st; // 1=AKTIF, 0=JATUH/TUNGGU, -1=OFF
  float rawAx, rawAy, rawAz, rawGx, rawGy, rawGz, accAng;
};

// Ring buffer 50 Hz (250 sampel = 5.0 detik penuh untuk auto-tuning lewat GET /tel)
struct TelSample {
  uint32_t ms;
  int16_t ang100, tgt100, rate10, yaw10, out10;
  int16_t p10, i10, d10, v10, vhat100, vLpf100, spd10, trim100;
  int16_t pwmL, pwmR;
  uint16_t dtMax;
  int8_t st;
};

constexpr int TEL_CAP = 250;
TelSample telRing[TEL_CAP];
volatile int telHead = 0, telCount = 0;

inline int16_t clampI16(float v) {
  if (v > 32000.0f) return 32000;
  if (v < -32000.0f) return -32000;
  return (int16_t)lroundf(v);
}

TelSnap gTel = {};
volatile uint32_t gDtMaxUs = 0;

// Variabel hanya dipakai di loop()
bool logEnabled     = true;
bool rawLog         = false;
uint32_t lastPrint  = 0;
String serialBuf    = "";
String *httpReplyCap = nullptr;
uint8_t mpuAddr     = 0x68;
uint8_t gWhoAmI     = 0x00;

// ---------- Balasan ke USB Serial (+ tangkap ke HTTP response jika dipanggil via /command) ----------
void reply(const char *fmt, ...) {
  char buf[240];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.print(buf);
  if (httpReplyCap) (*httpReplyCap) += buf;
}

// ---------- I2C MPU6500 (dipanggil dari setup sebelum task, lalu HANYA dari controlTask) ----------
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom(mpuAddr, (uint8_t)1) != 1) return 0xFF;
  return Wire.available() ? Wire.read() : 0xFF;
}

bool readMPU(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, (uint8_t)14) != 14) return false;
  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read(); // suhu
  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  gy = (int16_t)((Wire.read() << 8) | Wire.read());
  gz = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

bool setupMPU() {
  // Urutan identik dengan kode lama yang terbukti jalan: bangun/reset dulu baru baca WHO_AM_I
  mpuAddr = 0x68;
  writeReg(0x6B, 0x80); // reset
  delay(100);
  writeReg(0x6B, 0x01); // bangunkan, clock dari gyro X
  delay(50);
  writeReg(0x19, 0x00); // SMPLRT_DIV = 0
  writeReg(0x1A, 0x03); // gyro DLPF ~41 Hz
  writeReg(0x1B, 0x08); // gyro +-500 dps
  writeReg(0x1C, 0x00); // accel +-2g
  writeReg(0x1D, 0x03); // accel DLPF ~41 Hz (MPU6500)
  delay(50);

  uint8_t who = readReg(0x75);
  if (who == 0x00 || who == 0xFF) {
    // Coba fallback 0x69 sekali jika AD0 ditarik HIGH
    mpuAddr = 0x69;
    writeReg(0x6B, 0x80); delay(100);
    writeReg(0x6B, 0x01); delay(50);
    writeReg(0x19, 0x00); writeReg(0x1A, 0x03);
    writeReg(0x1B, 0x08); writeReg(0x1C, 0x00); writeReg(0x1D, 0x03);
    delay(50);
    who = readReg(0x75);
    if (who == 0x00 || who == 0xFF) mpuAddr = 0x68;
  }
  gWhoAmI = who;

  Serial.printf("MPU addr=0x%02X WHO_AM_I=0x%02X ", mpuAddr, who);
  if (who == 0x70) Serial.println("(MPU6500, OK)");
  else if (who == 0x68) Serial.println("(MPU6050, OK)");
  else if (who == 0x00 || who == 0xFF) Serial.println("(TIDAK TERDETEKSI! cek SDA=32, SCL=33, 3.3V, GND)");
  else Serial.println("(chip lain, tetap dicoba)");
  return (who != 0x00 && who != 0xFF);
}

bool readScaledIMU(float &ax, float &ay, float &az,
                   float &gx, float &gy, float &gz,
                   float &accAngle, float &pitchRate) {
  int16_t rax, ray, raz, rgx, rgy, rgz;
  if (!readMPU(rax, ray, raz, rgx, rgy, rgz)) return false;

  ax = rax / ACCEL_SCALE; ay = ray / ACCEL_SCALE; az = raz / ACCEL_SCALE;
  gx = rgx / GYRO_SCALE;  gy = rgy / GYRO_SCALE;  gz = rgz / GYRO_SCALE;

  if (USE_AXIS_X) {
    accAngle  = atan2f(ay, az) * RAD_TO_DEG;
    pitchRate = gx;
  } else {
    accAngle  = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    pitchRate = gy;
  }
  accAngle  *= ANGLE_SIGN;
  pitchRate *= ANGLE_SIGN;
  return true;
}

bool calibrateGyro() {
  Serial.println("Kalibrasi gyro... JANGAN GERAKKAN ROBOT");
  const int N = 400;
  float sumP = 0.0f, sumZ = 0.0f;
  float mn = 1000.0f, mx = -1000.0f;
  int ok = 0;
  float ax, ay, az, gx, gy, gz, accA, rate;
  for (int i = 0; i < N; i++) {
    if (readScaledIMU(ax, ay, az, gx, gy, gz, accA, rate)) {
      sumP += rate;
      sumZ += gz;
      if (rate < mn) mn = rate;
      if (rate > mx) mx = rate;
      ok++;
    }
    delay(2);
  }
  if (ok == 0) {
    Serial.println("Kalibrasi gagal: IMU tidak merespons!");
    return false;
  }
  gyroOffset = sumP / ok;
  gzOffset   = sumZ / ok;
  biasDirty  = true;
  if ((mx - mn) > 15.0f) {
    Serial.printf("PERINGATAN: robot bergerak saat kalibrasi (span=%.1f dps); offset=%.3f\n",
                  mx - mn, gyroOffset);
  } else {
    Serial.printf("Offset gyro pitch=%.3f dps, yaw=%.3f dps (%d sampel)\n",
                  gyroOffset, gzOffset, ok);
  }
  return true;
}

// ---------- Motor PWM (core 2.x & 3.x) ----------
inline void pwmOut(int pin, int ch, int val) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcWrite(pin, val);
#else
  (void)pin;
  ledcWrite(ch, val);
#endif
}

inline void attachPwm(int pin, int ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcAttach(pin, PWM_FREQ, PWM_RES);
#else
  ledcSetup(ch, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, ch);
#endif
  pwmOut(pin, ch, 0);
}

void setupMotors() {
  attachPwm(IN1, CH_IN1);
  attachPwm(IN2, CH_IN2);
  attachPwm(IN3, CH_IN3);
  attachPwm(IN4, CH_IN4);
}

// Mengembalikan signed PWM aktual (-255..+255 dalam arah robot)
int driveMotorDz(float cmd, int dz, int dir, int pinA, int pinB, int chA, int chB) {
  if (fabsf(cmd) < 2.0f) {
    pwmOut(pinA, chA, 0);
    pwmOut(pinB, chB, 0);
    return 0;
  }
  float a = constrain(fabsf(cmd), 0.0f, (float)PWM_MAX);
  int dzClamped = constrain(dz, 0, 200);
  float magF;
  if (DZ_SOFT_ZONE > 0.0f && a < DZ_SOFT_ZONE) {
    float edge = (float)dzClamped + DZ_SOFT_ZONE * (float)(PWM_MAX - dzClamped) / (float)PWM_MAX;
    magF = (a / DZ_SOFT_ZONE) * edge;
  } else {
    magF = (float)dzClamped + a * (float)(PWM_MAX - dzClamped) / (float)PWM_MAX;
  }
  int mag = constrain((int)(magF + 0.5f), 0, PWM_MAX);

  int signedRobot = (cmd > 0.0f) ? mag : -mag;
  int hwVal = signedRobot * dir;
  if (hwVal > 0)      { pwmOut(pinA, chA, mag); pwmOut(pinB, chB, 0); }
  else if (hwVal < 0) { pwmOut(pinA, chA, 0);   pwmOut(pinB, chB, mag); }
  else                { pwmOut(pinA, chA, 0);   pwmOut(pinB, chB, 0); }
  return signedRobot;
}

// Raw PWM tanpa deadzone untuk mencari dzL / dzR
void driveMotorRaw(int rawPwm, int dir, int pinA, int pinB, int chA, int chB) {
  int mag = constrain(abs(rawPwm), 0, PWM_MAX);
  int hwVal = rawPwm * dir;
  if (hwVal > 0 && mag > 0)      { pwmOut(pinA, chA, mag); pwmOut(pinB, chB, 0); }
  else if (hwVal < 0 && mag > 0) { pwmOut(pinA, chA, 0);   pwmOut(pinB, chB, mag); }
  else                           { pwmOut(pinA, chA, 0);   pwmOut(pinB, chB, 0); }
}

void motorsOff() {
  pwmOut(IN1, CH_IN1, 0); pwmOut(IN2, CH_IN2, 0);
  pwmOut(IN3, CH_IN3, 0); pwmOut(IN4, CH_IN4, 0);
}

void runBothMotorTest(int dzL, int dzR) {
  motorsOff();
  Serial.println("TES MOTOR: kiri maju 1.2s...");
  driveMotorDz(130, dzL, MOTOR_L_DIR, IN1, IN2, CH_IN1, CH_IN2);
  delay(1200); motorsOff(); delay(250);
  Serial.println("TES MOTOR: kanan maju 1.2s...");
  driveMotorDz(130, dzR, MOTOR_R_DIR, IN3, IN4, CH_IN3, CH_IN4);
  delay(1200); motorsOff(); delay(250);
  Serial.println("TES MOTOR: keduanya mundur 1.2s...");
  driveMotorDz(-130, dzL, MOTOR_L_DIR, IN1, IN2, CH_IN1, CH_IN2);
  driveMotorDz(-130, dzR, MOTOR_R_DIR, IN3, IN4, CH_IN3, CH_IN4);
  delay(1200); motorsOff();
  Serial.println("TES MOTOR selesai.");
}

void runSingleRawTest(uint8_t mask, int pwm) {
  motorsOff();
  pwm = constrain(pwm, -255, 255);
  Serial.printf("TES RAW PWM=%d (mask=%u): 1.2s maju lalu 1.2s mundur\n", pwm, mask);
  if (mask & 1) driveMotorRaw(pwm, MOTOR_L_DIR, IN1, IN2, CH_IN1, CH_IN2);
  if (mask & 2) driveMotorRaw(pwm, MOTOR_R_DIR, IN3, IN4, CH_IN3, CH_IN4);
  delay(1200); motorsOff(); delay(250);
  if (mask & 1) driveMotorRaw(-pwm, MOTOR_L_DIR, IN1, IN2, CH_IN1, CH_IN2);
  if (mask & 2) driveMotorRaw(-pwm, MOTOR_R_DIR, IN3, IN4, CH_IN3, CH_IN4);
  delay(1200); motorsOff();
}

// ================== CONTROL TASK 200 Hz (Core 1, Priority 5) ==================
void controlTask(void *) {
  float angle = 0.0f, integral = 0.0f, output = 0.0f;
  float vhat = 0.0f, vhatLpf = 0.0f, speedEst = 0.0f, trim = 0.0f, leanCur = 0.0f, turnCur = 0.0f, lastDuty = 0.0f;
  float kvSlowCur = 0.0f, yawErr = 0.0f;
  bool first = true;
  bool fallen = true;
  uint8_t i2cFail = 0;
  uint8_t telDiv = 0;

  const TickType_t period = (pdMS_TO_TICKS(CTRL_MS) > 0) ? pdMS_TO_TICKS(CTRL_MS) : 1;
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros();

  for (;;) {
    vTaskDelayUntil(&wake, period);

    // Ambil snapshot parameter & remote secara atomik
    Params c;
    int fwd, trn, spd;
    uint32_t lease;
    bool motEn;
    portENTER_CRITICAL(&mux);
    c     = P;
    fwd   = driveFwd;
    trn   = driveTurn;
    spd   = speedPct;
    lease = driveLeaseMs;
    motEn = motorsEnabled;
    portEXIT_CRITICAL(&mux);

    // Dead-man's switch WiFi: jika paket move terhenti >600 ms, berhenti jalan (tetap balance!)
    if ((fwd != 0 || trn != 0) && lease != 0 && (int32_t)(millis() - lease) > 0) {
      portENTER_CRITICAL(&mux);
      driveFwd = 0; driveTurn = 0; driveLeaseMs = 0;
      portEXIT_CRITICAL(&mux);
      fwd = 0; trn = 0;
    }

    if (reqResetInt) {
      reqResetInt = false;
      integral = 0.0f;
    }
    if (reqResetTrim) {
      reqResetTrim = false;
      trim = 0.0f;
    }

    // Permintaan blocking (kalibrasi / tes motor): hanya jalan saat task memegang hardware
    if (reqCalib || reqMotorTest || reqSingleTest) {
      motorsOff();
      fallen = true;
      integral = 0.0f; vhat = 0.0f; vhatLpf = 0.0f; speedEst = 0.0f; trim = 0.0f; leanCur = 0.0f; turnCur = 0.0f; kvSlowCur = 0.0f; yawErr = 0.0f; lastDuty = 0.0f; output = 0.0f;

      if (reqCalib) {
        reqCalib = false;
        calibrateGyro();
        first = true;
      }
      if (reqMotorTest) {
        reqMotorTest = false;
        runBothMotorTest(c.dzL, c.dzR);
      }
      if (reqSingleTest) {
        uint8_t m = singleMask;
        int pw = singlePwm;
        reqSingleTest = false;
        runSingleRawTest(m, pw);
      }

      wake = xTaskGetTickCount();
      lastUs = micros();
      continue;
    }

    // Hitung dt nyata (ANTI-BURST, tidak pernah pakai lastLoop += LOOP_US!)
    uint32_t nowUs = micros();
    uint32_t elapsedUs = nowUs - lastUs;
    lastUs = nowUs;
    if (elapsedUs > gDtMaxUs) gDtMaxUs = elapsedUs;
    float dt = constrain(elapsedUs * 1e-6f, 0.001f, 0.02f);

    // 1. Baca IMU MPU6500
    float ax, ay, az, gx, gy, gz, accAngle, rawPitchRate;
    if (!readScaledIMU(ax, ay, az, gx, gy, gz, accAngle, rawPitchRate)) {
      if (++i2cFail > 5) {
        motorsOff();
        fallen = true;
        integral = 0.0f; vhat = 0.0f; vhatLpf = 0.0f; speedEst = 0.0f; kvSlowCur = 0.0f; yawErr = 0.0f; lastDuty = 0.0f; output = 0.0f;
      }
      continue;
    }
    i2cFail = 0;

    float gyroRate = rawPitchRate - gyroOffset;
    float yawRate  = gz - gzOffset;
    if (first) {
      angle = accAngle;
      first = false;
    } else {
      // Accel-gated complementary filter: tolak lonjakan sudut palsu atan2 saat tabrakan / rem mendadak
      float aMag = sqrtf(ax * ax + ay * ay + az * az);
      float alphaEff = (fabsf(aMag - 1.0f) > 0.12f) ? 0.9995f : ALPHA;
      angle = alphaEff * (angle + gyroRate * dt) + (1.0f - alphaEff) * accAngle;
    }

    // Set zero cepat (perintah 'h')
    if (reqZero) {
      reqZero = false;
      portENTER_CRITICAL(&mux);
      P.setpoint = constrain(angle, -15.0f, 15.0f);
      c.setpoint = P.setpoint;
      portEXIT_CRITICAL(&mux);
      trim = 0.0f;
      integral = 0.0f;
    }

    // 2. Cek jatuh / berdiri kembali (langsung aktif saat ditegakkan dalam +-5 deg, sama dgn kode lama)
    float balErr = angle - c.setpoint;
    if (!motEn) {
      fallen = true;
    } else if (fabsf(balErr) > FALL_ANGLE) {
      fallen = true;
      portENTER_CRITICAL(&mux);
      driveFwd = 0; driveTurn = 0; driveLeaseMs = 0;
      portEXIT_CRITICAL(&mux);
      fwd = 0; trn = 0;
    } else if (fallen && fabsf(balErr) < RESTART_ANGLE) {
      fallen = false;
      integral = 0.0f; vhat = 0.0f; vhatLpf = 0.0f; speedEst = 0.0f; trim = 0.0f; leanCur = 0.0f; turnCur = 0.0f; kvSlowCur = 0.0f; yawErr = 0.0f; lastDuty = 0.0f; output = 0.0f;
    }

    // 3. Hitung kontrol H1 Hybrid
    float pTerm = 0.0f, iTerm = 0.0f, dTerm = 0.0f, vTerm = 0.0f;
    float targetAngle = c.setpoint;
    int pwmL = 0, pwmR = 0;

    if (!fallen && motEn) {
      // 3a. Penaksir kecepatan roda berbasis model motor (L293D)
      float Vh = (lastDuty != 0.0f) ? (lastDuty * V_NET_NOM) : 0.0f;
      float wr = vhat - gyroRate * 0.0174533f;
      float Th = 2.0f * (MOTOR_K1 * Vh - MOTOR_K2 * wr) - 2.0f * MOTOR_TC * tanhf(wr / 0.3f);
      vhat = constrain(vhat + (Th / INERTIA_A) * dt, -VHAT_MAX, VHAT_MAX);
      vhatLpf += (vhat - vhatLpf) * 0.035f;

      // 3b. Proxy kecepatan model-free (LPF dari output)
      speedEst += (output - speedEst) * 0.025f;

      // 3c. Target condong maju/mundur + Electronic Speed Governor:
      //     pakai vhatLpf agar riak osilasi tidak mencekik lean, mulai redam di kecepatan jelajah
      float sameV = (float)fwd * vhatLpf;
      float sameS = (float)fwd * speedEst;
      float govV  = constrain(1.0f - (sameV - 2.5f) / 2.2f, 0.0f, 1.0f);
      float govS  = constrain(1.0f - (sameS - 58.0f) / 50.0f, 0.0f, 1.0f);
      float gov   = (fwd != 0) ? fminf(govV, govS) : 1.0f;

      float leanTarget = (float)fwd * c.maxLean * ((float)spd / 100.0f) * gov;
      float leanSlew   = (fwd != 0 && fabsf(leanTarget) > fabsf(leanCur)) ? LEAN_START_SLEW : LEAN_STOP_SLEW;
      float step = leanSlew * dt;
      leanCur += constrain(leanTarget - leanCur, -step, step);

      // 3d. Frequency-Split Kv + Anti-Runaway Braking & auto-trim:
      //     Kv cepat tetap di c.Kv (13) agar riak 3-5 Hz tidak memompa swaying;
      //     tambahan kvDrive & rem pasca-tabrakan (kvSlowCur) bekerja pada vhatLpf.
      bool drivingFwd = (fwd != 0 || fabsf(leanCur) > 0.05f);
      float kvExtraTgt = drivingFwd ? fmaxf(0.0f, c.kvDrive - c.Kv) : 0.0f;
      if (fwd == 0 || ((float)fwd * vhatLpf < -1.0f)) {
        float vBoost = constrain((fabsf(vhat) - 1.6f) / 1.8f, 0.0f, 1.0f);
        kvExtraTgt = fmaxf(kvExtraTgt, vBoost * fmaxf(0.0f, KV_BRAKE_MAX - c.Kv));
      }
      float kvAlpha = (kvExtraTgt > kvSlowCur) ? 0.30f : 0.05f;
      kvSlowCur += (kvExtraTgt - kvSlowCur) * kvAlpha;

      bool standing = (!drivingFwd && trn == 0 && fabsf(vhat) < 2.5f);
      if (standing) {
        trim += (c.kt * vhat - c.kTrim * speedEst) * dt;
        trim = constrain(trim, -TRIM_MAX, TRIM_MAX);
      }

      // 3e. Rem proporsional halus dari speedEst + setpoint akhir
      float brake = constrain(-c.kSpeed * speedEst, -BRAKE_MAX, BRAKE_MAX);
      targetAngle = c.setpoint + trim + leanCur + brake;

      // 3f. Hukum kontrol utama (integral dikempiskan saat jalan / kecepatan tinggi agar berhenti sigap)
      float err = angle - targetAngle;
      if (drivingFwd || fabsf(vhat) > 2.5f) integral *= 0.95f;
      else                                  integral = constrain(integral + err * dt, -c.iLimit, c.iLimit);

      pTerm = c.Kp * err;
      iTerm = c.Ki * integral;
      dTerm = c.Kd * gyroRate;
      vTerm = constrain(c.Kv * vhat + kvSlowCur * vhatLpf, -VTERM_MAX, VTERM_MAX);
      output = constrain(pTerm + iTerm + dTerm + vTerm, -(float)PWM_MAX, (float)PWM_MAX);

      // 3g. Belok diferensial halus + pengunci arah hadap gyro-Z (cegah muter 1 roda saat trn==0)
      float turnScale = (fwd != 0) ? TURN_FWD_SCALE : 1.0f;
      float turnWant = 0.0f;
      if (trn != 0) {
        yawErr = 0.0f;
        turnWant = (float)trn * (float)TURN_SIGN * c.maxTurn * turnScale * (float)spd / 100.0f;
      } else if (fabsf(c.yawKp) > 0.001f) {
        yawErr = constrain(yawErr + yawRate * dt, -20.0f, 20.0f);
        turnWant = constrain(-c.yawKp * (yawRate + 3.5f * yawErr), -55.0f, 55.0f);
      } else {
        yawErr = 0.0f;
      }
      float tStep = TURN_SLEW * dt;
      turnCur += constrain(turnWant - turnCur, -tStep, tStep);
      float headroom = fmaxf(0.0f, (float)PWM_MAX - fabsf(output));
      float turnEff  = constrain(turnCur, -headroom, headroom);

      pwmL = driveMotorDz(output + turnEff, c.dzL, MOTOR_L_DIR, IN1, IN2, CH_IN1, CH_IN2);
      pwmR = driveMotorDz(output - turnEff, c.dzR, MOTOR_R_DIR, IN3, IN4, CH_IN3, CH_IN4);
      lastDuty = 0.5f * (float)(pwmL + pwmR) / (float)PWM_MAX;
    } else {
      motorsOff();
      if (fwd != 0 || trn != 0) {
        portENTER_CRITICAL(&mux);
        driveFwd = 0; driveTurn = 0; driveLeaseMs = 0;
        portEXIT_CRITICAL(&mux);
      }
      output = 0.0f; integral = 0.0f; vhat = 0.0f; vhatLpf = 0.0f; speedEst = 0.0f;
      leanCur = 0.0f; turnCur = 0.0f; kvSlowCur = 0.0f; yawErr = 0.0f; lastDuty = 0.0f;
    }

    // 4. Publikasikan snapshot telemetri (+ simpan 50 Hz ke ring buffer untuk GET /tel)
    TelSnap snap;
    snap.ms      = millis();
    snap.ang     = angle;
    snap.tgt     = targetAngle;
    snap.rate    = gyroRate;
    snap.yawRate = yawRate;
    snap.out     = output;
    snap.pTerm   = pTerm;
    snap.iTerm   = iTerm;
    snap.dTerm   = dTerm;
    snap.vTerm   = vTerm;
    snap.vhat    = vhat;
    snap.vhatLpf = vhatLpf;
    snap.spdEst  = speedEst;
    snap.trim    = trim;
    snap.lean    = leanCur;
    snap.pwmL    = pwmL;
    snap.pwmR    = pwmR;
    snap.dtMaxUs = gDtMaxUs;
    snap.st      = !motEn ? -1 : (fallen ? 0 : 1);
    snap.rawAx   = ax; snap.rawAy = ay; snap.rawAz = az;
    snap.rawGx   = gx; snap.rawGy = gy; snap.rawGz = gz;
    snap.accAng  = accAngle;

    bool pushRing = (++telDiv >= 4);
    TelSample smp;
    if (pushRing) {
      telDiv = 0;
      smp.ms      = snap.ms;
      smp.ang100  = clampI16(angle * 100.0f);
      smp.tgt100  = clampI16(targetAngle * 100.0f);
      smp.rate10  = clampI16(gyroRate * 10.0f);
      smp.yaw10   = clampI16(yawRate * 10.0f);
      smp.out10   = clampI16(output * 10.0f);
      smp.p10     = clampI16(pTerm * 10.0f);
      smp.i10     = clampI16(iTerm * 10.0f);
      smp.d10     = clampI16(dTerm * 10.0f);
      smp.v10     = clampI16(vTerm * 10.0f);
      smp.vhat100 = clampI16(vhat * 100.0f);
      smp.vLpf100 = clampI16(vhatLpf * 100.0f);
      smp.spd10   = clampI16(speedEst * 10.0f);
      smp.trim100 = clampI16(trim * 100.0f);
      smp.pwmL    = (int16_t)pwmL;
      smp.pwmR    = (int16_t)pwmR;
      smp.dtMax   = (uint16_t)((snap.dtMaxUs > 65535UL) ? 65535UL : snap.dtMaxUs);
      smp.st      = snap.st;
    }

    portENTER_CRITICAL(&mux);
    gTel = snap;
    if (pushRing) {
      telRing[telHead] = smp;
      telHead = (telHead + 1) % TEL_CAP;
      if (telCount < TEL_CAP) telCount++;
    }
    portEXIT_CRITICAL(&mux);
  }
}

// ================== PENYIMPANAN NVS (hanya dari setup / loop) ==================
void loadParams() {
  Params tmp;
  if (prefs.getBytesLength("cfg") == sizeof(Params)) {
    prefs.getBytes("cfg", &tmp, sizeof(Params));
    if (tmp.magic == PARAMS_MAGIC) {
      portENTER_CRITICAL(&mux);
      P = tmp;
      portEXIT_CRITICAL(&mux);
      Serial.println("Parameter dimuat dari NVS.");
    }
  }
  gyroOffset = prefs.getFloat("gbias", 0.0f);
  gzOffset   = prefs.getFloat("zbias", 0.0f);
}

void saveParams() {
  Params snap;
  portENTER_CRITICAL(&mux);
  snap = P;
  portEXIT_CRITICAL(&mux);
  snap.magic = PARAMS_MAGIC;
  prefs.putBytes("cfg", &snap, sizeof(Params));
  reply("Parameter tersimpan ke NVS.\n");
}

// ================== PERINTAH SERIAL & BLUETOOTH ==================
void printConfig() {
  Params c;
  portENTER_CRITICAL(&mux);
  c = P;
  portEXIT_CRITICAL(&mux);
  reply("CFG: Kp=%.1f Ki=%.1f Kd=%.2f iLim=%.2f | Kv=%.1f kvDrv=%.1f kt=%.2f | kSpd=%.4f\n",
        c.Kp, c.Ki, c.Kd, c.iLimit, c.Kv, c.kvDrive, c.kt, c.kSpeed);
  reply("     set=%.2f lean=%.2f turn=%.0f dzL=%d dzR=%d yawKp=%.2f spd=%d%% gBias=%.3f WHO=0x%02X\n",
        c.setpoint, c.maxLean, c.maxTurn, c.dzL, c.dzR, c.yawKp, speedPct, gyroOffset, gWhoAmI);
}

void printCsvHeader() {
  reply("CSV:ms,ang,tgt,rate,out,P,I,D,V,vhat,spd,trim,pwmL,pwmR,dtMax,st\n");
}

// Karakter kontrol gerak 1-huruf (Arduino Bluetooth RC Car).
// TIDAK berbenturan dengan huruf perintah teks di handleCommand().
bool handleDriveChar(char c) {
  int fwd = driveFwd, trn = driveTurn, spd = speedPct;
  bool matched = true;
  switch (c) {
    case 'F': fwd =  1; trn =  0; break;
    case 'B': fwd = -1; trn =  0; break;
    case 'L': fwd =  0; trn = -1; break;
    case 'R': fwd =  0; trn =  1; break;
    case 'G': fwd =  1; trn = -1; break;
    case 'I': fwd =  1; trn =  1; break;
    case 'H': fwd = -1; trn = -1; break;
    case 'J': fwd = -1; trn =  1; break;
    case 'S':
    case 'D': fwd =  0; trn =  0; break;
    case 'q': spd = 100; break;
    // tombol lampu/klakson di aplikasi RC Car: diabaikan
    case 'W': case 'w': case 'U': case 'u':
    case 'V': case 'v': case 'X': case 'x': break;
    default:
      if (c >= '0' && c <= '9') spd = 30 + (c - '0') * 7;
      else matched = false;
      break;
  }
  if (matched) {
    portENTER_CRITICAL(&mux);
    driveFwd = fwd; driveTurn = trn; speedPct = spd; driveLeaseMs = 0;
    portEXIT_CRITICAL(&mux);
  }
  return matched;
}

void handleCommand(String cmd) {
  cmd.trim();
  if (!cmd.length()) return;

  // Cek perintah 2-huruf dulu (ml, mr, zl, nd, zr)
  if (cmd.startsWith("ml")) {
    String arg = cmd.substring(2); arg.trim();
    if (!arg.length()) { reply("Butuh angka PWM, contoh: ml 120\n"); return; }
    if (gTel.st == 1) { reply("Tolak: ketik 'e' (OFF) dulu sebelum tes motor.\n"); return; }
    singleMask = 1; singlePwm = arg.toInt(); reqSingleTest = true;
    return;
  }
  if (cmd.startsWith("mr")) {
    String arg = cmd.substring(2); arg.trim();
    if (!arg.length()) { reply("Butuh angka PWM, contoh: mr 120\n"); return; }
    if (gTel.st == 1) { reply("Tolak: ketik 'e' (OFF) dulu sebelum tes motor.\n"); return; }
    singleMask = 2; singlePwm = arg.toInt(); reqSingleTest = true;
    return;
  }
  if (cmd.startsWith("zl")) {
    String arg = cmd.substring(2); arg.trim();
    if (!arg.length()) { reply("Butuh angka, contoh: zl 105\n"); return; }
    int v = constrain(arg.toInt(), 0, 200);
    portENTER_CRITICAL(&mux); P.dzL = v; portEXIT_CRITICAL(&mux);
    printConfig(); return;
  }
  if (cmd.startsWith("nd")) {
    String arg = cmd.substring(2); arg.trim();
    if (!arg.length()) { reply("Butuh angka, contoh: nd 26\n"); return; }
    float v = constrain(arg.toFloat(), 0.0f, 150.0f);
    portENTER_CRITICAL(&mux); P.kvDrive = v; portEXIT_CRITICAL(&mux);
    printConfig(); return;
  }
  if (cmd.startsWith("zr")) {
    String arg = cmd.substring(2); arg.trim();
    if (!arg.length()) { reply("Butuh angka, contoh: zr 105\n"); return; }
    int v = constrain(arg.toInt(), 0, 200);
    portENTER_CRITICAL(&mux); P.dzR = v; portEXIT_CRITICAL(&mux);
    printConfig(); return;
  }

  char c = cmd.charAt(0);
  String argStr = (cmd.length() > 1) ? cmd.substring(1) : "";
  argStr.trim();
  bool hasArg = (argStr.length() > 0);
  float val = hasArg ? argStr.toFloat() : 0.0f;

  // 's' tanpa angka dianggap STOP agar tidak menimpa setpoint menjadi 0.00
  if (c == 's' && !hasArg) {
    portENTER_CRITICAL(&mux);
    driveFwd = 0; driveTurn = 0;
    portEXIT_CRITICAL(&mux);
    reply("STOP (untuk ubah setpoint ketik: s -0.80)\n");
    return;
  }

  // Lindungi semua perintah numerik agar huruf tunggal tanpa angka tidak me-reset gain ke 0
  if (!hasArg && strchr("pidnjkgbatyz", c)) {
    reply("Butuh angka, contoh: p 55\n");
    return;
  }

  switch (c) {
    case 'p': portENTER_CRITICAL(&mux); P.Kp = constrain(val, 0.0f, 300.0f); portEXIT_CRITICAL(&mux); break;
    case 'i': portENTER_CRITICAL(&mux); P.Ki = constrain(val, 0.0f, 200.0f); portEXIT_CRITICAL(&mux); reqResetInt = true; break;
    case 'd': portENTER_CRITICAL(&mux); P.Kd = constrain(val, 0.0f, 30.0f); portEXIT_CRITICAL(&mux); break;
    case 'n': portENTER_CRITICAL(&mux); P.Kv = constrain(val, 0.0f, 150.0f); portEXIT_CRITICAL(&mux); break;
    case 'j': portENTER_CRITICAL(&mux); P.kt = constrain(val, -5.0f, 5.0f); portEXIT_CRITICAL(&mux); break;
    case 'k': portENTER_CRITICAL(&mux); P.kSpeed = constrain(val, 0.0f, 0.1f); portEXIT_CRITICAL(&mux); break;
    case 'g': portENTER_CRITICAL(&mux); P.kTrim = constrain(val, 0.0f, 0.05f); portEXIT_CRITICAL(&mux); break;
    case 'b': portENTER_CRITICAL(&mux); P.iLimit = constrain(val, 0.0f, 10.0f); portEXIT_CRITICAL(&mux); break;
    case 's': portENTER_CRITICAL(&mux); P.setpoint = constrain(val, -15.0f, 15.0f); portEXIT_CRITICAL(&mux); reqResetTrim = true; break;
    case 'a': portENTER_CRITICAL(&mux); P.maxLean = constrain(val, 0.0f, 10.0f); portEXIT_CRITICAL(&mux); break;
    case 't': portENTER_CRITICAL(&mux); P.maxTurn = constrain(val, 0.0f, 150.0f); portEXIT_CRITICAL(&mux); break;
    case 'y': portENTER_CRITICAL(&mux); P.yawKp = constrain(val, -5.0f, 5.0f); portEXIT_CRITICAL(&mux); break;
    case 'z': {
      int dz = constrain((int)val, 0, 200);
      portENTER_CRITICAL(&mux); P.dzL = dz; P.dzR = dz; portEXIT_CRITICAL(&mux);
      break;
    }
    case 'h':
      reqZero = true;
      reply("Set zero: setpoint disamakan dengan sudut saat ini.\n");
      return;
    case 'e':
      portENTER_CRITICAL(&mux); motorsEnabled = !motorsEnabled; portEXIT_CRITICAL(&mux);
      reply(motorsEnabled ? "Motor ON (tegakkan dalam +-5 deg untuk aktif)\n" : "Motor OFF\n");
      return;
    case 'o':
      reqCalib = true;
      reply("Kalibrasi gyro diminta (diamkan robot)...\n");
      return;
    case 'm':
      if (gTel.st == 1) { reply("Tolak: ketik 'e' (OFF) dulu sebelum tes motor.\n"); return; }
      reqMotorTest = true;
      reply("Tes motor dimulai (pastikan roda terangkat)...\n");
      return;
    case 'l':
      logEnabled = !logEnabled;
      reply(logEnabled ? "Log CSV ON\n" : "Log CSV OFF\n");
      if (logEnabled) printCsvHeader();
      return;
    case 'r':
      rawLog = !rawLog;
      reply(rawLog ? "Raw IMU ON\n" : "Raw IMU OFF\n");
      return;
    case 'f':
      if (hasArg && val == 0.0f) {
        Params def;
        portENTER_CRITICAL(&mux); P = def; portEXIT_CRITICAL(&mux);
        reply("Default H1 Hybrid dipulihkan ke RAM (ketik 'f' untuk simpan ke NVS).\n");
      } else {
        saveParams();
      }
      break;
    case 'c':
      break;
    default:
      reply("Perintah: p i d n(Kv) j(kt) k(kSpd) g(kTrim) b(iLim) s h(zero) a t z/zl/zr y e o m/ml/mr l r f c\n");
      return;
  }
  printConfig();
}

void processChar(char c, String &buf) {
  if (c == '\n' || c == '\r') {
    if (buf.length()) handleCommand(buf);
    buf = "";
    return;
  }
  if (buf.length() == 0) {
    if (handleDriveChar(c)) return;
    if (c == 0 || !strchr("pidnjkgbsatzyheomlrfc", c)) return;
  }
  if (buf.length() < 28) buf += c;
}

void readSerialInput() {
  while (Serial.available()) processChar((char)Serial.read(), serialBuf);
}

// ================== WIFI AP & HTTP API (GAMEPAD + AUTO-TUNING 50 Hz) ==================
void sendCorsHeaders() {
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type,X-Robot");
}

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", PAGE);
}

void handleStatus() {
  Params c;
  TelSnap t;
  int fwd, trn, spd, tN;
  bool motEn;
  portENTER_CRITICAL(&mux);
  c     = P;
  t     = gTel;
  fwd   = driveFwd;
  trn   = driveTurn;
  spd   = speedPct;
  motEn = motorsEnabled;
  tN    = telCount;
  portEXIT_CRITICAL(&mux);

  char json[1024];
  snprintf(json, sizeof(json),
           "{\"ms\":%lu,\"ang\":%.2f,\"tgt\":%.2f,\"err\":%.2f,\"rate\":%.1f,\"yaw\":%.1f,"
           "\"out\":%.1f,\"P\":%.1f,\"I\":%.1f,\"D\":%.1f,\"V\":%.1f,"
           "\"vhat\":%.2f,\"vLpf\":%.2f,\"spdEst\":%.1f,\"trim\":%.2f,\"lean\":%.2f,"
           "\"pwmL\":%d,\"pwmR\":%d,\"dtMax\":%lu,\"st\":%d,\"en\":%d,"
           "\"fwd\":%d,\"trn\":%d,\"spd\":%d,\"up\":%lu,\"who\":%u,"
           "\"gBias\":%.3f,\"zBias\":%.3f,\"telN\":%d,"
           "\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"kv\":%.2f,\"kvDrive\":%.2f,"
           "\"kt\":%.2f,\"iLim\":%.2f,\"set\":%.2f,\"maxLean\":%.2f,\"maxTurn\":%.0f,"
           "\"dzL\":%d,\"dzR\":%d,\"yawKp\":%.2f}",
           (unsigned long)t.ms, t.ang, t.tgt, t.ang - t.tgt, t.rate, t.yawRate,
           t.out, t.pTerm, t.iTerm, t.dTerm, t.vTerm,
           t.vhat, t.vhatLpf, t.spdEst, t.trim, t.lean,
           t.pwmL, t.pwmR, (unsigned long)t.dtMaxUs, (int)t.st, motEn ? 1 : 0,
           fwd, trn, spd, (unsigned long)(millis() / 1000UL), (unsigned)gWhoAmI,
           gyroOffset, gzOffset, tN,
           c.Kp, c.Ki, c.Kd, c.Kv, c.kvDrive,
           c.kt, c.iLimit, c.setpoint, c.maxLean, c.maxTurn,
           c.dzL, c.dzR, c.yawKp);
  sendCorsHeaders();
  server.send(200, "application/json", json);
}

void handleTel() {
  sendCorsHeaders();
  if (server.arg("clear") == "1") {
    portENTER_CRITICAL(&mux);
    telHead = 0; telCount = 0;
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", "CLEARED\n");
    return;
  }

  int count, startIdx;
  portENTER_CRITICAL(&mux);
  count = telCount;
  startIdx = (telHead - count + TEL_CAP) % TEL_CAP;
  portEXIT_CRITICAL(&mux);

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv; charset=utf-8", "");
  server.sendContent("ms,ang,tgt,rate,yaw,out,P,I,D,V,vhat,vLpf,spd,trim,pwmL,pwmR,dtMax,st\n");

  char chunk[1024];
  size_t len = 0;
  for (int i = 0; i < count; i++) {
    TelSample s;
    int idx = (startIdx + i) % TEL_CAP;
    portENTER_CRITICAL(&mux);
    s = telRing[idx];
    portEXIT_CRITICAL(&mux);

    int n = snprintf(chunk + len, sizeof(chunk) - len,
                     "%lu,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.1f,%.2f,%d,%d,%u,%d\n",
                     (unsigned long)s.ms,
                     s.ang100 * 0.01f, s.tgt100 * 0.01f, s.rate10 * 0.1f, s.yaw10 * 0.1f, s.out10 * 0.1f,
                     s.p10 * 0.1f, s.i10 * 0.1f, s.d10 * 0.1f, s.v10 * 0.1f,
                     s.vhat100 * 0.01f, s.vLpf100 * 0.01f, s.spd10 * 0.1f, s.trim100 * 0.01f,
                     (int)s.pwmL, (int)s.pwmR, (unsigned)s.dtMax, (int)s.st);
    if (n > 0) len += (size_t)n;
    if (len > 860) {
      chunk[len] = '\0';
      server.sendContent(chunk);
      len = 0;
    }
  }
  if (len > 0) {
    chunk[len] = '\0';
    server.sendContent(chunk);
  }
  server.sendContent("");
}

void handleHttpCommand() {
  sendCorsHeaders();
  String body = server.arg("plain");
  if (!body.length()) body = server.arg("cmd");
  body.trim();
  if (!body.length()) {
    server.send(400, "text/plain", "Perintah kosong");
    return;
  }

  int mvD = 0, mvT = 0, spdVal = 0;
  if (sscanf(body.c_str(), "move %d %d", &mvD, &mvT) == 2 &&
      mvD >= -1 && mvD <= 1 && mvT >= -1 && mvT <= 1) {
    portENTER_CRITICAL(&mux);
    driveFwd = mvD; driveTurn = mvT;
    driveLeaseMs = (mvD != 0 || mvT != 0) ? (millis() + 600UL) : 0UL;
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", "OK");
    return;
  }
  if (sscanf(body.c_str(), "speed %d", &spdVal) == 1) {
    portENTER_CRITICAL(&mux);
    speedPct = constrain(spdVal, 30, 100);
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", "OK");
    return;
  }
  if (body == "arm") {
    portENTER_CRITICAL(&mux);
    motorsEnabled = true;
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", "OK: Motor ON (tegakkan dalam +-5 deg)");
    return;
  }
  if (body == "stop") {
    portENTER_CRITICAL(&mux);
    motorsEnabled = false;
    driveFwd = 0; driveTurn = 0; driveLeaseMs = 0;
    portEXIT_CRITICAL(&mux);
    server.send(200, "text/plain", "OK: Motor OFF");
    return;
  }
  if (body == "zero") {
    reqZero = true;
    server.send(200, "text/plain", "OK: Zero diperbarui");
    return;
  }
  if (body == "calib") {
    if (gTel.st == 1) {
      server.send(400, "text/plain", "Matikan motor dulu sebelum kalibrasi gyro");
      return;
    }
    reqCalib = true;
    server.send(200, "text/plain", "OK: Kalibrasi gyro dimulai");
    return;
  }
  if (body == "save") {
    saveParams();
    server.send(200, "text/plain", "OK: Parameter tersimpan ke NVS");
    return;
  }
  if (body == "default") {
    Params def;
    portENTER_CRITICAL(&mux); P = def; portEXIT_CRITICAL(&mux);
    reqResetInt = true; reqResetTrim = true;
    server.send(200, "text/plain", "OK: Default BBT8 dipulihkan ke RAM");
    return;
  }

  float tKp, tKi, tKd, tKv, tKvDrv, tSet, tLean, tTurn, tDzL, tDzR, tYaw;
  if (sscanf(body.c_str(), "tune %f %f %f %f %f %f %f %f %f %f %f",
             &tKp, &tKi, &tKd, &tKv, &tKvDrv, &tSet, &tLean, &tTurn, &tDzL, &tDzR, &tYaw) == 11) {
    bool setChanged = false, kiChanged = false;
    portENTER_CRITICAL(&mux);
    setChanged = fabsf(constrain(tSet, -15.0f, 15.0f) - P.setpoint) > 0.001f;
    kiChanged  = fabsf(constrain(tKi, 0.0f, 200.0f) - P.Ki) > 0.001f;
    P.Kp       = constrain(tKp, 0.0f, 300.0f);
    P.Ki       = constrain(tKi, 0.0f, 200.0f);
    P.Kd       = constrain(tKd, 0.0f, 30.0f);
    P.Kv       = constrain(tKv, 0.0f, 150.0f);
    P.kvDrive  = constrain(tKvDrv, 0.0f, 150.0f);
    P.setpoint = constrain(tSet, -15.0f, 15.0f);
    P.maxLean  = constrain(tLean, 0.0f, 10.0f);
    P.maxTurn  = constrain(tTurn, 0.0f, 150.0f);
    P.dzL      = constrain((int)lroundf(tDzL), 0, 200);
    P.dzR      = constrain((int)lroundf(tDzR), 0, 200);
    P.yawKp    = constrain(tYaw, -5.0f, 5.0f);
    portEXIT_CRITICAL(&mux);
    if (setChanged) reqResetTrim = true;
    if (kiChanged)  reqResetInt = true;
    printConfig();
    server.send(200, "text/plain", "OK: Parameter BBT8 diterapkan live");
    return;
  }

  // Fallback: semua perintah CLI (p, i, d, n, nd, s, y, z, zl, zr, ml, mr, m, dll.)
  String cap = "";
  httpReplyCap = &cap;
  handleCommand(body);
  httpReplyCap = nullptr;
  if (!cap.length()) cap = "OK";
  server.send(200, "text/plain", cap);
}

void setupWebServer() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4);
  WiFi.setTxPower(WIFI_POWER_15dBm);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/tel", HTTP_GET, handleTel);
  server.on("/command", HTTP_POST, handleHttpCommand);
  server.on("/command", HTTP_OPTIONS, []() { sendCorsHeaders(); server.send(204); });
  server.begin();
  Serial.printf("WiFi AP siap: SSID='%s' PASS='%s' -> http://192.168.4.1\n", AP_SSID, AP_PASS);
}

// ================== SETUP & LOOP ==================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Self Balancing Robot (BBT8 WiFi AP + Core 1 Task 200 Hz) ===");

  setupMotors();
  motorsOff();

  prefs.begin("sbrbt", false);
  loadParams();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  delay(80);

  setupMPU();
  delay(200);
  calibrateGyro();
  if (biasDirty) {
    biasDirty = false;
    prefs.putFloat("gbias", gyroOffset);
    prefs.putFloat("zbias", gzOffset);
  }

  // Mulai WiFi AP + HTTP Server SEBELUM controlTask prioritas tinggi agar init driver bersih
  setupWebServer();

  // Mulai task kontrol 200 Hz di Core 1 (priority 5, terisolasi dari trafik WiFi)
  xTaskCreatePinnedToCore(controlTask, "ctrl", 6144, nullptr, 5, nullptr, 1);

  printConfig();
  if (logEnabled) printCsvHeader();
}

void loop() {
  server.handleClient();
  readSerialInput();

  if (biasDirty) {
    biasDirty = false;
    prefs.putFloat("gbias", gyroOffset);
    prefs.putFloat("zbias", gzOffset);
  }

  // Stream telemetri USB Serial 10 Hz (opsional, tidak pernah memblokir controlTask!)
  uint32_t nowMs = millis();
  if ((logEnabled || rawLog) && (uint32_t)(nowMs - lastPrint) >= 100) {
    lastPrint = nowMs;
    TelSnap s;
    portENTER_CRITICAL(&mux);
    s = gTel;
    gDtMaxUs = 0;
    portEXIT_CRITICAL(&mux);

    if (logEnabled) {
      const char *stTxt = (s.st == 1) ? "AKTIF" : (s.st == 0 ? "JATUH" : "OFF");
      Serial.printf("%lu,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.2f,%d,%d,%lu,%s\n",
                    (unsigned long)s.ms, s.ang, s.tgt, s.rate, s.out,
                    s.pTerm, s.iTerm, s.dTerm, s.vTerm,
                    s.vhat, s.spdEst, s.trim, s.pwmL, s.pwmR,
                    (unsigned long)s.dtMaxUs, stTxt);
    }
    if (rawLog) {
      Serial.printf("RAW: ax=%.2f ay=%.2f az=%.2f gx=%.1f gy=%.1f gz=%.1f acc=%.2f\n",
                    s.rawAx, s.rawAy, s.rawAz, s.rawGx, s.rawGy, s.rawGz, s.accAng);
    }
  }

  delay(1);
}
