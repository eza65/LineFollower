/*
  =====================================================================
  CHEETOBOT - LINE FOLLOWER 16 SENSOR + DASHBOARD & MENU OLED
  Target: ESP32 (Arduino-ESP32 Core 3.x)
  Library: Adafruit GFX, Adafruit SSD1306, Wire, Preferences
  =====================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include "RobotTypes.h"

// ===================== TIPE DATA =====================
enum IdTombol : int8_t {
  BTN_NONE = -1,
  BTN_UP = 0,
  BTN_DOWN,
  BTN_LEFT,
  BTN_RIGHT,
  BTN_OK,
  BTN_BACK
};

enum TipeParam : uint8_t { P_INT, P_FLOAT, P_ENUM };

struct Param {
  const char* label;
  TipeParam   tipe;
  void*       ptr;
  float       vmin, vmax, step;
  const char* const* opsi;
  const char* nolTeks;
};

// ===================== PIN MOTOR =====================
#define M1_FI 17   // Kanan Maju
#define M1_BI 18   // Kanan Mundur
#define M2_FI 4    // Kiri Maju
#define M2_BI 16   // Kiri Mundur

#define PWM_FREQ 20000
#define PWM_RESOLUTION 8

// ===================== OLED SSD1306 128x64 =====================
#define OLED_WIDTH  128
#define OLED_HEIGHT 64
#define OLED_SDA 21
#define OLED_SCL 22
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);

// ===================== BATERAI (3S LiPo) =====================
#define BATTERY_PIN 13

const float R1 = 4700.0;
const float R2 = 1000.0;
const float FAKTOR_DIVIDER = (R1 + R2) / R2;

const unsigned long WAKTU_AVERAGE_MS = 100;
float calibrationFactor = 0.9933333;
float teganganBaterai = 0.0;

#define BATT_CELLS        3
#define BATT_V_PENUH      12.6f
#define BATT_V_KOSONG     9.0f
#define BATT_MIN_START_V  (3.3f * BATT_CELLS)
#define BATT_CUTOFF_V     (3.0f * BATT_CELLS)

// ===================== TOMBOL (1 PIN ADC TANGGA RESISTOR) =====================
#define BTN_PIN 36

#define NUM_BTN           6
#define BTN_DEBOUNCE_MS   25
#define BTN_REPEAT_DELAY  450
#define BTN_REPEAT_MS     90
#define BTN_LEARN_DELTA   150
#define BTN_GAP_MIN       60

const char* const NAMA_TOMBOL[NUM_BTN] = {
  "ATAS", "BAWAH", "KIRI (-)", "KANAN (+)", "OK", "KEMBALI"
};

// ===================== SENSOR 16 CHANNEL (CD4067) =====================
const uint8_t PIN_SIG = 27;
const uint8_t PIN_S0  = 32;
const uint8_t PIN_S1  = 33;
const uint8_t PIN_S2  = 25;
const uint8_t PIN_S3  = 26;
const uint8_t PIN_EN  = 14;

const uint8_t NUM_SENSOR = 16;
const uint8_t SELECT_PINS[4] = {PIN_S0, PIN_S1, PIN_S2, PIN_S3};

const uint8_t CHANNEL_MAP[NUM_SENSOR] = {
  15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0
};

#define ADC_ATTEN        ADC_6db
#define SAMPLES          4
#define SETTLE_US        60
#define CAL_TIME_MS      5000
#define MIN_RANGE        30
#define MIN_SENSOR_VALID 8
#define NVS_NAMESPACE    "linesensor"

#define POS_TENGAH       ((NUM_SENSOR - 1) * 1000 / 2)   // 7500
#define POS_MAKS         ((NUM_SENSOR - 1) * 1000)       // 15000

// ===================== STRUKTUR SLOT INDEKS LOMBA =====================
struct ProfilV2 {
  uint8_t  magic, versi, punyaKal, cadangan;
  int16_t  baseSpeed, maxSpeed, minSpeed;
  int16_t  gainKiri, gainKanan;
  int16_t  startDelay, lostTimeout, lineHitam;
  int16_t  ambangGaris, ambangNoise, ambangAktif;
  int16_t  slowBelok, turbo, tahanLurus, lurusPerempatan;
  int16_t  stopGaris, jarakStop, belokSiku, speedPutar;
  float    kp, ki, kd;
  uint16_t calMin[16];
  uint16_t calMax[16];
};

struct ProfilV3 {
  uint8_t  magic, versi, punyaKal, cadangan;
  int16_t  baseSpeed, maxSpeed, minSpeed;
  int16_t  gainKiri, gainKanan;
  int16_t  startDelay, lostTimeout, lineHitam;
  int16_t  ambangGaris, ambangNoise, ambangAktif;
  int16_t  slowBelok, turbo, tahanLurus, lurusPerempatan;
  int16_t  stopGaris, jarakStop, belokSiku, speedPutar;
  int16_t  finishMode, finishDurasi, finishAktif;
  float    kp, ki, kd;
  uint16_t calMin[16];
  uint16_t calMax[16];
};

struct Profil {
  uint8_t  magic, versi, punyaKal, cadangan;
  int16_t  baseSpeed, maxSpeed, minSpeed;
  int16_t  gainKiri, gainKanan;
  int16_t  startDelay, lostTimeout, lineHitam;
  int16_t  cekBaterai, debugSerial;
  int16_t  ambangGaris, ambangNoise, ambangAktif;
  int16_t  slowBelok, turbo, tahanLurus, lurusPerempatan;
  int16_t  stopGaris, jarakStop, belokSiku, speedPutar;
  int16_t  finishMode, finishDurasi, finishAktif;
  float    kp, ki, kd;
  uint16_t calMin[16];
  uint16_t calMax[16];
};
static_assert(NUM_SENSOR == 16, "Profil.calMin/calMax dibuat untuk 16 sensor");

struct ProfilV1 {
  uint8_t magic, versi;
  int16_t baseSpeed, maxSpeed, minSpeed;
  int16_t startDelay, lostTimeout, lineHitam;
  int16_t slowBelok, turbo, tahanLurus, lurusPerempatan;
  int16_t stopGaris, jarakStop, belokSiku, speedPutar;
  float   kp, ki, kd;
};

// ===================== PARAMETER FITUR LINTASAN =====================
#define LEBAR_STABIL_MS    25
#define LEBAR_LEPAS_MS     80
#define SLOW_ERR_PENUH     4.0f
#define SLOW_DERIV_PENUH   18.0f
#define TURBO_ERR_MAKS     0.6f
#define TURBO_WAKTU_MS     250
#define SIKU_MIN_SENSOR    5
#define SIKU_LAWAN_MAKS    2
#define SIKU_MAJU_MS       0
#define SIKU_MIN_MS        60
#define SIKU_MAKS_MS       700
#define SIKU_JEDA_MS       300
#define DERIV_FILTER_ALPHA 0.35f
#define FINISH_TOLERANSI   1

#define MAX_INDEKS         10
#define PROFIL_MAGIC       0xA5
#define PROFIL_VERSI       4
#define SETTINGS_VERSION   2

// ===================== VARIABEL GLOBAL =====================
Preferences prefs;

uint16_t rawVal[NUM_SENSOR];
uint16_t calMin[NUM_SENSOR];
uint16_t calMax[NUM_SENSOR];
uint16_t normVal[NUM_SENSOR];
int32_t  lastPosition = POS_TENGAH;
bool     garisTerdeteksi = false;
bool     kalibrasiValid = false;
uint8_t  sensorAktif = 0;
uint8_t  aktifKiri = 0;
uint8_t  aktifKanan = 0;

float kp = 25.0f, ki = 0.0f, kd = 1.0f;
int   baseSpeed = 130;
int   maxSpeed  = 220;
int   minSpeed  = 0;
int   startDelay = 3;
int   lostTimeout = 1200;
int   lineHitam = 1;
int   cekBaterai = 1;
int   debugSerial = 0;

int   slowBelok = 35;
int   turbo = 0;
int   tahanLurus = 0;
int   lurusPerempatan = 0;
int   stopGaris = 0;
int   jarakStop = 0;
int   belokSiku = 0;
int   speedPutar = 130;

int   gainKiri = 100;
int   gainKanan = 100;
int   ambangGaris = 300;
int   ambangNoise = 50;
int   ambangAktif = 500;

int   finishMode = 0;
int   finishDurasi = 150;
int   finishAktif = 1000;

int   aktifIdx = 0;
bool  profilBerubah = false;

uint16_t btnAdc[NUM_BTN];
uint16_t btnIdle = 0;
uint16_t btnTol = 100;
bool     btnValid = false;
int8_t   btnCand = BTN_NONE;
int8_t   btnStable = BTN_NONE;
int8_t   btnEvent = BTN_NONE;
uint32_t btnCandSince = 0, btnPressedAt = 0, btnLastRepeat = 0;
uint16_t btnRepeatCount = 0;

// Forward declarations
void kalibrasiSensor();
void jalankanRobot();
void layarDashboard();
void layarSystemInfo();

int32_t absl(int32_t v) { return v < 0 ? -v : v; }

// ===================== MOTOR =====================
void stopMotor1() { ledcWrite(M1_FI, 0); ledcWrite(M1_BI, 0); }
void stopMotor2() { ledcWrite(M2_FI, 0); ledcWrite(M2_BI, 0); }

void motor1Maju(int speed) {
  speed = constrain(speed, 0, 255);
  ledcWrite(M1_FI, speed);
  ledcWrite(M1_BI, 0);
}

void motor1Mundur(int speed) {
  speed = constrain(speed, 0, 255);
  ledcWrite(M1_FI, 0);
  ledcWrite(M1_BI, speed);
}

void motor2Maju(int speed) {
  speed = constrain(speed, 0, 255);
  ledcWrite(M2_FI, speed);
  ledcWrite(M2_BI, 0);
}

void motor2Mundur(int speed) {
  speed = constrain(speed, 0, 255);
  ledcWrite(M2_FI, 0);
  ledcWrite(M2_BI, speed);
}

void setMotor(int kiri, int kanan) {
  if (kiri >= 0)  motor2Maju(kiri);   else motor2Mundur(-kiri);
  if (kanan >= 0) motor1Maju(kanan);  else motor1Mundur(-kanan);
}

void stopMotor() {
  stopMotor1();
  stopMotor2();
}

void setMotorGain(int kiri, int kanan) {
  setMotor(kiri * gainKiri / 100, kanan * gainKanan / 100);
}

// ===================== BATERAI =====================
void batteryUpdate() {
  static unsigned long waktuMulai = 0;
  static float total = 0;
  static int jumlah = 0;

  unsigned long now = millis();
  if (waktuMulai == 0) waktuMulai = now;

  int adcMilliVolt = analogReadMilliVolts(BATTERY_PIN);
  total += (adcMilliVolt / 1000.0) * FAKTOR_DIVIDER;
  jumlah++;

  if (now - waktuMulai >= WAKTU_AVERAGE_MS) {
    if (jumlah > 0) teganganBaterai = (total / jumlah) * calibrationFactor;
    total = 0;
    jumlah = 0;
    waktuMulai = now;
  }
}

int persenBaterai(float v) {
  float p = (v - BATT_V_KOSONG) * 100.0f / (BATT_V_PENUH - BATT_V_KOSONG);
  return constrain((int)(p + 0.5f), 0, 100);
}

// ===================== MUX & SENSOR =====================
void muxEnable(bool on) {
  digitalWrite(PIN_EN, on ? LOW : HIGH);
}

void muxSelect(uint8_t ch) {
  for (uint8_t b = 0; b < 4; b++) {
    digitalWrite(SELECT_PINS[b], (ch >> b) & 0x01);
  }
}

uint16_t readChannel(uint8_t ch) {
  muxSelect(ch);
  delayMicroseconds(SETTLE_US);
  analogRead(PIN_SIG);

  uint32_t sum = 0;
  for (uint8_t i = 0; i < SAMPLES; i++) {
    sum += analogRead(PIN_SIG);
  }
  return sum / SAMPLES;
}

void readRaw() {
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    rawVal[i] = readChannel(CHANNEL_MAP[i]);
  }
}

uint32_t calSignature() {
  uint32_t h = 2166136261UL;
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    h = (h ^ CHANNEL_MAP[i]) * 16777619UL;
  }
  h = (h ^ (uint32_t)ADC_ATTEN) * 16777619UL;
  h = (h ^ (uint32_t)NUM_SENSOR) * 16777619UL;
  return h;
}

void saveCalibration() {
  if (!prefs.begin(NVS_NAMESPACE, false)) return;
  prefs.putUInt("sig", calSignature());
  prefs.putBytes("calMin", calMin, sizeof(calMin));
  prefs.putBytes("calMax", calMax, sizeof(calMax));
  prefs.end();
}

bool loadCalibration() {
  if (!prefs.begin(NVS_NAMESPACE, false)) return false;
  bool ok = false;
  if (prefs.getUInt("sig", 0) == calSignature() &&
      prefs.getBytesLength("calMin") == sizeof(calMin) &&
      prefs.getBytesLength("calMax") == sizeof(calMax)) {
    prefs.getBytes("calMin", calMin, sizeof(calMin));
    prefs.getBytes("calMax", calMax, sizeof(calMax));
    ok = true;
  }
  prefs.end();
  return ok;
}

void clearCalibration() {
  if (prefs.begin(NVS_NAMESPACE, false)) {
    prefs.clear();
    prefs.end();
  }
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    calMin[i] = 0;
    calMax[i] = 0;
  }
  kalibrasiValid = false;
}

bool sensorValid(uint8_t i) {
  return ((int32_t)calMax[i] - (int32_t)calMin[i]) >= MIN_RANGE;
}

uint8_t jumlahSensorValid() {
  uint8_t n = 0;
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    if (sensorValid(i)) n++;
  }
  return n;
}

void printCalibration() {
  Serial.println(F("Data kalibrasi (min / max):"));
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    Serial.printf("  S%02u: %4u / %4u%s\n", i, calMin[i], calMax[i],
                  sensorValid(i) ? "" : "   <-- rentang kecil!");
  }
}

void readNormalized() {
  readRaw();
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    int32_t range = (int32_t)calMax[i] - (int32_t)calMin[i];
    if (range < MIN_RANGE) {
      normVal[i] = 0;
      continue;
    }
    int32_t v = ((int32_t)rawVal[i] - calMin[i]) * 1000 / range;
    v = constrain(v, 0, 1000);
    normVal[i] = lineHitam ? v : (1000 - v);
  }
}

int32_t readLinePosition() {
  readNormalized();

  uint32_t weighted = 0, total = 0;
  bool onLine = false;
  sensorAktif = 0;
  aktifKiri = 0;
  aktifKanan = 0;

  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    uint16_t v = normVal[i];
    if (v > ambangGaris) onLine = true;
    if (v > ambangNoise) {
      weighted += (uint32_t)v * i * 1000UL;
      total    += v;
    }
    if (v > ambangAktif) {
      sensorAktif++;
      if (i < NUM_SENSOR / 2) aktifKiri++;
      else                    aktifKanan++;
    }
  }

  garisTerdeteksi = (onLine && total > 0);
  if (!garisTerdeteksi) {
    lastPosition = (lastPosition < POS_TENGAH) ? 0 : POS_MAKS;
  } else {
    lastPosition = weighted / total;
  }
  return lastPosition;
}

// ===================== SETTING & PROFIL INDEKS =====================
void setDefaults() {
  kp = 25.0f; ki = 0.0f; kd = 1.0f;
  baseSpeed = 130; maxSpeed = 220; minSpeed = 0;
  startDelay = 3; lostTimeout = 1200; lineHitam = 1;
  cekBaterai = 1; debugSerial = 0;
  slowBelok = 35; turbo = 0; tahanLurus = 0; lurusPerempatan = 0;
  stopGaris = 0; jarakStop = 0; belokSiku = 0; speedPutar = 130;
  gainKiri = 100; gainKanan = 100;
  ambangGaris = 300; ambangNoise = 50; ambangAktif = 500;
  finishMode = 0; finishDurasi = 150; finishAktif = 1000;
}

void saveSettings() {
  if (!prefs.begin("lfset", false)) return;
  prefs.putUShort("cfgver", SETTINGS_VERSION);
  prefs.putFloat("kp", kp); prefs.putFloat("ki", ki); prefs.putFloat("kd", kd);
  prefs.putInt("base", baseSpeed); prefs.putInt("maks", maxSpeed); prefs.putInt("min", minSpeed);
  prefs.putInt("tunda", startDelay); prefs.putInt("hilang", lostTimeout); prefs.putInt("hitam", lineHitam);
  prefs.putInt("cekbat", cekBaterai); prefs.putInt("dbg", debugSerial);
  prefs.putInt("slow", slowBelok); prefs.putInt("turbo", turbo);
  prefs.putInt("tahan", tahanLurus); prefs.putInt("lurusp", lurusPerempatan);
  prefs.putInt("stopg", stopGaris); prefs.putInt("jarak", jarakStop);
  prefs.putInt("siku", belokSiku); prefs.putInt("putar", speedPutar);
  prefs.putInt("gkiri", gainKiri); prefs.putInt("gkanan", gainKanan);
  prefs.putInt("ambg", ambangGaris); prefs.putInt("ambn", ambangNoise); prefs.putInt("amba", ambangAktif);
  prefs.putInt("fmode", finishMode); prefs.putInt("fdur", finishDurasi); prefs.putInt("faktif", finishAktif);
  prefs.putInt("aktif", aktifIdx);
  prefs.end();
}

void loadSettings() {
  if (!prefs.begin("lfset", false)) return;
  if (prefs.getUShort("cfgver", 0) != SETTINGS_VERSION) {
    prefs.end();
    setDefaults();
    saveSettings();
    return;
  }
  kp = prefs.getFloat("kp", kp); ki = prefs.getFloat("ki", ki); kd = prefs.getFloat("kd", kd);
  baseSpeed = constrain(prefs.getInt("base", baseSpeed), 0, 255);
  maxSpeed = constrain(prefs.getInt("maks", maxSpeed), 0, 255);
  minSpeed = constrain(prefs.getInt("min", minSpeed), -255, 255);
  startDelay = constrain(prefs.getInt("tunda", startDelay), 0, 10);
  lostTimeout = constrain(prefs.getInt("hilang", lostTimeout), 0, 5000);
  lineHitam = constrain(prefs.getInt("hitam", lineHitam), 0, 1);
  cekBaterai = constrain(prefs.getInt("cekbat", cekBaterai), 0, 1);
  debugSerial = constrain(prefs.getInt("dbg", debugSerial), 0, 1);
  slowBelok = constrain(prefs.getInt("slow", slowBelok), 0, 80);
  turbo = constrain(prefs.getInt("turbo", turbo), 0, 100);
  tahanLurus = constrain(prefs.getInt("tahan", tahanLurus), 0, 1000);
  lurusPerempatan = constrain(prefs.getInt("lurusp", lurusPerempatan), 0, 500);
  stopGaris = constrain(prefs.getInt("stopg", stopGaris), 0, 9);
  jarakStop = constrain(prefs.getInt("jarak", jarakStop), 0, 1000);
  belokSiku = constrain(prefs.getInt("siku", belokSiku), 0, 1);
  speedPutar = constrain(prefs.getInt("putar", speedPutar), 0, 255);
  gainKiri = constrain(prefs.getInt("gkiri", gainKiri), 50, 120);
  gainKanan = constrain(prefs.getInt("gkanan", gainKanan), 50, 120);
  ambangGaris = constrain(prefs.getInt("ambg", ambangGaris), 100, 800);
  ambangNoise = constrain(prefs.getInt("ambn", ambangNoise), 0, 200);
  ambangAktif = constrain(prefs.getInt("amba", ambangAktif), 200, 800);
  finishMode = constrain(prefs.getInt("fmode", finishMode), 0, 3);
  finishDurasi = constrain(prefs.getInt("fdur", finishDurasi), 0, 1000);
  finishAktif = constrain(prefs.getInt("faktif", finishAktif), 0, 10000);
  aktifIdx = constrain(prefs.getInt("aktif", 0), 0, MAX_INDEKS);
  prefs.end();
}

void isiProfil(Profil& p) {
  memset(&p, 0, sizeof(p));
  p.magic = PROFIL_MAGIC; p.versi = PROFIL_VERSI;
  p.kp = kp; p.ki = ki; p.kd = kd;
  p.baseSpeed = baseSpeed; p.maxSpeed = maxSpeed; p.minSpeed = minSpeed;
  p.gainKiri = gainKiri; p.gainKanan = gainKanan;
  p.startDelay = startDelay; p.lostTimeout = lostTimeout; p.lineHitam = lineHitam;
  p.cekBaterai = cekBaterai; p.debugSerial = debugSerial;
  p.ambangGaris = ambangGaris; p.ambangNoise = ambangNoise; p.ambangAktif = ambangAktif;
  p.slowBelok = slowBelok; p.turbo = turbo; p.tahanLurus = tahanLurus;
  p.lurusPerempatan = lurusPerempatan; p.stopGaris = stopGaris;
  p.jarakStop = jarakStop; p.belokSiku = belokSiku; p.speedPutar = speedPutar;
  p.finishMode = finishMode; p.finishDurasi = finishDurasi; p.finishAktif = finishAktif;
  if (kalibrasiValid) {
    p.punyaKal = 1;
    memcpy(p.calMin, calMin, sizeof(p.calMin));
    memcpy(p.calMax, calMax, sizeof(p.calMax));
  }
}

void salinSettingKeProfil(Profil& p) {
  p.kp = kp; p.ki = ki; p.kd = kd;
  p.baseSpeed = baseSpeed; p.maxSpeed = maxSpeed; p.minSpeed = minSpeed;
  p.gainKiri = gainKiri; p.gainKanan = gainKanan;
  p.startDelay = startDelay; p.lostTimeout = lostTimeout; p.lineHitam = lineHitam;
  p.cekBaterai = cekBaterai; p.debugSerial = debugSerial;
  p.ambangGaris = ambangGaris; p.ambangNoise = ambangNoise; p.ambangAktif = ambangAktif;
  p.slowBelok = slowBelok; p.turbo = turbo; p.tahanLurus = tahanLurus;
  p.lurusPerempatan = lurusPerempatan; p.stopGaris = stopGaris;
  p.jarakStop = jarakStop; p.belokSiku = belokSiku; p.speedPutar = speedPutar;
  p.finishMode = finishMode; p.finishDurasi = finishDurasi; p.finishAktif = finishAktif;
}

void terapkanProfil(const Profil& p, bool terapkanKalibrasi = true, bool simpanKalibrasi = true) {
  kp = p.kp; ki = p.ki; kd = p.kd;
  baseSpeed = constrain((int)p.baseSpeed, 0, 255);
  maxSpeed = constrain((int)p.maxSpeed, 0, 255);
  minSpeed = constrain((int)p.minSpeed, -255, 255);
  gainKiri = constrain((int)p.gainKiri, 50, 120);
  gainKanan = constrain((int)p.gainKanan, 50, 120);
  startDelay = constrain((int)p.startDelay, 0, 10);
  lostTimeout = constrain((int)p.lostTimeout, 0, 5000);
  lineHitam = constrain((int)p.lineHitam, 0, 1);
  cekBaterai = constrain((int)p.cekBaterai, 0, 1);
  debugSerial = constrain((int)p.debugSerial, 0, 1);
  ambangGaris = constrain((int)p.ambangGaris, 100, 800);
  ambangNoise = constrain((int)p.ambangNoise, 0, 200);
  ambangAktif = constrain((int)p.ambangAktif, 200, 800);
  slowBelok = constrain((int)p.slowBelok, 0, 80);
  turbo = constrain((int)p.turbo, 0, 100);
  tahanLurus = constrain((int)p.tahanLurus, 0, 1000);
  lurusPerempatan = constrain((int)p.lurusPerempatan, 0, 500);
  stopGaris = constrain((int)p.stopGaris, 0, 9);
  jarakStop = constrain((int)p.jarakStop, 0, 1000);
  belokSiku = constrain((int)p.belokSiku, 0, 1);
  speedPutar = constrain((int)p.speedPutar, 0, 255);
  finishMode = constrain((int)p.finishMode, 0, 3);
  finishDurasi = constrain((int)p.finishDurasi, 0, 1000);
  finishAktif = constrain((int)p.finishAktif, 0, 10000);

  if (p.punyaKal && terapkanKalibrasi) {
    memcpy(calMin, p.calMin, sizeof(calMin));
    memcpy(calMax, p.calMax, sizeof(calMax));
    kalibrasiValid = (jumlahSensorValid() >= MIN_SENSOR_VALID);
    if (simpanKalibrasi) saveCalibration();
  }
}

bool bacaProfil(uint8_t idx, Profil& p) {
  char key[8];
  snprintf(key, sizeof(key), "p%u", idx);
  if (!prefs.begin("lfprof", false)) return false;

  bool ok = false;
  size_t len = prefs.getBytesLength(key);
  if (len == sizeof(Profil)) {
    prefs.getBytes(key, &p, sizeof(Profil));
    ok = (p.magic == PROFIL_MAGIC && p.versi == PROFIL_VERSI);
  } else if (len == sizeof(ProfilV3)) {
    ProfilV3 o;
    prefs.getBytes(key, &o, sizeof(ProfilV3));
    if (o.magic == PROFIL_MAGIC && o.versi == 3) {
      memset(&p, 0, sizeof(p));
      p.magic = PROFIL_MAGIC; p.versi = PROFIL_VERSI; p.punyaKal = o.punyaKal;
      p.kp = o.kp; p.ki = o.ki; p.kd = o.kd;
      p.baseSpeed = o.baseSpeed; p.maxSpeed = o.maxSpeed; p.minSpeed = o.minSpeed;
      p.gainKiri = o.gainKiri; p.gainKanan = o.gainKanan;
      p.startDelay = o.startDelay; p.lostTimeout = o.lostTimeout; p.lineHitam = o.lineHitam;
      p.cekBaterai = 1; p.debugSerial = 0;
      p.ambangGaris = o.ambangGaris; p.ambangNoise = o.ambangNoise; p.ambangAktif = o.ambangAktif;
      p.slowBelok = o.slowBelok; p.turbo = o.turbo; p.tahanLurus = o.tahanLurus;
      p.lurusPerempatan = o.lurusPerempatan; p.stopGaris = o.stopGaris;
      p.jarakStop = o.jarakStop; p.belokSiku = o.belokSiku; p.speedPutar = o.speedPutar;
      p.finishMode = o.finishMode; p.finishDurasi = o.finishDurasi; p.finishAktif = o.finishAktif;
      memcpy(p.calMin, o.calMin, sizeof(p.calMin));
      memcpy(p.calMax, o.calMax, sizeof(p.calMax));
      ok = true;
    }
  } else if (len == sizeof(ProfilV2)) {
    ProfilV2 o;
    prefs.getBytes(key, &o, sizeof(ProfilV2));
    if (o.magic == PROFIL_MAGIC && o.versi == 2) {
      memset(&p, 0, sizeof(p));
      p.magic = PROFIL_MAGIC; p.versi = PROFIL_VERSI; p.punyaKal = o.punyaKal;
      p.kp = o.kp; p.ki = o.ki; p.kd = o.kd;
      p.baseSpeed = o.baseSpeed; p.maxSpeed = o.maxSpeed; p.minSpeed = o.minSpeed;
      p.gainKiri = o.gainKiri; p.gainKanan = o.gainKanan;
      p.startDelay = o.startDelay; p.lostTimeout = o.lostTimeout; p.lineHitam = o.lineHitam;
      p.cekBaterai = 1; p.debugSerial = 0;
      p.ambangGaris = o.ambangGaris; p.ambangNoise = o.ambangNoise; p.ambangAktif = o.ambangAktif;
      p.slowBelok = o.slowBelok; p.turbo = o.turbo; p.tahanLurus = o.tahanLurus;
      p.lurusPerempatan = o.lurusPerempatan; p.stopGaris = o.stopGaris;
      p.jarakStop = o.jarakStop; p.belokSiku = o.belokSiku; p.speedPutar = o.speedPutar;
      memcpy(p.calMin, o.calMin, sizeof(p.calMin));
      memcpy(p.calMax, o.calMax, sizeof(p.calMax));
      p.finishMode = 0; p.finishDurasi = 150; p.finishAktif = 1000;
      ok = true;
    }
  } else if (len == sizeof(ProfilV1)) {
    ProfilV1 o;
    prefs.getBytes(key, &o, sizeof(ProfilV1));
    if (o.magic == PROFIL_MAGIC && o.versi == 1) {
      memset(&p, 0, sizeof(p));
      p.magic = PROFIL_MAGIC; p.versi = PROFIL_VERSI;
      p.kp = o.kp; p.ki = o.ki; p.kd = o.kd;
      p.baseSpeed = o.baseSpeed; p.maxSpeed = o.maxSpeed; p.minSpeed = o.minSpeed;
      p.startDelay = o.startDelay; p.lostTimeout = o.lostTimeout; p.lineHitam = o.lineHitam;
      p.cekBaterai = 1; p.debugSerial = 0;
      p.slowBelok = o.slowBelok; p.turbo = o.turbo; p.tahanLurus = o.tahanLurus;
      p.lurusPerempatan = o.lurusPerempatan; p.stopGaris = o.stopGaris;
      p.jarakStop = o.jarakStop; p.belokSiku = o.belokSiku; p.speedPutar = o.speedPutar;
      p.gainKiri = 100; p.gainKanan = 100;
      p.ambangGaris = 300; p.ambangNoise = 50; p.ambangAktif = 500;
      p.finishMode = 0; p.finishDurasi = 150; p.finishAktif = 1000;
      ok = true;
    }
  }
  prefs.end();
  return ok;
}

void tulisProfil(uint8_t idx, const Profil& p) {
  char key[8];
  snprintf(key, sizeof(key), "p%u", idx);
  if (!prefs.begin("lfprof", false)) return;
  prefs.putBytes(key, &p, sizeof(Profil));
  prefs.end();
}

void hapusProfil(uint8_t idx) {
  char key[8];
  snprintf(key, sizeof(key), "p%u", idx);
  if (!prefs.begin("lfprof", false)) return;
  prefs.remove(key);
  prefs.end();
}

bool cekProfilBerubah() {
  if (aktifIdx <= 0) return false;
  Profil tersimpan, sekarang;
  if (!bacaProfil(aktifIdx, tersimpan)) return false;
  isiProfil(sekarang);
  return memcmp(&tersimpan, &sekarang, sizeof(Profil)) != 0;
}

void simpanKeIndeks(uint8_t idx) {
  Profil p;
  isiProfil(p);
  tulisProfil(idx, p);
  aktifIdx = idx;
  saveSettings();
  profilBerubah = false;
}

bool pakaiIndeks(uint8_t idx) {
  Profil p;
  if (!bacaProfil(idx, p)) return false;
  terapkanProfil(p);
  aktifIdx = idx;
  saveSettings();
  profilBerubah = cekProfilBerubah();
  return true;
}

void judulIndeks(char* buf, size_t n, const char* dasar) {
  if (aktifIdx > 0) snprintf(buf, n, "%s [%d%s]", dasar, aktifIdx, profilBerubah ? "*" : "");
  else              snprintf(buf, n, "%s", dasar);
}

// ===================== TOMBOL (ADC LADDER) =====================
uint16_t bacaAdcTombol() {
  uint32_t s = 0;
  for (uint8_t i = 0; i < 4; i++) s += analogRead(BTN_PIN);
  return s / 4;
}

uint16_t gapTombolTerkecil() {
  uint16_t v[NUM_BTN + 1];
  for (uint8_t i = 0; i < NUM_BTN; i++) v[i] = btnAdc[i];
  v[NUM_BTN] = btnIdle;

  for (uint8_t i = 1; i <= NUM_BTN; i++) {
    uint16_t k = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > k) {
      v[j + 1] = v[j];
      j--;
    }
    v[j + 1] = k;
  }

  uint16_t gap = 65535;
  for (uint8_t i = 1; i <= NUM_BTN; i++) {
    uint16_t d = v[i] - v[i - 1];
    if (d < gap) gap = d;
  }
  return gap;
}

void hitungToleransiTombol() {
  uint16_t t = gapTombolTerkecil() / 2;
  if (t < 40) t = 40;
  if (t > 250) t = 250;
  btnTol = t;
}

bool loadTombol() {
  if (!prefs.begin("lfbtn", false)) return false;
  bool ok = false;
  if (prefs.getBytesLength("adc") == sizeof(btnAdc)) {
    prefs.getBytes("adc", btnAdc, sizeof(btnAdc));
    btnIdle = prefs.getUShort("idle", 0);
    ok = true;
  }
  prefs.end();
  if (ok) hitungToleransiTombol();
  return ok;
}

void saveTombol() {
  if (!prefs.begin("lfbtn", false)) return;
  prefs.putBytes("adc", btnAdc, sizeof(btnAdc));
  prefs.putUShort("idle", btnIdle);
  prefs.end();
}

int8_t klasifikasiTombol(uint16_t v) {
  int bestD = abs((int)v - (int)btnIdle);
  int8_t best = BTN_NONE;
  for (uint8_t i = 0; i < NUM_BTN; i++) {
    int d = abs((int)v - (int)btnAdc[i]);
    if (d < bestD) {
      bestD = d;
      best = i;
    }
  }
  if (best != BTN_NONE && bestD > (int)btnTol) return BTN_NONE;
  return best;
}

void buttonsUpdate() {
  if (!btnValid) return;
  int8_t raw = klasifikasiTombol(bacaAdcTombol());
  uint32_t now = millis();

  if (raw != btnCand) {
    btnCand = raw;
    btnCandSince = now;
  } else if (raw != btnStable && now - btnCandSince >= BTN_DEBOUNCE_MS) {
    btnStable = raw;
    if (raw != BTN_NONE) {
      btnEvent = raw;
      btnPressedAt = now;
      btnLastRepeat = now;
      btnRepeatCount = 0;
    }
  }

  if (btnStable >= BTN_UP && btnStable <= BTN_RIGHT) {
    if (now - btnPressedAt >= BTN_REPEAT_DELAY && now - btnLastRepeat >= BTN_REPEAT_MS) {
      btnEvent = btnStable;
      btnLastRepeat = now;
      btnRepeatCount++;
    }
  }
}

int8_t getButton() {
  int8_t e = btnEvent;
  btnEvent = BTN_NONE;
  return e;
}

void clearButtonEvents() { btnEvent = BTN_NONE; }

void cekSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'p' || c == 'P') {
      printCalibration();
      Serial.printf("Kp=%.2f Ki=%.2f Kd=%.2f | speed=%d/%d | idx=%d\n",
                    kp, ki, kd, baseSpeed, maxSpeed, aktifIdx);
    }
  }
}

void updateInput() {
  buttonsUpdate();
  batteryUpdate();
  cekSerial();
}

void tungguLepas() {
  while (btnStable != BTN_NONE) {
    updateInput();
    delay(2);
  }
  clearButtonEvents();
}

// ===================== KOMPONEN GRAFIS UI OLED (GAYA REFERENSI) =====================
void teksTengah(const char* s, int y, uint8_t size) {
  display.setTextSize(size);
  int w = strlen(s) * 6 * size;
  display.setCursor((OLED_WIDTH - w) / 2, y);
  display.print(s);
  display.setTextSize(1);
}

// Ikon 8x8 pixel untuk header sesuai tema balap
void gambarIkonHeader(const char* judul, int x, int y, uint16_t col) {
  if (strstr(judul, "PID") || strstr(judul, "INDEKS &")) {
    // Ikon slider tuning
    display.drawFastHLine(x, y + 1, 8, col);
    display.fillRect(x + 2, y, 2, 3, col);
    display.drawFastHLine(x, y + 4, 8, col);
    display.fillRect(x + 5, y + 3, 2, 3, col);
    display.drawFastHLine(x, y + 7, 8, col);
    display.fillRect(x + 1, y + 6, 2, 3, col);
  } else if (strstr(judul, "SPEED")) {
    // Ikon speedometer
    display.drawCircle(x + 4, y + 4, 4, col);
    display.drawLine(x + 4, y + 4, x + 6, y + 2, col);
  } else if (strstr(judul, "SENSOR") || strstr(judul, "KALIBRASI")) {
    // Ikon target crosshair
    display.drawCircle(x + 4, y + 4, 3, col);
    display.drawFastVLine(x + 4, y, 9, col);
    display.drawFastHLine(x, y + 4, 9, col);
  } else if (strstr(judul, "LINTASAN")) {
    // Ikon jalur lintasan S
    display.drawCircle(x + 2, y + 2, 1, col);
    display.drawLine(x + 2, y + 2, x + 6, y + 4, col);
    display.drawLine(x + 6, y + 4, x + 2, y + 6, col);
    display.drawCircle(x + 6, y + 6, 1, col);
  } else if (strstr(judul, "FINISH") || strstr(judul, "BERHENTI")) {
    // Ikon bendera finish
    display.drawFastVLine(x + 1, y, 8, col);
    display.fillRect(x + 2, y, 3, 2, col);
    display.fillRect(x + 5, y + 2, 3, 2, col);
    display.fillRect(x + 2, y + 4, 3, 2, col);
  } else if (strstr(judul, "BATERAI") || strstr(judul, "BATTERY")) {
    // Ikon baterai
    display.drawRect(x, y + 2, 7, 5, col);
    display.fillRect(x + 7, y + 3, 2, 3, col);
    display.fillRect(x + 2, y + 3, 3, 3, col);
  } else if (strstr(judul, "INDEKS") || strstr(judul, "IDX")) {
    // Ikon folder slot
    display.drawRect(x, y + 2, 8, 6, col);
    display.fillRect(x, y + 1, 4, 2, col);
  } else if (strstr(judul, "SIAP")) {
    // Ikon play
    display.fillTriangle(x + 1, y, x + 1, y + 7, x + 7, y + 4, col);
  } else if (strstr(judul, "INFO")) {
    // Ikon info
    display.drawCircle(x + 4, y + 4, 4, col);
    display.drawPixel(x + 4, y + 2, col);
    display.drawFastVLine(x + 4, y + 4, 3, col);
  } else {
    // Ikon gear standar
    display.drawCircle(x + 4, y + 4, 3, col);
    display.drawPixel(x + 4, y, col);
    display.drawPixel(x + 4, y + 8, col);
    display.drawPixel(x, y + 4, col);
    display.drawPixel(x + 8, y + 4, col);
  }
}

void gambarBingkaiUtama() {
  display.drawRoundRect(0, 0, OLED_WIDTH, OLED_HEIGHT, 4, SSD1306_WHITE);
}

void gambarJudul(const char* judul, bool tampilVolt) {
  gambarBingkaiUtama();
  gambarIkonHeader(judul, 4, 2, SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(15, 2);
  display.print(judul);

  if (tampilVolt) {
    float level = constrain((teganganBaterai - BATT_V_KOSONG) / (BATT_V_PENUH - BATT_V_KOSONG), 0.0f, 1.0f);
    int fill = (int)(8.0f * level + 0.5f);
    display.drawRoundRect(110, 2, 13, 8, 1, SSD1306_WHITE);
    display.fillRect(123, 4, 2, 4, SSD1306_WHITE);
    if (fill > 0) display.fillRect(112, 4, fill, 4, SSD1306_WHITE);
  }
  display.drawFastHLine(2, 11, OLED_WIDTH - 4, SSD1306_WHITE);
}

void gambarBaris(uint8_t r, bool terpilih, const char* label, const char* nilai) {
  int y = 14 + r * 10;
  if (terpilih) {
    display.fillRoundRect(3, y - 1, 119, 10, 2, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setCursor(5, y);
    display.print(">");
  } else {
    display.setTextColor(SSD1306_WHITE);
  }
  display.setCursor(terpilih ? 13 : 9, y);
  display.print(label);
  if (nilai) {
    display.setCursor(119 - strlen(nilai) * 6, y);
    display.print(nilai);
  }
  display.setTextColor(SSD1306_WHITE);
}

void gambarScrollbar(uint8_t n, uint8_t top) {
  const uint8_t visibleRows = 4;
  if (n <= visibleRows) return;
  const int trackY = 14;
  const int trackH = 39;
  int thumbH = trackH * visibleRows / n;
  if (thumbH < 5) thumbH = 5;
  int y = trackY + (trackH - thumbH) * top / (n - visibleRows);
  display.drawFastVLine(124, trackY, trackH, SSD1306_WHITE);
  display.fillRoundRect(123, y, 3, thumbH, 1, SSD1306_WHITE);
}

void gambarFooter(const char* teks) {
  display.drawFastHLine(2, 54, OLED_WIDTH - 4, SSD1306_WHITE);
  int w = strlen(teks) * 6;
  display.setCursor((OLED_WIDTH - w) / 2, 56);
  display.print(teks);
}

void gambarBarSegmen(int x, int y, int w, int h, int persen) {
  display.drawRoundRect(x, y, w, h, 2, SSD1306_WHITE);
  int segW = 4;
  int gap = 2;
  int maxSeg = (w - 4) / (segW + gap);
  int aktifSeg = (persen * maxSeg + 50) / 100;
  for (int i = 0; i < aktifSeg && i < maxSeg; i++) {
    display.fillRect(x + 3 + i * (segW + gap), y + 2, segW, h - 4, SSD1306_WHITE);
  }
}

void toast(const char* l1, const char* l2, uint16_t ms) {
  display.clearDisplay();
  display.drawRoundRect(4, 8, 120, 48, 5, SSD1306_WHITE);
  display.drawFastHLine(12, 16, 104, SSD1306_WHITE);
  if (l2) {
    teksTengah(l1, 22, 1);
    teksTengah(l2, 35, 1);
  } else {
    teksTengah(l1, 29, 1);
  }
  display.display();

  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    updateInput();
    delay(2);
  }
  clearButtonEvents();
}

bool konfirmasi(const char* l1, const char* l2) {
  clearButtonEvents();
  display.clearDisplay();
  display.drawRoundRect(3, 4, 122, 56, 5, SSD1306_WHITE);
  display.fillRoundRect(5, 6, 118, 11, 2, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  teksTengah("KONFIRMASI", 8, 1);
  display.setTextColor(SSD1306_WHITE);
  teksTengah(l1, 22, 1);
  teksTengah(l2, 32, 1);
  display.fillRoundRect(11, 45, 48, 10, 2, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setCursor(20, 46);
  display.print("OK YA");
  display.setTextColor(SSD1306_WHITE);
  display.drawRoundRect(68, 45, 49, 10, 2, SSD1306_WHITE);
  display.setCursor(80, 46);
  display.print("BACK");
  display.display();

  while (true) {
    updateInput();
    int8_t b = getButton();
    if (b == BTN_OK) return true;
    if (b == BTN_BACK) return false;
    delay(2);
  }
}

// ===================== SPLASH STARTUP BERGAYA BALAP =====================
void tampilStartup() {
  for (int prog = 15; prog <= 100; prog += 17) {
    display.clearDisplay();
    gambarBingkaiUtama();

    // Bendera start kiri & kanan
    display.drawFastVLine(16, 12, 18, SSD1306_WHITE);
    display.fillRect(6, 12, 4, 3, SSD1306_WHITE);
    display.fillRect(10, 15, 4, 3, SSD1306_WHITE);
    display.fillRect(6, 18, 4, 3, SSD1306_WHITE);

    display.drawFastVLine(111, 12, 18, SSD1306_WHITE);
    display.fillRect(113, 12, 4, 3, SSD1306_WHITE);
    display.fillRect(117, 15, 4, 3, SSD1306_WHITE);
    display.fillRect(113, 18, 4, 3, SSD1306_WHITE);

    // Siluet mobil balap top-down di tengah atas
    display.fillRoundRect(56, 7, 16, 18, 4, SSD1306_WHITE);
    display.fillRect(52, 9, 3, 6, SSD1306_WHITE);    // roda depan kiri
    display.fillRect(73, 9, 3, 6, SSD1306_WHITE);    // roda depan kanan
    display.fillRect(51, 18, 4, 6, SSD1306_WHITE);   // roda belakang kiri
    display.fillRect(73, 18, 4, 6, SSD1306_WHITE);   // roda belakang kanan
    display.fillRect(54, 4, 20, 2, SSD1306_WHITE);   // sayap depan
    display.fillRect(61, 12, 6, 6, SSD1306_BLACK);   // kokpit

    // Judul CHEETOBOT & subjudul
    teksTengah("CHEETOBOT", 27, 2);
    teksTengah("LINE FOLLOWER", 43, 1);

    // Progress bar segmen & status
    gambarBarSegmen(16, 52, 96, 6, prog);
    display.display();
    delay(220);
  }
}

// ===================== DASHBOARD UTAMA (SEBELUM MENU) =====================
void layarDashboard() {
  uint32_t lastDraw = 0;
  clearButtonEvents();

  while (true) {
    updateInput();
    int8_t b = getButton();

    if (b == BTN_OK) {
      return; // Masuk ke Menu Utama
    } else if (b == BTN_RIGHT || b == BTN_UP) {
      jalankanRobot();
      lastDraw = 0;
    } else if (b == BTN_LEFT) {
      kalibrasiSensor();
      lastDraw = 0;
    }

    if (millis() - lastDraw >= 80) {
      lastDraw = millis();
      int32_t pos = kalibrasiValid ? readLinePosition() : POS_TENGAH;

      display.clearDisplay();
      gambarBingkaiUtama();

      // Header: Bendera + CHEETOBOT + Pill READY / NO CAL
      display.fillRect(4, 3, 3, 2, SSD1306_WHITE);
      display.fillRect(7, 5, 3, 2, SSD1306_WHITE);
      display.fillRect(10, 3, 3, 2, SSD1306_WHITE);
      display.setCursor(16, 2);
      display.print("CHEETOBOT");

      const char* badge = kalibrasiValid ? "READY" : "NO CAL";
      int bw = strlen(badge) * 6 + 6;
      display.drawRoundRect(124 - bw, 1, bw, 9, 2, SSD1306_WHITE);
      display.setCursor(127 - bw, 2);
      display.print(badge);
      display.drawFastHLine(2, 11, 124, SSD1306_WHITE);

      // Kolom Kiri: Visual lintasan melengkung + posisi robot
      display.drawLine(6, 33, 14, 21, SSD1306_WHITE);
      display.drawLine(14, 21, 22, 13, SSD1306_WHITE);
      display.drawLine(25, 33, 31, 21, SSD1306_WHITE);
      display.drawLine(31, 21, 36, 13, SSD1306_WHITE);
      int carOffset = ((int)pos - POS_TENGAH) / 2500;
      int carX = constrain(17 + carOffset, 10, 24);
      display.fillRoundRect(carX, 23, 8, 9, 2, SSD1306_WHITE);
      display.fillRect(carX + 2, 25, 4, 3, SSD1306_BLACK);

      // Kolom Tengah: SPEED + angka besar + bar segmen
      display.setCursor(49, 13);
      display.print("SPEED");
      char spdBuf[6];
      snprintf(spdBuf, sizeof(spdBuf), "%d", baseSpeed);
      display.setTextSize(2);
      int sw = strlen(spdBuf) * 12;
      display.setCursor(42 + (44 - sw) / 2, 21);
      display.print(spdBuf);
      display.setTextSize(1);
      gambarBarSegmen(42, 36, 44, 5, baseSpeed * 100 / 255);

      // Kolom Kanan: Kotak IDX & Tegangan Baterai
      display.drawRoundRect(90, 13, 34, 13, 2, SSD1306_WHITE);
      display.setCursor(93, 15);
      if (aktifIdx > 0) display.printf("IDX:%d", aktifIdx);
      else              display.print("IDX:-");

      display.drawRoundRect(90, 28, 34, 13, 2, SSD1306_WHITE);
      display.setCursor(93, 30);
      display.printf("%.1fV", teganganBaterai);

      // Kotak Pembacaan 16 Sensor Biner + Indikator Posisi Garis
      display.drawRoundRect(3, 42, 122, 11, 2, SSD1306_WHITE);
      char bitStr[17];
      for (uint8_t i = 0; i < NUM_SENSOR; i++) {
        bitStr[i] = (kalibrasiValid && normVal[i] > ambangAktif) ? '1' : '0';
      }
      bitStr[16] = '\0';
      display.setCursor(6, 44);
      display.print("S:");
      display.print(bitStr);

      // Baris Tombol Aksi Cepat di Footer: [MENU] [> RUN] [CAL]
      display.drawRoundRect(4, 54, 36, 9, 2, SSD1306_WHITE);
      display.setCursor(10, 55);
      display.print("MENU");

      display.fillRoundRect(44, 54, 40, 9, 2, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
      display.setCursor(49, 55);
      display.print("> RUN");
      display.setTextColor(SSD1306_WHITE);

      display.drawRoundRect(88, 54, 36, 9, 2, SSD1306_WHITE);
      display.setCursor(97, 55);
      display.print("CAL");

      display.display();
    }
    delay(2);
  }
}

// ===================== MENU DAFTAR =====================
int listMenu(const char* judul, const char* const* item, uint8_t n, uint8_t& kursor) {
  const uint8_t visibleRows = 4;
  uint8_t top = 0;
  bool redraw = true;
  uint32_t lastDraw = 0;
  clearButtonEvents();

  while (true) {
    updateInput();
    int8_t b = getButton();
    if (b == BTN_UP)        { kursor = kursor ? kursor - 1 : n - 1; redraw = true; }
    else if (b == BTN_DOWN) { kursor = (kursor + 1) % n;            redraw = true; }
    else if (b == BTN_OK)   return kursor;
    else if (b == BTN_BACK) return -1;

    if (kursor < top) top = kursor;
    if (kursor >= top + visibleRows) top = kursor - visibleRows + 1;

    if (redraw || millis() - lastDraw > 400) {
      redraw = false;
      lastDraw = millis();
      display.clearDisplay();
      gambarJudul(judul, true);
      for (uint8_t r = 0; r < visibleRows && top + r < n; r++) {
        gambarBaris(r, (top + r) == kursor, item[top + r], nullptr);
      }
      gambarScrollbar(n, top);
      gambarFooter("UP/DN  OK=PILIH  BACK");
      display.display();
    }
    delay(2);
  }
}

// ===================== EDITOR PARAMETER =====================
const char* const OPSI_ONOFF[]  = {"OFF", "ON"};
const char* const OPSI_GARIS[]  = {"PUTIH", "HITAM"};
const char* const OPSI_FINISH[] = {"OFF", "HITAM", "PUTIH", "KEDUA"};

Param paramPID[] = {
  {"Kp", P_FLOAT, &kp, 0, 200, 0.5f,  nullptr, nullptr},
  {"Ki", P_FLOAT, &ki, 0, 50,  0.05f, nullptr, nullptr},
  {"Kd", P_FLOAT, &kd, 0, 100, 0.1f,  nullptr, nullptr},
};

Param paramSpeed[] = {
  {"Speed Lurus",     P_INT, &baseSpeed,  0,    255, 5, nullptr, nullptr},
  {"Reduksi Belok %", P_INT, &slowBelok,  0,     80, 5, nullptr, "OFF"},
  {"Speed Maks",      P_INT, &maxSpeed,   0,    255, 5, nullptr, nullptr},
  {"Speed Min",       P_INT, &minSpeed, -255,   255, 5, nullptr, nullptr},
  {"Turbo Lurus",     P_INT, &turbo,      0,    100, 5, nullptr, "OFF"},
  {"Speed Putar",     P_INT, &speedPutar, 0,    255, 5, nullptr, nullptr},
  {"Gain Kiri (%)",   P_INT, &gainKiri,  50,    120, 1, nullptr, nullptr},
  {"Gain Kanan (%)",  P_INT, &gainKanan, 50,    120, 1, nullptr, nullptr},
};

Param paramSensor[] = {
  {"Warna Garis",  P_ENUM, &lineHitam,   0,   1,   1,  OPSI_GARIS, nullptr},
  {"Ambang Garis", P_INT,  &ambangGaris, 100, 800, 25, nullptr,    nullptr},
  {"Ambang Noise", P_INT,  &ambangNoise, 0,   200, 10, nullptr,    nullptr},
  {"Ambang Aktif", P_INT,  &ambangAktif, 200, 800, 25, nullptr,    nullptr},
};

Param paramLintasan[] = {
  {"Tahan Lurus ms",  P_INT,  &tahanLurus,      0, 1000, 50, nullptr,    "OFF"},
  {"Lurus Perempat.", P_INT,  &lurusPerempatan, 0, 500,  25, nullptr,    "OFF"},
  {"Stop Garis Ke-",  P_INT,  &stopGaris,       0, 9,    1,  nullptr,    "OFF"},
  {"Jarak Stop ms",   P_INT,  &jarakStop,       0, 1000, 50, nullptr,    nullptr},
  {"Belok Siku",      P_ENUM, &belokSiku,       0, 1,    1,  OPSI_ONOFF, nullptr},
};

Param paramFinish[] = {
  {"Stop di Warna",  P_ENUM, &finishMode,   0, 3,     1,   OPSI_FINISH, nullptr},
  {"Durasi (ms)",    P_INT,  &finishDurasi, 0, 1000,  25,  nullptr,     nullptr},
  {"Mulai Cek (ms)", P_INT,  &finishAktif,  0, 10000, 250, nullptr,     nullptr},
};

Param paramUmum[] = {
  {"Tunda Start (s)", P_INT,  &startDelay,  0, 10,   1,   nullptr,    nullptr},
  {"Timeout Hilang",  P_INT,  &lostTimeout, 0, 5000, 250, nullptr,    "OFF"},
  {"Cek Baterai",     P_ENUM, &cekBaterai,  0, 1,    1,   OPSI_ONOFF, nullptr},
  {"Debug Serial",    P_ENUM, &debugSerial, 0, 1,    1,   OPSI_ONOFF, nullptr},
};

void formatNilai(const Param& p, char* buf, size_t n) {
  switch (p.tipe) {
    case P_INT: {
      int v = *(int*)p.ptr;
      if (v == 0 && p.nolTeks) snprintf(buf, n, "%s", p.nolTeks);
      else snprintf(buf, n, "%d", v);
      break;
    }
    case P_FLOAT:
      snprintf(buf, n, "%.2f", *(float*)p.ptr);
      break;
    case P_ENUM:
      snprintf(buf, n, "%s", p.opsi[*(int*)p.ptr]);
      break;
  }
}

void ubahParam(const Param& p, int arah) {
  int mult = (btnRepeatCount < 6) ? 1 : (btnRepeatCount < 16 ? 5 : 10);

  if (p.tipe == P_ENUM) {
    int* v = (int*)p.ptr;
    int n = (int)p.vmax + 1;
    *v = (*v + arah + n) % n;
  } else if (p.tipe == P_INT) {
    int* v = (int*)p.ptr;
    int nv = *v + arah * mult * (int)p.step;
    *v = constrain(nv, (int)p.vmin, (int)p.vmax);
  } else {
    float* v = (float*)p.ptr;
    float nv = *v + arah * mult * p.step;
    nv = constrain(nv, p.vmin, p.vmax);
    *v = roundf(nv * 100.0f) / 100.0f;
  }
}

bool editParams(const char* dasar, Param* p, uint8_t n, bool simpanAktif = true) {
  const uint8_t visibleRows = 4;
  uint8_t cur = 0, top = 0;
  bool changed = false, redraw = true;
  uint32_t lastDraw = 0;
  clearButtonEvents();

  while (true) {
    updateInput();
    int8_t b = getButton();
    if (b == BTN_UP)         { cur = cur ? cur - 1 : n - 1; redraw = true; }
    else if (b == BTN_DOWN)  { cur = (cur + 1) % n;         redraw = true; }
    else if (b == BTN_LEFT)  { ubahParam(p[cur], -1); changed = true; redraw = true; }
    else if (b == BTN_RIGHT) { ubahParam(p[cur], +1); changed = true; redraw = true; }
    else if (b == BTN_OK || b == BTN_BACK) break;

    if (cur < top) top = cur;
    if (cur >= top + visibleRows) top = cur - visibleRows + 1;

    if (redraw || millis() - lastDraw > 400) {
      redraw = false;
      lastDraw = millis();
      display.clearDisplay();
      gambarJudul(dasar, true);
      for (uint8_t r = 0; r < visibleRows && top + r < n; r++) {
        char buf[12];
        formatNilai(p[top + r], buf, sizeof(buf));
        gambarBaris(r, (top + r) == cur, p[top + r].label, buf);
      }
      gambarScrollbar(n, top);
      gambarFooter("UP/DN  < > UBAH  OK");
      display.display();
    }
    delay(2);
  }

  if (changed && simpanAktif) {
    saveSettings();
    profilBerubah = cekProfilBerubah();
    toast("Tersimpan!", nullptr, 600);
  }
  return changed;
}

// ===================== MENU INDEKS LOMBA =====================
static const char* ivLabel[32];
static char ivNilai[32][10];
static uint8_t ivN = 0;

void ivTambah(const char* label, const char* nilai) {
  if (ivN >= 32) return;
  ivLabel[ivN] = label;
  snprintf(ivNilai[ivN], sizeof(ivNilai[ivN]), "%s", nilai);
  ivN++;
}

void ivInt(const char* label, int v) {
  char b[12];
  snprintf(b, sizeof(b), "%d", v);
  ivTambah(label, b);
}

void ivFloat(const char* label, float v) {
  char b[12];
  snprintf(b, sizeof(b), "%.2f", v);
  ivTambah(label, b);
}

void lihatIsiIndeks(uint8_t idx) {
  Profil p;
  if (!bacaProfil(idx, p)) {
    toast("Indeks masih kosong", nullptr, 1000);
    return;
  }

  ivN = 0;
  ivFloat("Kp", p.kp); ivFloat("Ki", p.ki); ivFloat("Kd", p.kd);
  ivInt("Speed Lurus", p.baseSpeed); ivInt("Speed Maks", p.maxSpeed); ivInt("Speed Min", p.minSpeed);
  ivInt("Gain Kiri (%)", p.gainKiri); ivInt("Gain Kanan (%)", p.gainKanan);
  ivTambah("Warna Garis", p.lineHitam ? "HITAM" : "PUTIH");
  ivTambah("Cek Baterai", p.cekBaterai ? "ON" : "OFF");
  ivTambah("Debug Serial", p.debugSerial ? "ON" : "OFF");
  ivInt("Ambang Garis", p.ambangGaris); ivInt("Ambang Noise", p.ambangNoise); ivInt("Ambang Aktif", p.ambangAktif);
  ivTambah("Kalibrasi", p.punyaKal ? "ADA" : "TIDAK");
  ivInt("Reduksi Belok %", p.slowBelok); ivInt("Turbo Lurus", p.turbo);
  ivInt("Tahan Lurus ms", p.tahanLurus); ivInt("Lurus Perempat.", p.lurusPerempatan);
  ivInt("Stop Garis Ke-", p.stopGaris); ivInt("Jarak Stop ms", p.jarakStop);
  ivTambah("Belok Siku", p.belokSiku ? "ON" : "OFF");
  ivInt("Speed Putar", p.speedPutar);
  static const char* const namaFinish[] = {"OFF", "HITAM", "PUTIH", "KEDUA"};
  ivTambah("Finish Warna", namaFinish[constrain((int)p.finishMode, 0, 3)]);
  ivInt("Finish Durasi", p.finishDurasi); ivInt("Finish Mulai", p.finishAktif);
  ivInt("Tunda Start (s)", p.startDelay); ivInt("Timeout Hilang", p.lostTimeout);

  char judul[20];
  snprintf(judul, sizeof(judul), "ISI INDEKS %u", idx);
  const uint8_t visibleRows = 4;
  uint8_t cur = 0, top = 0;
  bool redraw = true;
  uint32_t lastDraw = 0;
  clearButtonEvents();

  while (true) {
    updateInput();
    int8_t b = getButton();
    if (b == BTN_UP)        { cur = cur ? cur - 1 : ivN - 1; redraw = true; }
    else if (b == BTN_DOWN) { cur = (cur + 1) % ivN;         redraw = true; }
    else if (b == BTN_OK || b == BTN_BACK) return;

    if (cur < top) top = cur;
    if (cur >= top + visibleRows) top = cur - visibleRows + 1;

    if (redraw || millis() - lastDraw > 400) {
      redraw = false;
      lastDraw = millis();
      display.clearDisplay();
      gambarJudul(judul, true);
      for (uint8_t r = 0; r < visibleRows && top + r < ivN; r++) {
        gambarBaris(r, (top + r) == cur, ivLabel[top + r], ivNilai[top + r]);
      }
      gambarScrollbar(ivN, top);
      gambarFooter("UP/DN LIHAT  OK/BACK");
      display.display();
    }
    delay(2);
  }
}

bool editParamSlot(uint8_t idx, const char* kategori, Param* params, uint8_t jumlah) {
  char judul[24];
  snprintf(judul, sizeof(judul), "IDX %u %s", idx, kategori);
  return editParams(judul, params, jumlah, false);
}

void ubahIsiIndeks(uint8_t idx) {
  Profil slot;
  if (!bacaProfil(idx, slot)) {
    toast("Indeks masih kosong", "Simpan dulu", 1000);
    return;
  }

  Profil settingAktif;
  isiProfil(settingAktif);
  int indeksAktifAwal = aktifIdx;
  bool profilBerubahAwal = profilBerubah;
  if (idx == indeksAktifAwal && profilBerubahAwal) salinSettingKeProfil(slot);
  terapkanProfil(slot, false, false);

  static const char* const kelompok[] = {
    "Setting PID", "Setting Speed", "Setting Sensor", "Setting Lintasan",
    "Setting Finish", "Setting Umum"
  };
  static uint8_t kursor = 0;
  bool adaPerubahan = false;
  char judul[24];
  snprintf(judul, sizeof(judul), "UBAH INDEKS %u", idx);

  while (true) {
    int p = listMenu(judul, kelompok, 6, kursor);
    if (p < 0) break;

    bool berubah = false;
    switch (p) {
      case 0: berubah = editParamSlot(idx, "PID",      paramPID,      3); break;
      case 1: berubah = editParamSlot(idx, "SPEED",    paramSpeed,    8); break;
      case 2: berubah = editParamSlot(idx, "SENSOR",   paramSensor,   4); break;
      case 3: berubah = editParamSlot(idx, "LINTASAN", paramLintasan, 5); break;
      case 4: berubah = editParamSlot(idx, "FINISH",   paramFinish,   3); break;
      case 5: berubah = editParamSlot(idx, "UMUM",     paramUmum,     4); break;
    }
    adaPerubahan = adaPerubahan || berubah;
  }

  if (adaPerubahan) {
    salinSettingKeProfil(slot);
    tulisProfil(idx, slot);
  }

  if (idx == indeksAktifAwal && adaPerubahan) {
    aktifIdx = idx;
    saveSettings();
    profilBerubah = false;
  } else {
    terapkanProfil(settingAktif, false, false);
    aktifIdx = indeksAktifAwal;
    profilBerubah = profilBerubahAwal;
  }

  if (adaPerubahan) toast("Parameter indeks", "tersimpan", 900);
}

bool aksiIndeks(uint8_t idx) {
  static const char* const item[] = {
    "Pakai indeks", "Simpan ke sini", "Ubah parameter", "Lihat isi", "Hapus indeks"
  };
  static uint8_t kursor = 0;
  char judul[16];
  snprintf(judul, sizeof(judul), "INDEKS %u", idx);
  kursor = 0;

  while (true) {
    int p = listMenu(judul, item, 5, kursor);
    if (p < 0) return false;

    Profil tmp;
    bool terisi = bacaProfil(idx, tmp);
    char t1[24], t2[24];

    if (p == 0) {
      if (!terisi) toast("Indeks masih kosong", nullptr, 1200);
      else if (pakaiIndeks(idx)) {
        snprintf(t1, sizeof(t1), "Indeks %u dipakai", idx);
        toast(t1, nullptr, 900);
        return true;
      }
    } else if (p == 1) {
      bool lanjut = true;
      if (terisi) {
        snprintf(t1, sizeof(t1), "Timpa indeks %u", idx);
        lanjut = konfirmasi(t1, "dengan setting ini?");
      }
      if (lanjut) {
        simpanKeIndeks(idx);
        snprintf(t1, sizeof(t1), "Tersimpan ke");
        snprintf(t2, sizeof(t2), "indeks %u", idx);
        toast(t1, t2, 1000);
      }
    } else if (p == 2) {
      ubahIsiIndeks(idx);
    } else if (p == 3) {
      lihatIsiIndeks(idx);
    } else if (p == 4) {
      if (!terisi) toast("Indeks masih kosong", nullptr, 1000);
      else {
        snprintf(t1, sizeof(t1), "Hapus indeks %u", idx);
        if (konfirmasi(t1, "dari flash?")) {
          hapusProfil(idx);
          if (aktifIdx == (int)idx) {
            aktifIdx = 0;
            profilBerubah = false;
            saveSettings();
          }
          toast("Indeks dihapus", nullptr, 900);
        }
      }
    }
  }
}

void menuSlotIndeks() {
  static uint8_t kursor = 0;
  static char label[MAX_INDEKS][24];
  const char* ptr[MAX_INDEKS];

  while (true) {
    for (uint8_t i = 0; i < MAX_INDEKS; i++) {
      Profil p;
      char tanda = (aktifIdx == i + 1) ? '*' : ' ';
      if (bacaProfil(i + 1, p)) snprintf(label[i], sizeof(label[i]), "%c%u Kp%.1f B%d", tanda, i + 1, p.kp, p.baseSpeed);
      else                      snprintf(label[i], sizeof(label[i]), "%c%u (kosong)", tanda, i + 1);
      ptr[i] = label[i];
    }

    char judul[24];
    judulIndeks(judul, sizeof(judul), "INDEKS");
    int p = listMenu(judul, ptr, MAX_INDEKS, kursor);
    if (p < 0) return;
    if (aksiIndeks(p + 1)) return;
  }
}

void menuSettingSensor() {
  static const char* const item[] = {
    "Parameter Sensor", "Kalibrasi Sensor", "Hapus Kalibrasi"
  };
  static uint8_t kursor = 0;
  while (true) {
    int p = listMenu("SETTING SENSOR", item, 3, kursor);
    if (p < 0) return;
    if (p == 0) editParams("PARAM SENSOR", paramSensor, 4);
    else if (p == 1) kalibrasiSensor();
    else if (konfirmasi("Hapus kalibrasi", "sensor di flash?")) {
      clearCalibration();
      profilBerubah = cekProfilBerubah();
      toast("Kalibrasi dihapus", nullptr, 1000);
    }
  }
}

void menuSettingUmum() {
  static const char* const item[] = {"Parameter Umum", "Reset Setting"};
  static uint8_t kursor = 0;
  while (true) {
    int p = listMenu("SETTING UMUM", item, 2, kursor);
    if (p < 0) return;
    if (p == 0) editParams("PARAM UMUM", paramUmum, 4);
    else if (konfirmasi("Reset setting aktif?", "Indeks tetap aman")) {
      setDefaults();
      saveSettings();
      profilBerubah = cekProfilBerubah();
      toast("Setting direset", nullptr, 1000);
    }
  }
}

void menuIndeks() {
  static const char* const item[] = {
    "Setting PID", "Setting Speed", "Setting Sensor", "Setting Lintasan",
    "Setting Finish", "Setting Umum", "Kelola Indeks Lomba"
  };
  static uint8_t kursor = 0;

  while (true) {
    int p = listMenu("INDEKS & SETTING", item, 7, kursor);
    if (p < 0) return;

    switch (p) {
      case 0: editParams("SETTING PID",    paramPID,      3); break;
      case 1: editParams("SETTING SPEED",  paramSpeed,    8); break;
      case 2: menuSettingSensor(); break;
      case 3: editParams("LINTASAN",       paramLintasan, 5); break;
      case 4: editParams("SETTING FINISH", paramFinish,   3); break;
      case 5: menuSettingUmum(); break;
      case 6: menuSlotIndeks(); break;
    }
  }
}

// ===================== WIZARD KALIBRASI TOMBOL =====================
void layarWizardTombol(const char* l1, const char* l2, uint16_t adc) {
  display.clearDisplay();
  gambarJudul("SETUP TOMBOL", true);
  teksTengah(l1, 16, 1);
  display.fillRoundRect(13, 26, 102, 22, 4, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  teksTengah(l2, 29, 2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(40, 52);
  display.printf("ADC %4u", adc);
  display.display();
}

void kalibrasiTombol() {
  btnValid = false;

  while (true) {
    uint32_t t0 = millis(), lastDraw = 0, sum = 0, n = 0;
    while (millis() - t0 < 1500) {
      uint16_t v = bacaAdcTombol();
      sum += v;
      n++;
      if (millis() - lastDraw > 100) {
        lastDraw = millis();
        layarWizardTombol("Lepas semua tombol", "JANGAN", v);
      }
      delay(5);
    }
    btnIdle = sum / n;

    for (uint8_t b = 0; b < NUM_BTN; b++) {
      uint32_t pressStart = 0, acc = 0, cnt = 0;
      lastDraw = 0;

      while (true) {
        uint16_t v = bacaAdcTombol();
        if (abs((int)v - (int)btnIdle) > BTN_LEARN_DELTA) {
          if (pressStart == 0) {
            pressStart = millis();
            acc = 0;
            cnt = 0;
          }
          if (millis() - pressStart > 150) {
            acc += v;
            cnt++;
          }
          if (millis() - pressStart > 550 && cnt > 0) break;
        } else {
          pressStart = 0;
        }
        if (millis() - lastDraw > 100) {
          lastDraw = millis();
          layarWizardTombol("Tekan & tahan tombol:", NAMA_TOMBOL[b], v);
        }
        delay(5);
      }
      btnAdc[b] = acc / cnt;

      uint32_t relStart = 0;
      while (true) {
        uint16_t v = bacaAdcTombol();
        if (abs((int)v - (int)btnIdle) < BTN_LEARN_DELTA / 2) {
          if (relStart == 0) relStart = millis();
          if (millis() - relStart > 300) break;
        } else {
          relStart = 0;
        }
        if (millis() - lastDraw > 100) {
          lastDraw = millis();
          layarWizardTombol("Lepas tombol", "OK!", v);
        }
        delay(5);
      }
    }

    if (gapTombolTerkecil() < BTN_GAP_MIN) {
      display.clearDisplay();
      gambarJudul("SETUP TOMBOL", true);
      teksTengah("Nilai ADC ada yang", 20, 1);
      teksTengah("terlalu dekat.", 30, 1);
      teksTengah("Ulangi dari awal...", 46, 1);
      display.display();
      delay(2500);
      continue;
    }
    break;
  }

  saveTombol();
  hitungToleransiTombol();
  btnValid = true;
  btnCand = BTN_NONE;
  btnStable = BTN_NONE;
  clearButtonEvents();
  toast("Tombol tersimpan!", nullptr, 1200);
}

// ===================== KALIBRASI SENSOR =====================
void calibrate() {
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    calMin[i] = 4095;
    calMax[i] = 0;
  }

  uint32_t t0 = millis(), lastDraw = 0;
  while (millis() - t0 < CAL_TIME_MS) {
    readRaw();
    for (uint8_t i = 0; i < NUM_SENSOR; i++) {
      if (rawVal[i] < calMin[i]) calMin[i] = rawVal[i];
      if (rawVal[i] > calMax[i]) calMax[i] = rawVal[i];
    }

    if (millis() - lastDraw >= 120) {
      lastDraw = millis();
      uint32_t el = millis() - t0;
      if (el > CAL_TIME_MS) el = CAL_TIME_MS;

      display.clearDisplay();
      gambarJudul("KALIBRASI SENSOR", true);
      teksTengah("Geser sensor di garis!", 15, 1);
      gambarBarSegmen(6, 26, 116, 10, (int)(el * 100 / CAL_TIME_MS));

      // Kotak status validasi 16 sensor secara live
      for (uint8_t i = 0; i < NUM_SENSOR; i++) {
        int x = 4 + (i % 8) * 15;
        int y = (i < 8) ? 40 : 48;
        if (sensorValid(i)) display.fillRect(x, y, 11, 5, SSD1306_WHITE);
        else                display.drawRect(x, y, 11, 5, SSD1306_WHITE);
      }

      char foot[24];
      snprintf(foot, sizeof(foot), "VALID:%u/16  %.1fs", jumlahSensorValid(), (CAL_TIME_MS - el) / 1000.0);
      gambarFooter(foot);
      display.display();
    }
  }

  printCalibration();
  saveCalibration();
  kalibrasiValid = (jumlahSensorValid() >= MIN_SENSOR_VALID);
}

void kalibrasiSensor() {
  clearButtonEvents();
  display.clearDisplay();
  gambarJudul("KALIBRASI SENSOR", true);
  display.setCursor(5, 16); display.print("Setelah OK, geser");
  display.setCursor(5, 26); display.print("sensor melintasi");
  display.setCursor(5, 36); display.print("garis & lantai (5s).");
  gambarFooter("OK=MULAI   BACK=BATAL");
  display.display();

  while (true) {
    updateInput();
    int8_t b = getButton();
    if (b == BTN_BACK) return;
    if (b == BTN_OK) break;
    delay(2);
  }

  calibrate();
  profilBerubah = cekProfilBerubah();

  uint8_t valid = jumlahSensorValid();
  display.clearDisplay();
  gambarJudul("HASIL KALIBRASI", true);
  display.setCursor(6, 16);
  display.printf("Sensor valid: %u/%u", valid, NUM_SENSOR);

  if (valid < NUM_SENSOR) {
    char lemah[24] = "";
    int len = 0;
    for (uint8_t i = 0; i < NUM_SENSOR && len < 14; i++) {
      if (!sensorValid(i)) len += snprintf(lemah + len, sizeof(lemah) - len, "%u ", i);
    }
    display.setCursor(6, 27);
    display.print("Lemah: ");
    display.print(lemah);
  }

  display.setCursor(6, 39);
  display.print(kalibrasiValid ? "Tersimpan di flash." : "GAGAL, ulangi!");
  gambarFooter("TEKAN TOMBOL LANJUT");
  display.display();

  tungguLepas();
  while (getButton() == BTN_NONE) {
    updateInput();
    delay(2);
  }
}

// ===================== LIHAT SENSOR (16 CHANNEL BAR GRAPH) =====================
void lihatSensor() {
  bool raw = false;
  uint32_t lastDraw = 0;
  clearButtonEvents();

  while (true) {
    updateInput();
    int8_t b = getButton();
    if (b == BTN_BACK) return;
    if (b == BTN_LEFT || b == BTN_RIGHT || b == BTN_OK) raw = !raw;

    if (millis() - lastDraw >= 50) {
      lastDraw = millis();
      int32_t pos = readLinePosition();

      display.clearDisplay();
      gambarJudul(raw ? "SENSOR RAW" : "LIHAT SENSOR", true);

      for (uint8_t i = 0; i < NUM_SENSOR; i++) {
        int x = i * 7 + 8;
        int h = raw ? ((int)rawVal[i] * 22 / 4095) : ((int)normVal[i] * 22 / 1000);
        if (h > 22) h = 22;
        display.drawRect(x, 14, 5, 23, SSD1306_WHITE);
        if (h > 0) display.fillRect(x, 37 - h, 5, h, SSD1306_WHITE);
      }
      display.drawFastVLine(63, 13, 25, SSD1306_WHITE);
      display.setCursor(6, 42);
      display.printf("POS:%5ld ERR:%+4.1f", (long)pos, (pos - POS_TENGAH) / 1000.0f);
      gambarFooter("OK=MODE         BACK");
      display.display();
    }
    delay(1);
  }
}

// ===================== LAYAR BATERAI =====================
void layarBaterai() {
  uint32_t lastDraw = 0;
  clearButtonEvents();

  while (true) {
    updateInput();
    if (getButton() == BTN_BACK) return;

    if (millis() - lastDraw >= 200) {
      lastDraw = millis();
      int persen = persenBaterai(teganganBaterai);

      display.clearDisplay();
      gambarJudul("BATTERY", false);

      // Ikon baterai vertikal besar di sebelah kiri
      display.fillRect(14, 15, 10, 3, SSD1306_WHITE);
      display.drawRoundRect(8, 18, 22, 33, 3, SSD1306_WHITE);
      int bars = (persen + 12) / 25;
      for (int i = 0; i < bars && i < 4; i++) {
        display.fillRect(11, 43 - i * 7, 16, 5, SSD1306_WHITE);
      }

      // Detail tegangan, persen & status di kanan
      display.setCursor(38, 19);
      display.printf("VOLTAGE: %.2f V", teganganBaterai);
      display.setCursor(38, 30);
      display.printf("PERCENT: %d %%", persen);
      display.setCursor(38, 41);
      display.print(teganganBaterai < BATT_MIN_START_V ? "STATUS : LOW" : "STATUS : NORMAL");

      gambarFooter("BACK = KEMBALI");
      display.display();
    }
    delay(2);
  }
}

// ===================== SYSTEM INFO =====================
void layarSystemInfo() {
  clearButtonEvents();
  while (true) {
    updateInput();
    if (getButton() == BTN_BACK || getButton() == BTN_OK) return;

    display.clearDisplay();
    gambarJudul("SYSTEM INFO", true);

    // Ikon chip IC di kiri
    display.drawRoundRect(8, 16, 22, 22, 2, SSD1306_WHITE);
    for (int i = 0; i < 4; i++) {
      display.drawFastHLine(4, 19 + i * 5, 4, SSD1306_WHITE);
      display.drawFastHLine(30, 19 + i * 5, 4, SSD1306_WHITE);
    }
    display.setCursor(5, 42);
    display.print("ESP32");
    display.drawFastVLine(39, 14, 38, SSD1306_WHITE);

    // Spesifikasi sistem di kanan
    display.setCursor(44, 16); display.print("MCU : ESP32");
    display.setCursor(44, 25); display.print("OLED: SSD1306");
    display.setCursor(44, 34); display.printf("CAL : %s", kalibrasiValid ? "VALID (16)" : "BELUM");
    display.setCursor(44, 43);
    if (aktifIdx > 0) display.printf("IDX : #%d READY", aktifIdx);
    else              display.print("IDX : DEFAULT");

    gambarFooter("OK / BACK = KEMBALI");
    display.display();
    delay(50);
  }
}

// ===================== TES MOTOR =====================
void tesMotor() {
  int8_t lastState = -2;
  uint32_t lastDraw = 0;
  clearButtonEvents();

  while (true) {
    updateInput();
    if (getButton() == BTN_BACK) break;

    int L = 0, R = 0;
    int sp = baseSpeed;
    switch (btnStable) {
      case BTN_UP:    L =  sp; R =  sp; break;
      case BTN_DOWN:  L = -sp; R = -sp; break;
      case BTN_LEFT:  L = -sp; R =  sp; break;
      case BTN_RIGHT: L =  sp; R = -sp; break;
      default: break;
    }
    setMotorGain(L, R);

    if (btnStable != lastState || millis() - lastDraw > 400) {
      lastState = btnStable;
      lastDraw = millis();
      display.clearDisplay();
      gambarJudul("TES MOTOR", true);
      display.drawRoundRect(5, 16, 56, 33, 4, SSD1306_WHITE);
      display.drawRoundRect(67, 16, 56, 33, 4, SSD1306_WHITE);
      display.setCursor(21, 19); display.print("KIRI");
      display.setCursor(80, 19); display.print("KANAN");
      display.drawFastHLine(10, 29, 46, SSD1306_WHITE);
      display.drawFastHLine(72, 29, 46, SSD1306_WHITE);
      display.setTextSize(2);
      display.setCursor(13, 32); display.printf("%d", L);
      display.setCursor(75, 32); display.printf("%d", R);
      display.setTextSize(1);
      gambarFooter("TAHAN=TES  BK=KELUAR");
      display.display();
    }
    delay(2);
  }
  stopMotor();
}

// ===================== MENU ALAT =====================
void menuAlat() {
  static const char* const item[] = {"Kalibrasi Tombol", "System Info"};
  static uint8_t kursor = 0;

  while (true) {
    int p = listMenu("ALAT", item, 2, kursor);
    if (p < 0) return;
    if (p == 0) kalibrasiTombol();
    else if (p == 1) layarSystemInfo();
  }
}

// ===================== TAMPILAN SAAT BERJALAN (DUAL SPEED L & R) =====================
void gambarTampilanBerjalan(int32_t pos, float err, int kiri, int kanan, uint32_t elapsedMs) {
  display.clearDisplay();
  gambarBingkaiUtama();

  // Header: Bendera + RUNNING + Timer
  display.fillRect(4, 3, 3, 2, SSD1306_WHITE);
  display.fillRect(7, 5, 3, 2, SSD1306_WHITE);
  display.fillRect(10, 3, 3, 2, SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(16, 2);
  display.print("RUNNING");
  display.setCursor(74, 2);
  display.printf("%02lu:%04.1f", (elapsedMs / 60000UL), ((elapsedMs % 60000UL) / 1000.0f));
  display.drawFastHLine(2, 11, 124, SSD1306_WHITE);

  // Panel Kiri (x = 2..34): Animasi lintasan & posisi robot
  display.drawLine(6, 44, 13, 28, SSD1306_WHITE);
  display.drawLine(13, 28, 20, 14, SSD1306_WHITE);
  display.drawLine(23, 44, 28, 28, SSD1306_WHITE);
  display.drawLine(28, 28, 33, 14, SSD1306_WHITE);
  int carX = constrain(15 + ((int)pos - POS_TENGAH) / 2500, 9, 22);
  display.fillRoundRect(carX, 28, 7, 9, 2, SSD1306_WHITE);

  // Panel Tengah (x = 36..95): Kecepatan Motor Kiri (L) & Kanan (R)
  display.drawFastVLine(35, 12, 35, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(38, 17);
  display.print("L");
  display.setTextSize(2);
  display.setCursor(47, 14);
  display.printf("%4d", kiri);

  display.setTextSize(1);
  display.setCursor(38, 34);
  display.print("R");
  display.setTextSize(2);
  display.setCursor(47, 31);
  display.printf("%4d", kanan);
  display.setTextSize(1);

  // Panel Kanan (x = 97..125): Error PID + Indikator geser garis
  display.drawFastVLine(96, 12, 35, SSD1306_WHITE);
  display.setCursor(102, 15);
  display.print("ERR");
  display.setCursor(98, 27);
  display.printf("%+4.1f", err);
  display.drawFastHLine(99, 41, 25, SSD1306_WHITE);
  display.drawFastVLine(111, 39, 5, SSD1306_WHITE);
  int errDot = constrain(111 + (int)(err * 1.6f), 99, 123);
  display.fillRect(errDot - 1, 39, 3, 5, SSD1306_WHITE);

  // Baris Bawah: Pembacaan 16 sensor biner + Slot indeks aktif
  display.drawRoundRect(2, 48, 100, 13, 2, SSD1306_WHITE);
  char bitStr[17];
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    bitStr[i] = (normVal[i] > ambangAktif) ? '1' : '0';
  }
  bitStr[16] = '\0';
  display.setCursor(4, 51);
  display.print(bitStr);

  display.drawRoundRect(103, 48, 23, 13, 2, SSD1306_WHITE);
  display.setCursor(105, 51);
  if (aktifIdx > 0) display.printf("#%d", aktifIdx);
  else              display.print("#0");

  display.display();
}
// ===================== MODE JALAN (PID + FITUR LINTASAN) =====================
void jalankanRobot() {
  char judul[24];

  if (!kalibrasiValid) {
    toast("Kalibrasi sensor", "dulu sebelum START", 1800);
    return;
  }
  if (cekBaterai && teganganBaterai < BATT_MIN_START_V) {
    char b[24];
    snprintf(b, sizeof(b), "Baterai %.1f V", teganganBaterai);
    toast(b, "terlalu rendah!", 2000);
    return;
  }

  // Hitung mundur start
  judulIndeks(judul, sizeof(judul), "SIAP");
  for (int s = startDelay; s > 0; s--) {
    char b[4];
    snprintf(b, sizeof(b), "%d", s);
    display.clearDisplay();
    gambarJudul(judul, true);
    display.drawRoundRect(37, 15, 54, 37, 5, SSD1306_WHITE);
    teksTengah(b, 19, 4);
    gambarFooter("TEKAN TOMBOL = BATAL");
    display.display();

    clearButtonEvents();
    uint32_t t0 = millis();
    while (millis() - t0 < 1000) {
      updateInput();
      if (getButton() != BTN_NONE) {
        toast("Dibatalkan", nullptr, 700);
        return;
      }
      delay(2);
    }
  }

  uint8_t lebarMin = jumlahSensorValid() * 3 / 4;
  if (lebarMin < 8) lebarMin = 8;

  float integral = 0;
  float derivFiltered = 0;
  int32_t pos0 = readLinePosition();
  float lastErr = (pos0 - POS_TENGAH) / 1000.0f;
  uint32_t lastRunDisplay = millis();
  gambarTampilanBerjalan(pos0, lastErr, 0, 0, 0);
  uint32_t tStart = millis();
  uint32_t tPrev = micros();
  uint32_t lostSince = 0, lowSince = 0, lastDbg = 0;

  uint8_t jumlahValid = jumlahSensorValid();
  bool finishArmed = false, finishHitam = false;
  uint32_t finishSejak = 0;

  bool lebarSudah = (sensorAktif >= lebarMin);
  uint32_t lebarSejak = 0, lebarOff = 0;
  int garisKe = 0;
  bool stopArmed = false;
  uint32_t stopAt = 0, lurusSampai = 0, lurusSejak = 0;
  bool tadiPaksa = false;

  int8_t putar = 0;
  uint32_t putarMulai = 0, sikuBoleh = 0;

  char alasanBuf[24];
  const char* alasan = "Dihentikan (tombol)";

  clearButtonEvents();

  while (true) {
    buttonsUpdate();
    if (getButton() != BTN_NONE) break;
    batteryUpdate();

    int32_t pos = readLinePosition();
    uint32_t nowMs = millis();
    uint32_t nowU = micros();
    float dt = (nowU - tPrev) / 1000000.0f;
    tPrev = nowU;
    if (dt < 0.0005f) dt = 0.0005f;
    if (dt > 0.05f) dt = 0.05f;

    bool lebar = (sensorAktif >= lebarMin);
    if (lebar) {
      lebarOff = 0;
      if (lebarSejak == 0) lebarSejak = nowMs;
      if (!lebarSudah && nowMs - lebarSejak >= LEBAR_STABIL_MS) {
        lebarSudah = true;
        garisKe++;
        if (lurusPerempatan > 0) lurusSampai = nowMs + lurusPerempatan;
        if (stopGaris > 0 && garisKe >= stopGaris && !stopArmed) {
          stopArmed = true;
          stopAt = nowMs + jarakStop;
        }
      }
    } else {
      lebarSejak = 0;
      if (lebarSudah) {
        if (lebarOff == 0) lebarOff = nowMs;
        else if (nowMs - lebarOff > LEBAR_LEPAS_MS) {
          lebarSudah = false;
          lebarOff = 0;
        }
      }
    }

    bool finishTahan = false;
    if (finishMode > 0) {
      bool semuaGaris  = (sensorAktif + FINISH_TOLERANSI >= jumlahValid);
      bool semuaLantai = !garisTerdeteksi;
      bool kHitam = lineHitam ? semuaGaris  : semuaLantai;
      bool kPutih = lineHitam ? semuaLantai : semuaGaris;
      bool kFinish = ((finishMode == 1 || finishMode == 3) && kHitam) ||
                     ((finishMode == 2 || finishMode == 3) && kPutih);

      if (!finishArmed) {
        if (nowMs - tStart >= (uint32_t)finishAktif && !kFinish) finishArmed = true;
      } else if (kFinish) {
        finishTahan = true;
        if (finishSejak == 0) {
          finishSejak = nowMs;
          finishHitam = kHitam;
        }
        if (nowMs - finishSejak >= (uint32_t)finishDurasi) {
          alasan = finishHitam ? "Finish: semua hitam" : "Finish: semua putih";
          break;
        }
      } else {
        finishSejak = 0;
      }
    }

    if (stopArmed && (int32_t)(nowMs - stopAt) >= 0) {
      snprintf(alasanBuf, sizeof(alasanBuf), "Selesai: garis ke-%d", garisKe);
      alasan = alasanBuf;
      break;
    }

    bool lurusPaksa = ((int32_t)(lurusSampai - nowMs) > 0) || stopArmed || finishTahan;

    if (belokSiku && putar == 0 && !lurusPaksa && !lebar && garisTerdeteksi && (int32_t)(nowMs - sikuBoleh) >= 0) {
      if (aktifKanan >= SIKU_MIN_SENSOR && aktifKiri <= SIKU_LAWAN_MAKS) {
        putar = +1;
        putarMulai = nowMs + SIKU_MAJU_MS;
      } else if (aktifKiri >= SIKU_MIN_SENSOR && aktifKanan <= SIKU_LAWAN_MAKS) {
        putar = -1;
        putarMulai = nowMs + SIKU_MAJU_MS;
      }
    }

    if (putar != 0) {
      if ((int32_t)(nowMs - putarMulai) < 0) {
        setMotorGain(baseSpeed, baseSpeed);
      } else {
        if (putar > 0) setMotorGain(speedPutar, -speedPutar);
        else           setMotorGain(-speedPutar, speedPutar);

        uint32_t lama = nowMs - putarMulai;
        bool selesai = (lama > SIKU_MIN_MS) && garisTerdeteksi && (sensorAktif <= 4) &&
                       (absl(pos - POS_TENGAH) < 1500);
        if (selesai || lama > SIKU_MAKS_MS) {
          putar = 0;
          sikuBoleh = nowMs + SIKU_JEDA_MS;
          integral = 0;
          derivFiltered = 0;
          lastErr = (pos - POS_TENGAH) / 1000.0f;
          tadiPaksa = true;
        }
      }
      continue;
    }

    bool tahan = false;
    if (!garisTerdeteksi) {
      if (lostSince == 0) lostSince = nowMs;
      if (tahanLurus > 0 && nowMs - lostSince < (uint32_t)tahanLurus) tahan = true;
    } else {
      lostSince = 0;
    }

    float err = (pos - POS_TENGAH) / 1000.0f;
    bool paksa = lurusPaksa || tahan;
    if (paksa) {
      err = 0;
      integral = 0;
      derivFiltered = 0;
    } else if (garisTerdeteksi) {
      integral += err * dt;
      if (ki > 0.0001f) {
        float lim = 100.0f / ki;
        integral = constrain(integral, -lim, lim);
      }
    } else {
      integral = 0;
    }

    float deriv = 0;
    if (!paksa && garisTerdeteksi && !tadiPaksa) {
      float derivRaw = (err - lastErr) / dt;
      derivFiltered += DERIV_FILTER_ALPHA * (derivRaw - derivFiltered);
      deriv = derivFiltered;
    } else {
      derivFiltered = 0;
    }
    tadiPaksa = paksa || !garisTerdeteksi;
    lastErr = err;

    float out = kp * err + ki * integral + kd * deriv;

    float aerr = fabsf(err);
    float spd = baseSpeed;
    if (slowBelok > 0) {
      float fPos = aerr / SLOW_ERR_PENUH;
      float fArah = fabsf(derivFiltered) / SLOW_DERIV_PENUH;
      float f = (fPos > fArah) ? fPos : fArah;
      if (f > 1.0f) f = 1.0f;
      spd = baseSpeed * (1.0f - (slowBelok / 100.0f) * f);
    }
    if (turbo > 0) {
      if (garisTerdeteksi && aerr < TURBO_ERR_MAKS) {
        if (lurusSejak == 0) lurusSejak = nowMs;
        if (nowMs - lurusSejak >= TURBO_WAKTU_MS) spd += turbo;
      } else {
        lurusSejak = 0;
      }
    }

    int kiri  = constrain((int)(spd + out), minSpeed, maxSpeed);
    int kanan = constrain((int)(spd - out), minSpeed, maxSpeed);
    setMotorGain(kiri, kanan);

    if (nowMs - lastRunDisplay >= 250) {
      lastRunDisplay = nowMs;
      gambarTampilanBerjalan(pos, err, kiri, kanan, nowMs - tStart); // <-- HASIL PERUBAHAN
    }

    if (!garisTerdeteksi && !lurusPaksa && lostTimeout > 0 && nowMs - lostSince > (uint32_t)lostTimeout) {
      alasan = "Garis hilang";
      break;
    }

    if (cekBaterai && teganganBaterai > 1.0f && teganganBaterai < BATT_CUTOFF_V) {
      if (lowSince == 0) lowSince = nowMs;
      else if (nowMs - lowSince > 1000) {
        alasan = "Baterai habis";
        break;
      }
    } else {
      lowSince = 0;
    }

    if (debugSerial && nowMs - lastDbg >= 50) {
      lastDbg = nowMs;
      Serial.printf("err:%.2f,L:%d,R:%d\n", err, kiri, kanan);
    }
  }

  stopMotor();
  float detik = (millis() - tStart) / 1000.0f;

  // Ringkasan Berhenti
  tungguLepas();
  judulIndeks(judul, sizeof(judul), "BERHENTI");
  display.clearDisplay();
  gambarJudul(judul, true);
  display.setCursor(6, 15); display.print(alasan);
  display.setCursor(6, 26); display.printf("Waktu: %.1f s", detik);
  display.setCursor(6, 37); display.printf("Garis: %d | Bat: %.1fV", garisKe, teganganBaterai);
  gambarFooter("TEKAN TOMBOL = MENU");
  display.display();

  while (getButton() == BTN_NONE) {
    updateInput();
    delay(2);
  }
}

// ===================== SETUP & LOOP =====================
const char* const MENU_UTAMA[] = {
  "START", "Indeks & Setting", "Lihat Sensor", "Baterai", "Tes Motor", "Alat"
};
const uint8_t JUMLAH_MENU = sizeof(MENU_UTAMA) / sizeof(MENU_UTAMA[0]);

void setup() {
  Serial.begin(115200);

  ledcAttach(M1_FI, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(M1_BI, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(M2_FI, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(M2_BI, PWM_FREQ, PWM_RESOLUTION);
  stopMotor();

  analogReadResolution(12);
  analogSetPinAttenuation(BATTERY_PIN, ADC_11db);
  analogSetPinAttenuation(BTN_PIN, ADC_11db);
  pinMode(BTN_PIN, INPUT);

  for (uint8_t i = 0; i < 4; i++) {
    pinMode(SELECT_PINS[i], OUTPUT);
    digitalWrite(SELECT_PINS[i], LOW);
  }
  pinMode(PIN_EN, OUTPUT);
  muxEnable(true);

  pinMode(PIN_SIG, INPUT);
  analogSetPinAttenuation(PIN_SIG, ADC_ATTEN);

  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED tidak terdeteksi!");
    while (1) delay(100);
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  loadSettings();
  bool kalOk = loadCalibration();
  kalibrasiValid = kalOk && (jumlahSensorValid() >= MIN_SENSOR_VALID);
  btnValid = loadTombol();

  if (aktifIdx > 0) {
    Profil t;
    if (!bacaProfil(aktifIdx, t)) aktifIdx = 0;
  }
  profilBerubah = cekProfilBerubah();

  uint32_t t0 = millis();
  while (millis() - t0 < WAKTU_AVERAGE_MS + 20) {
    batteryUpdate();
    delayMicroseconds(500);
  }

  // 1. Tampilan Startup
  tampilStartup();

  // Wizard tombol otomatis jika belum terkalibrasi
  if (!btnValid) {
    display.clearDisplay();
    gambarJudul("TOMBOL", true);
    teksTengah("Tombol belum diatur", 18, 1);
    teksTengah("Ikuti petunjuk di", 34, 1);
    teksTengah("layar berikutnya", 44, 1);
    display.display();
    delay(2200);
    kalibrasiTombol();
  }

  // 2. Masuk ke Dashboard Utama sebelum menu
  layarDashboard();
}

void loop() {
  static uint8_t kursor = 0;
  char judul[24];
  judulIndeks(judul, sizeof(judul), "MENU UTAMA");
  int p = listMenu(judul, MENU_UTAMA, JUMLAH_MENU, kursor);

  if (p < 0) {
    // Tekan BACK dari Menu Utama kembali ke Dashboard Utama
    layarDashboard();
    return;
  }

  switch (p) {
    case 0: jalankanRobot(); break;
    case 1: menuIndeks();    break;
    case 2: lihatSensor();   break;
    case 3: layarBaterai();  break;
    case 4: tesMotor();      break;
    case 5: menuAlat();      break;
    default: break;
  }
}