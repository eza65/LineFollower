/*
  =====================================================================
  CHEETOBOT - LINE FOLLOWER 16 SENSOR + DASHBOARD & MENU OLED  (UI v2)
  Target: ESP32 (Arduino-ESP32 Core 3.x)
  Library: Adafruit GFX, Adafruit SSD1306, Wire, Preferences
  ---------------------------------------------------------------------
  Perubahan v2 (logika PID / profil / kalibrasi TIDAK diubah):
   - UI OLED baru: header terbalik + ikon, menu utama model karusel ikon,
     baris menu berikon, editor dengan slider nilai, footer petunjuk tombol
   - Layar saat lari bisa dihemat (Setting Umum > Perangkat > Layar Lari)
   - Wi-Fi/OTA bisa dimatikan dari menu (Perangkat > Wi-Fi OTA)
   - Rekor waktu terbaik per indeks (tersimpan di flash)
   - Hingga 20 checkpoint dengan pola sensor dan indeks profil per checkpoint
   - Indeks profil boleh dipakai berulang pada checkpoint mana pun
   - Perbaikan kecil: tombol OK di System Info, label yang terpotong
  =====================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include "RobotTypes.h"

// Isi dengan jaringan Wi-Fi yang sama dengan komputer untuk unggah OTA.
// Jangan kirim SSID/kata sandi pribadi ke chat; ubah langsung di sketch ini.
const char* const WIFI_SSID = "Cheetobot";
const char* const WIFI_PASSWORD = "cheetobot";
const char* const OTA_HOSTNAME = "CHEETOBOT";
const char* const OTA_PASSWORD = "170709";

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

// Versi 4 dibaca untuk migrasi agar indeks lama tetap bisa digunakan.
struct ProfilV4 {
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
  int16_t  warnaStart, modeBitSensor;
  int16_t  speedLurusKiri, speedLurusKanan;
  int16_t  speedBelokKiriKiri, speedBelokKiriKanan;
  int16_t  speedBelokKananKiri, speedBelokKananKanan;
  uint16_t polaLurus, polaBelokKiri, polaBelokKanan;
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
#define MAX_CHECKPOINT     20

#define MAX_INDEKS         10
#define PROFIL_MAGIC       0xA5
#define PROFIL_VERSI       5
#define SETTINGS_VERSION   2
#define CP_CONFIG_MAGIC    0xC7
#define CP_CONFIG_VERSION  2

enum ModePolaCheckpoint : uint8_t { CP_SENSOR_INDIVIDUAL = 0, CP_SENSOR_RANGE = 1 };

struct KonfigurasiCheckpoint {
  uint8_t magic, versi, aktif, mode;
  uint8_t rentangAwal, rentangAkhir;
  uint8_t indeksProfil, cadangan;
  uint16_t sensorMask;
};

struct PengaturanAlurRun {
  int stopGaris, jarakStop, finishMode, finishDurasi, finishAktif, warnaStart;
};

static_assert(MAX_CHECKPOINT == 20, "Konfigurasi dibuat untuk maksimal 20 checkpoint");

// ===================== VARIABEL GLOBAL =====================
Preferences prefs;

KonfigurasiCheckpoint konfigurasiCheckpoint[MAX_CHECKPOINT];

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
int   warnaStart = 0;  // 0=OFF, 1=HITAM, 2=PUTIH
int   modeBitSensor = 0;
int   speedLurusKiri = 130, speedLurusKanan = 130;
int   speedBelokKiriKiri = 90, speedBelokKiriKanan = 150;
int   speedBelokKananKiri = 150, speedBelokKananKanan = 90;
uint16_t polaLurus = 0x01C0;       // sensor S7-S9 aktif
uint16_t polaBelokKiri = 0x000F;   // sensor S1-S4 aktif
uint16_t polaBelokKanan = 0xF000;  // sensor S13-S16 aktif

// Pengaturan PERANGKAT (tidak ikut disimpan di indeks lomba)
int   layarLari = 1;   // 0=MATI, 1=HEMAT (1x/detik), 2=PENUH (4x/detik) saat robot berjalan
int   wifiOta = 1;     // 1 = Wi-Fi + OTA aktif, 0 = Wi-Fi dimatikan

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

bool wifiAktif = false;
bool otaReady = false;
bool otaUpdating = false;
uint32_t lastWiFiRetry = 0;
uint32_t lastOtaProgress = 0;

// Forward declarations
void kalibrasiSensor();
void jalankanRobot();
void layarDashboard();
void layarSystemInfo();
void mulaiWiFiOTA();
void hentikanWiFiOTA();
void terapkanWiFi();
void otaService();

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

// ===================== UNGGAH FIRMWARE OTA =====================
void mulaiWiFiOTA() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname(OTA_HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWiFiRetry = millis();
  wifiAktif = true;
  Serial.printf("Menghubungkan Wi-Fi untuk OTA: %s\n", WIFI_SSID);
}

void hentikanWiFiOTA() {
  if (otaReady) {
    ArduinoOTA.end();
    otaReady = false;
  }
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  wifiAktif = false;
  Serial.println("Wi-Fi dimatikan.");
}

// Menyamakan kondisi Wi-Fi dengan pengaturan wifiOta.
void terapkanWiFi() {
  if (wifiOta && !wifiAktif) mulaiWiFiOTA();
  else if (!wifiOta && wifiAktif) hentikanWiFiOTA();
}

void otaService() {
  if (!wifiAktif) return;
  bool connected = (WiFi.status() == WL_CONNECTED);

  if (connected && !otaReady) {
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPort(3232);
    if (OTA_PASSWORD[0] != '\0') ArduinoOTA.setPassword(OTA_PASSWORD);

    ArduinoOTA.onStart([]() {
      otaUpdating = true;
      stopMotor();
      Serial.println("OTA mulai; motor dimatikan.");
    });
    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
      if (total == 0) return;
      uint32_t now = millis();
      if (now - lastOtaProgress >= 500 || progress == total) {
        lastOtaProgress = now;
        Serial.printf("OTA: %u%%\n", (progress * 100U) / total);
      }
    });
    ArduinoOTA.onEnd([]() {
      stopMotor();
      Serial.println("OTA selesai; ESP32 akan restart.");
    });
    ArduinoOTA.onError([](ota_error_t error) {
      stopMotor();
      otaUpdating = false;
      Serial.printf("OTA gagal, kode error %u\n", (unsigned)error);
    });

    ArduinoOTA.begin();
    otaReady = true;
    Serial.printf("OTA siap. Host: %s.local | IP: %s | Port: 3232\n",
                  OTA_HOSTNAME, WiFi.localIP().toString().c_str());
  } else if (!connected && otaReady) {
    ArduinoOTA.end();
    otaReady = false;
    Serial.println("Wi-Fi terputus; layanan OTA menunggu koneksi.");
  }

  if (!connected && millis() - lastWiFiRetry >= 15000) {
    lastWiFiRetry = millis();
    WiFi.reconnect();
  }

  if (otaReady) ArduinoOTA.handle();
}

void setMotorGain(int kiri, int kanan) {
  setMotor(kiri * gainKiri / 100, kanan * gainKanan / 100);
}

// Nilai PWM aktual yang dikirim ke driver setelah koreksi gain dan pembatasan.
int pwmAktual(int perintah, int gain) {
  int32_t pwm = (int32_t)perintah * gain / 100;
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;
  return (int)pwm;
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

uint16_t sensorBitAktif() {
  uint16_t bits = 0;
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    if (normVal[i] > ambangAktif) bits |= (uint16_t)1U << i;
  }
  return bits;
}

uint16_t maskaCheckpoint(const KonfigurasiCheckpoint& cp) {
  if (!cp.aktif) return 0;
  if (cp.mode == CP_SENSOR_RANGE) {
    uint8_t awal = constrain(cp.rentangAwal, 1, NUM_SENSOR);
    uint8_t akhir = constrain(cp.rentangAkhir, 1, NUM_SENSOR);
    if (awal > akhir) { uint8_t t = awal; awal = akhir; akhir = t; }
    uint16_t mask = 0;
    for (uint8_t s = awal; s <= akhir; s++) mask |= (uint16_t)1U << (s - 1);
    return mask;
  }
  return cp.sensorMask;
}

bool polaCheckpointAktif(uint16_t bits, uint16_t pola) {
  // Semua sensor yang dipilih harus aktif bersamaan; sensor lain boleh ikut aktif.
  return pola != 0 && (bits & pola) == pola;
}

void defaultKonfigurasiCheckpoint(KonfigurasiCheckpoint& cp) {
  memset(&cp, 0, sizeof(cp));
  cp.magic = CP_CONFIG_MAGIC;
  cp.versi = CP_CONFIG_VERSION;
  cp.mode = CP_SENSOR_INDIVIDUAL;
  cp.rentangAwal = 1;
  cp.rentangAkhir = 1;
}

void loadKonfigurasiCheckpoint() {
  for (uint8_t i = 0; i < MAX_CHECKPOINT; i++)
    defaultKonfigurasiCheckpoint(konfigurasiCheckpoint[i]);

  if (!prefs.begin("lfcp", false)) return;
  char key[8];
  for (uint8_t i = 0; i < MAX_CHECKPOINT; i++) {
    snprintf(key, sizeof(key), "cp%02u", i + 1);
    if (prefs.getBytesLength(key) != sizeof(KonfigurasiCheckpoint)) continue;
    KonfigurasiCheckpoint cp;
    prefs.getBytes(key, &cp, sizeof(cp));
    if (cp.magic != CP_CONFIG_MAGIC || cp.versi != CP_CONFIG_VERSION || cp.mode > CP_SENSOR_RANGE) continue;
    cp.aktif = cp.aktif ? 1 : 0;
    cp.rentangAwal = constrain(cp.rentangAwal, 1, NUM_SENSOR);
    cp.rentangAkhir = constrain(cp.rentangAkhir, 1, NUM_SENSOR);
    if (cp.indeksProfil > MAX_INDEKS) cp.indeksProfil = 0;
    konfigurasiCheckpoint[i] = cp;
  }
  prefs.end();
}

void simpanKonfigurasiCheckpoint() {
  if (!prefs.begin("lfcp", false)) return;
  char key[8];
  for (uint8_t i = 0; i < MAX_CHECKPOINT; i++) {
    konfigurasiCheckpoint[i].magic = CP_CONFIG_MAGIC;
    konfigurasiCheckpoint[i].versi = CP_CONFIG_VERSION;
    snprintf(key, sizeof(key), "cp%02u", i + 1);
    prefs.putBytes(key, &konfigurasiCheckpoint[i], sizeof(KonfigurasiCheckpoint));
  }
  prefs.end();
}

uint16_t maskaCheckpointAktif(uint8_t id) {
  if (id < 1 || id > MAX_CHECKPOINT) return 0;
  return maskaCheckpoint(konfigurasiCheckpoint[id - 1]);
}

uint8_t checkpointBerikutnya(uint8_t setelah) {
  for (uint8_t id = setelah + 1; id <= MAX_CHECKPOINT; id++) {
    if (maskaCheckpointAktif(id) != 0) return id;
  }
  return 0;
}

uint8_t checkpointPertama() {
  return checkpointBerikutnya(0);
}

bool warnaStartPenuh() {
  if (warnaStart == 0) return false;
  uint8_t jumlahValid = 0, jumlahSesuai = 0;
  bool startHitam = (warnaStart == 1);
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    if (!sensorValid(i)) continue;
    jumlahValid++;
    bool aktif = normVal[i] > ambangAktif;
    bool hitam = lineHitam ? aktif : !aktif;
    if (hitam == startHitam) jumlahSesuai++;
  }
  return jumlahValid > 0 && (uint16_t)jumlahSesuai * 10 >= (uint16_t)jumlahValid * 9;
}

bool polaBitCocok(uint16_t bits, uint16_t pola) {
  return pola != 0 && bits == pola;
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
  warnaStart = 0; modeBitSensor = 0;
  speedLurusKiri = 130; speedLurusKanan = 130;
  speedBelokKiriKiri = 90; speedBelokKiriKanan = 150;
  speedBelokKananKiri = 150; speedBelokKananKanan = 90;
  polaLurus = 0x01C0; polaBelokKiri = 0x000F; polaBelokKanan = 0xF000;
}

void setDefaultFiturBaruProfil(Profil& p) {
  p.warnaStart = 0; p.modeBitSensor = 0;
  p.speedLurusKiri = 130; p.speedLurusKanan = 130;
  p.speedBelokKiriKiri = 90; p.speedBelokKiriKanan = 150;
  p.speedBelokKananKiri = 150; p.speedBelokKananKanan = 90;
  p.polaLurus = 0x01C0; p.polaBelokKiri = 0x000F; p.polaBelokKanan = 0xF000;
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
  prefs.putInt("wstart", warnaStart); prefs.putInt("bitmode", modeBitSensor);
  prefs.putInt("slk", speedLurusKiri); prefs.putInt("slr", speedLurusKanan);
  prefs.putInt("bkl", speedBelokKiriKiri); prefs.putInt("bkr", speedBelokKiriKanan);
  prefs.putInt("brr", speedBelokKananKiri); prefs.putInt("brk", speedBelokKananKanan);
  prefs.putUShort("pstr", polaLurus); prefs.putUShort("plft", polaBelokKiri); prefs.putUShort("prgt", polaBelokKanan);
  prefs.putInt("lcdrun", layarLari); prefs.putInt("wifiota", wifiOta);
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
  stopGaris = constrain(prefs.getInt("stopg", stopGaris), 0, MAX_CHECKPOINT);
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
  warnaStart = constrain(prefs.getInt("wstart", warnaStart), 0, 2);
  modeBitSensor = constrain(prefs.getInt("bitmode", modeBitSensor), 0, 1);
  speedLurusKiri = constrain(prefs.getInt("slk", speedLurusKiri), 0, 255);
  speedLurusKanan = constrain(prefs.getInt("slr", speedLurusKanan), 0, 255);
  speedBelokKiriKiri = constrain(prefs.getInt("bkl", speedBelokKiriKiri), -255, 255);
  speedBelokKiriKanan = constrain(prefs.getInt("bkr", speedBelokKiriKanan), -255, 255);
  speedBelokKananKiri = constrain(prefs.getInt("brr", speedBelokKananKiri), -255, 255);
  speedBelokKananKanan = constrain(prefs.getInt("brk", speedBelokKananKanan), -255, 255);
  polaLurus = prefs.getUShort("pstr", polaLurus);
  polaBelokKiri = prefs.getUShort("plft", polaBelokKiri);
  polaBelokKanan = prefs.getUShort("prgt", polaBelokKanan);
  layarLari = constrain(prefs.getInt("lcdrun", layarLari), 0, 2);
  wifiOta = constrain(prefs.getInt("wifiota", wifiOta), 0, 1);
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
  p.warnaStart = warnaStart; p.modeBitSensor = modeBitSensor;
  p.speedLurusKiri = speedLurusKiri; p.speedLurusKanan = speedLurusKanan;
  p.speedBelokKiriKiri = speedBelokKiriKiri; p.speedBelokKiriKanan = speedBelokKiriKanan;
  p.speedBelokKananKiri = speedBelokKananKiri; p.speedBelokKananKanan = speedBelokKananKanan;
  p.polaLurus = polaLurus; p.polaBelokKiri = polaBelokKiri; p.polaBelokKanan = polaBelokKanan;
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
  p.warnaStart = warnaStart; p.modeBitSensor = modeBitSensor;
  p.speedLurusKiri = speedLurusKiri; p.speedLurusKanan = speedLurusKanan;
  p.speedBelokKiriKiri = speedBelokKiriKiri; p.speedBelokKiriKanan = speedBelokKiriKanan;
  p.speedBelokKananKiri = speedBelokKananKiri; p.speedBelokKananKanan = speedBelokKananKanan;
  p.polaLurus = polaLurus; p.polaBelokKiri = polaBelokKiri; p.polaBelokKanan = polaBelokKanan;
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
  stopGaris = constrain((int)p.stopGaris, 0, MAX_CHECKPOINT);
  jarakStop = constrain((int)p.jarakStop, 0, 1000);
  belokSiku = constrain((int)p.belokSiku, 0, 1);
  speedPutar = constrain((int)p.speedPutar, 0, 255);
  finishMode = constrain((int)p.finishMode, 0, 3);
  finishDurasi = constrain((int)p.finishDurasi, 0, 1000);
  finishAktif = constrain((int)p.finishAktif, 0, 10000);
  warnaStart = constrain((int)p.warnaStart, 0, 2);
  modeBitSensor = constrain((int)p.modeBitSensor, 0, 1);
  speedLurusKiri = constrain((int)p.speedLurusKiri, 0, 255);
  speedLurusKanan = constrain((int)p.speedLurusKanan, 0, 255);
  speedBelokKiriKiri = constrain((int)p.speedBelokKiriKiri, -255, 255);
  speedBelokKiriKanan = constrain((int)p.speedBelokKiriKanan, -255, 255);
  speedBelokKananKiri = constrain((int)p.speedBelokKananKiri, -255, 255);
  speedBelokKananKanan = constrain((int)p.speedBelokKananKanan, -255, 255);
  polaLurus = p.polaLurus; polaBelokKiri = p.polaBelokKiri; polaBelokKanan = p.polaBelokKanan;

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
  bool migrasi = false;
  size_t len = prefs.getBytesLength(key);
  if (len == sizeof(Profil)) {
    prefs.getBytes(key, &p, sizeof(Profil));
    ok = (p.magic == PROFIL_MAGIC && p.versi == PROFIL_VERSI);
  } else if (len == sizeof(ProfilV4)) {
    ProfilV4 o;
    prefs.getBytes(key, &o, sizeof(ProfilV4));
    if (o.magic == PROFIL_MAGIC && o.versi == 4) {
      memset(&p, 0, sizeof(p));
      memcpy(&p, &o, sizeof(ProfilV4));
      p.versi = PROFIL_VERSI;
      setDefaultFiturBaruProfil(p);
      ok = true;
    }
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
      migrasi = true;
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
      migrasi = true;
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
      migrasi = true;
      ok = true;
    }
  }
  if (ok && migrasi) setDefaultFiturBaruProfil(p);
  prefs.end();
  return ok;
}

bool terapkanIndeksCheckpoint(uint8_t checkpoint, const PengaturanAlurRun& alur) {
  if (checkpoint < 1 || checkpoint > MAX_CHECKPOINT) return false;
  uint8_t idx = konfigurasiCheckpoint[checkpoint - 1].indeksProfil;
  if (idx < 1 || idx > MAX_INDEKS) return false;

  Profil p;
  if (!bacaProfil(idx, p)) return false;
  terapkanProfil(p, true, false);

  // Pengaturan finish/start tetap milik lomba yang sedang berjalan.
  stopGaris = alur.stopGaris;
  jarakStop = alur.jarakStop;
  finishMode = alur.finishMode;
  finishDurasi = alur.finishDurasi;
  finishAktif = alur.finishAktif;
  warnaStart = alur.warnaStart;
  aktifIdx = idx;
  profilBerubah = false;
  return true;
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

// ===================== REKOR WAKTU PER INDEKS =====================
// Disimpan terpisah dari profil supaya struktur Profil tidak berubah.
float bacaRekor(uint8_t idx) {
  char key[8];
  snprintf(key, sizeof(key), "b%u", idx);
  if (!prefs.begin("lfbest", false)) return 0.0f;
  float v = prefs.getFloat(key, 0.0f);
  prefs.end();
  return v;
}

void tulisRekor(uint8_t idx, float detik) {
  char key[8];
  snprintf(key, sizeof(key), "b%u", idx);
  if (!prefs.begin("lfbest", false)) return;
  prefs.putFloat(key, detik);
  prefs.end();
}

void hapusSemuaRekor() {
  if (!prefs.begin("lfbest", false)) return;
  prefs.clear();
  prefs.end();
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
  otaService();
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

// =====================================================================
//  KOMPONEN GRAFIS UI OLED v2
//  Gaya: header terbalik (putih) + ikon 8x8, baris menu berikon dengan
//  "pill" terpilih, slider nilai di editor, footer petunjuk tombol.
// =====================================================================

// Glyph panah bawaan font Adafruit GFX (CP437)
#define G_UP    "\x1E"
#define G_DN    "\x1F"
#define G_LEFT  "\x11"
#define G_RIGHT "\x10"

enum IkonId : uint8_t {
  IK_DOT = 0, IK_PLAY, IK_SLIDER, IK_SENSOR, IK_BATT, IK_WHEEL, IK_FLAG,
  IK_GEAR, IK_INFO, IK_FOLDER, IK_ROAD, IK_SPEED, IK_EYE, IK_SAVE,
  IK_TRASH, IK_CHECK
};

// Ikon 8x8 (MSB = kolom paling kiri). Bisa digambar skala 1x, 2x, 3x.
const uint8_t IKON8[][8] PROGMEM = {
  {0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x00},  // DOT
  {0x40, 0x60, 0x70, 0x78, 0x78, 0x70, 0x60, 0x40},  // PLAY
  {0x00, 0x38, 0xFF, 0x38, 0x00, 0x0E, 0xFF, 0x0E},  // SLIDER
  {0x00, 0x08, 0x08, 0x28, 0x2A, 0xAA, 0xAA, 0xAA},  // SENSOR
  {0x18, 0x7E, 0x42, 0x42, 0x5A, 0x5A, 0x5A, 0x7E},  // BATT
  {0x3C, 0x7E, 0xE7, 0xC3, 0xC3, 0xE7, 0x7E, 0x3C},  // WHEEL
  {0xD4, 0xAA, 0xD4, 0xAA, 0x80, 0x80, 0x80, 0xE0},  // FLAG
  {0x18, 0xDB, 0x7E, 0x66, 0x66, 0x7E, 0xDB, 0x18},  // GEAR
  {0x3C, 0x42, 0x99, 0x81, 0x99, 0x99, 0x42, 0x3C},  // INFO
  {0x00, 0x70, 0xFE, 0x82, 0x82, 0x82, 0xFE, 0x00},  // FOLDER
  {0x18, 0x24, 0x24, 0x5A, 0x42, 0x81, 0x99, 0x81},  // ROAD
  {0x88, 0x44, 0x22, 0x11, 0x22, 0x44, 0x88, 0x00},  // SPEED
  {0x00, 0x3C, 0x42, 0x99, 0x99, 0x42, 0x3C, 0x00},  // EYE
  {0xFE, 0xBA, 0xBA, 0x82, 0xBE, 0xBE, 0xBE, 0xFE},  // SAVE
  {0x18, 0xFF, 0x7E, 0x6A, 0x6A, 0x6A, 0x6A, 0x7E},  // TRASH
  {0x00, 0x01, 0x02, 0x04, 0x88, 0x50, 0x20, 0x00},  // CHECK
};

void gambarIkon(uint8_t id, int x, int y, uint8_t skala, uint16_t col) {
  for (uint8_t r = 0; r < 8; r++) {
    uint8_t bits = pgm_read_byte(&IKON8[id][r]);
    for (uint8_t c = 0; c < 8; c++) {
      if (bits & (0x80 >> c)) {
        if (skala <= 1) display.drawPixel(x + c, y + r, col);
        else display.fillRect(x + c * skala, y + r * skala, skala, skala, col);
      }
    }
  }
}

// Pilih ikon header berdasarkan kata kunci pada judul layar.
uint8_t ikonJudul(const char* j) {
  if (strstr(j, "PID") || strstr(j, "SETTING LOMBA")) return IK_SLIDER;
  if (strstr(j, "SPEED") || strstr(j, "PWM"))         return IK_SPEED;
  if (strstr(j, "SENSOR") || strstr(j, "KALIBRASI") ||
      strstr(j, "POLA") || strstr(j, "BIT"))          return IK_SENSOR;
  if (strstr(j, "LINTASAN"))                          return IK_ROAD;
  if (strstr(j, "FINISH") || strstr(j, "BERHENTI") ||
      strstr(j, "CEKPOINT") || strstr(j, "URUTAN"))   return IK_FLAG;
  if (strstr(j, "BATTERY") || strstr(j, "BATERAI"))   return IK_BATT;
  if (strstr(j, "MOTOR"))                             return IK_WHEEL;
  if (strstr(j, "INDEKS") || strstr(j, "IDX"))        return IK_FOLDER;
  if (strstr(j, "SIAP") || strstr(j, "START"))        return IK_PLAY;
  if (strstr(j, "INFO"))                              return IK_INFO;
  return IK_GEAR;
}

void teksTengah(const char* s, int y, uint8_t size) {
  display.setTextSize(size);
  int w = strlen(s) * 6 * size;
  display.setCursor((OLED_WIDTH - w) / 2, y);
  display.print(s);
  display.setTextSize(1);
}

// Ikon baterai mini 14x7 yang terisi sesuai tegangan. Berkedip saat rendah.
void gambarBateraiKecil(int x, int y, uint16_t col) {
  bool rendah = (teganganBaterai > 1.0f && teganganBaterai < BATT_MIN_START_V);
  if (rendah && ((millis() / 400) & 1)) return;
  float level = constrain((teganganBaterai - BATT_V_KOSONG) / (BATT_V_PENUH - BATT_V_KOSONG), 0.0f, 1.0f);
  int fill = (int)(8.0f * level + 0.5f);
  display.drawRect(x, y, 12, 7, col);
  display.fillRect(x + 12, y + 2, 2, 3, col);
  if (fill > 0) display.fillRect(x + 2, y + 2, fill, 3, col);
}

void gambarJudul(const char* judul, bool tampilVolt) {
  display.fillRect(0, 0, OLED_WIDTH, 12, SSD1306_WHITE);
  gambarIkon(ikonJudul(judul), 3, 2, 1, SSD1306_BLACK);

  char t[20];
  size_t maks = tampilVolt ? 15 : 18;
  strncpy(t, judul, maks);
  t[maks] = '\0';

  display.setTextSize(1);
  display.setTextColor(SSD1306_BLACK);
  display.setCursor(15, 2);
  display.print(t);
  if (tampilVolt) gambarBateraiKecil(111, 2, SSD1306_BLACK);
  display.setTextColor(SSD1306_WHITE);
}

// Baris menu berikon. Baris terpilih = pill putih dengan teks hitam.
void gambarBarisMenu(uint8_t r, bool terpilih, uint8_t ikon, const char* label) {
  int y = 13 + r * 10;
  uint16_t fg = terpilih ? SSD1306_BLACK : SSD1306_WHITE;
  if (terpilih) display.fillRoundRect(2, y, 120, 10, 3, SSD1306_WHITE);
  gambarIkon(ikon, 6, y + 1, 1, fg);
  display.setTextColor(fg);
  display.setCursor(18, y + 2);
  display.print(label);
  display.setTextColor(SSD1306_WHITE);
}

// Baris label + nilai. panah=true menampilkan segitiga < > pada baris terpilih.
void gambarBarisParam(uint8_t r, bool terpilih, const char* label, const char* nilai, bool panah) {
  int y = 13 + r * 10;
  uint16_t fg = terpilih ? SSD1306_BLACK : SSD1306_WHITE;
  if (terpilih) display.fillRoundRect(2, y, 120, 10, 3, SSD1306_WHITE);
  display.setTextColor(fg);
  display.setCursor(7, y + 2);
  display.print(label);

  if (nilai) {
    const int xr = 118;
    int w = strlen(nilai) * 6;
    int vx = panah ? (xr - 7 - w) : (xr - w);
    display.setCursor(vx, y + 2);
    display.print(nilai);
    if (terpilih && panah) {
      display.fillTriangle(xr - 4, y + 2, xr - 4, y + 8, xr, y + 5, fg);
      display.fillTriangle(vx - 7, y + 5, vx - 3, y + 2, vx - 3, y + 8, fg);
    }
  }
  display.setTextColor(SSD1306_WHITE);
}

void gambarScrollbar(uint8_t n, uint8_t top) {
  const uint8_t visibleRows = 4;
  if (n <= visibleRows) return;
  const int trackY = 13;
  const int trackH = 40;
  int thumbH = trackH * visibleRows / n;
  if (thumbH < 6) thumbH = 6;
  int y = trackY + (trackH - thumbH) * top / (n - visibleRows);
  display.drawFastVLine(125, trackY, trackH, SSD1306_WHITE);
  display.fillRoundRect(123, y, 3, thumbH, 1, SSD1306_WHITE);
}

// Footer: satu teks tengah, atau tiga sel petunjuk tombol
// (kiri rata kiri, tengah di tengah, kanan rata kanan; sel kiri maks 6 huruf).
void gambarFooter(const char* a, const char* b = nullptr, const char* c = nullptr) {
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.drawFastHLine(2, 54, OLED_WIDTH - 4, SSD1306_WHITE);
  if (!b && !c) {
    int w = strlen(a) * 6;
    display.setCursor((OLED_WIDTH - w) / 2, 56);
    display.print(a);
    return;
  }
  if (a && a[0]) { display.setCursor(2, 56); display.print(a); }
  if (b && b[0]) { display.setCursor(64 - (int)strlen(b) * 3, 56); display.print(b); }
  if (c && c[0]) { display.setCursor(126 - (int)strlen(c) * 6, 56); display.print(c); }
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

// Slider nilai untuk editor parameter (di area footer).
void gambarSliderNilai(const Param& p) {
  float v;
  if (p.tipe == P_FLOAT) v = *(float*)p.ptr;
  else                   v = (float)(*(int*)p.ptr);
  float rentang = p.vmax - p.vmin;
  float rasio = (rentang > 0.0f) ? (v - p.vmin) / rentang : 0.0f;
  rasio = constrain(rasio, 0.0f, 1.0f);

  display.drawFastHLine(2, 54, OLED_WIDTH - 4, SSD1306_WHITE);
  const int bx = 6, by = 57, bw = 70, bh = 6;
  display.drawRoundRect(bx, by, bw, bh, 2, SSD1306_WHITE);
  int fw = (int)((bw - 4) * rasio + 0.5f);
  if (fw > 0) display.fillRect(bx + 2, by + 2, fw, bh - 4, SSD1306_WHITE);

  // Penanda titik nol bila rentang melewati 0 (mis. -255..255).
  if (p.vmin < 0 && p.vmax > 0) {
    int zx = bx + 2 + (int)((bw - 4) * (-p.vmin / rentang) + 0.5f);
    display.drawFastVLine(zx, by - 2, 2, SSD1306_WHITE);
  }

  display.setCursor(82, 56);
  display.print(G_LEFT G_RIGHT " Ubah");
}

void toast(const char* l1, const char* l2, uint16_t ms) {
  display.clearDisplay();
  display.drawRoundRect(4, 10, 120, 44, 6, SSD1306_WHITE);
  display.drawRoundRect(6, 12, 116, 40, 4, SSD1306_WHITE);
  if (l2) {
    teksTengah(l1, 24, 1);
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
  display.fillRect(0, 0, OLED_WIDTH, 12, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  teksTengah("KONFIRMASI", 2, 1);
  display.setTextColor(SSD1306_WHITE);
  teksTengah(l1, 18, 1);
  teksTengah(l2, 29, 1);
  display.fillRoundRect(10, 46, 50, 14, 4, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setCursor(18, 50);
  display.print("OK YA");
  display.setTextColor(SSD1306_WHITE);
  display.drawRoundRect(68, 46, 50, 14, 4, SSD1306_WHITE);
  display.setCursor(80, 50);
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

// ===================== SPLASH STARTUP =====================
void tampilStartup() {
  for (int prog = 0; prog <= 100; prog += 6) {
    otaService();
    display.clearDisplay();
    display.drawRoundRect(0, 0, OLED_WIDTH, OLED_HEIGHT, 4, SSD1306_WHITE);

    // Strip bendera kotak-kotak di atas
    for (uint8_t row = 0; row < 2; row++) {
      for (uint8_t col = 0; col < 38; col++) {
        if ((row + col) % 2 == 0) display.fillRect(7 + col * 3, 3 + row * 3, 3, 3, SSD1306_WHITE);
      }
    }

    // Wordmark tebal
    display.setTextSize(2);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(10, 14);
    display.print("CHEETOBOT");
    display.setCursor(11, 14);
    display.print("CHEETOBOT");
    display.setTextSize(1);
    display.drawFastHLine(10, 31, 108, SSD1306_WHITE);
    teksTengah("LINE FOLLOWER 16CH", 34, 1);

    // Mobil kecil meluncur mengikuti progres, lengkap dengan garis kecepatan
    int cx = 10 + prog * 96 / 100;
    display.fillRoundRect(cx, 43, 12, 6, 2, SSD1306_WHITE);
    display.fillRect(cx + 3, 44, 6, 2, SSD1306_BLACK);
    display.fillRect(cx + 1, 49, 3, 2, SSD1306_WHITE);
    display.fillRect(cx + 8, 49, 3, 2, SSD1306_WHITE);
    if (cx > 24) {
      display.drawFastHLine(cx - 12, 45, 9, SSD1306_WHITE);
      display.drawFastHLine(cx - 9, 48, 6, SSD1306_WHITE);
    }

    gambarBarSegmen(10, 54, 108, 7, prog);
    display.display();
    delay(25);
  }
  delay(250);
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
      int32_t pos;
      if (kalibrasiValid) {
        pos = readLinePosition();
      } else {
        // Tetap tampilkan gerakan sensor sebelum kalibrasi menggunakan ADC mentah.
        readRaw();
        pos = POS_TENGAH;
      }

      display.clearDisplay();

      // ---- Header terbalik: bendera + nama + lencana status ----
      display.fillRect(0, 0, OLED_WIDTH, 12, SSD1306_WHITE);
      gambarIkon(IK_FLAG, 3, 2, 1, SSD1306_BLACK);
      display.setTextSize(1);
      display.setTextColor(SSD1306_BLACK);
      display.setCursor(15, 2);
      display.print("CHEETOBOT");

      const char* badge = kalibrasiValid ? "READY" : "NO CAL";
      int bw = strlen(badge) * 6 + 6;
      display.fillRoundRect(125 - bw, 1, bw, 10, 3, SSD1306_BLACK);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(128 - bw, 2);
      display.print(badge);

      // ---- Kartu 1: posisi lintasan ----
      display.drawRoundRect(2, 14, 36, 21, 3, SSD1306_WHITE);
      display.drawLine(8, 33, 14, 22, SSD1306_WHITE);
      display.drawLine(14, 22, 19, 16, SSD1306_WHITE);
      display.drawLine(24, 33, 30, 22, SSD1306_WHITE);
      display.drawLine(30, 22, 35, 16, SSD1306_WHITE);
      int carX = constrain(17 + ((int)pos - POS_TENGAH) / 2500, 11, 23);
      display.fillRoundRect(carX, 24, 7, 8, 2, SSD1306_WHITE);
      display.fillRect(carX + 2, 26, 3, 3, SSD1306_BLACK);

      // ---- Kartu 2: speed ----
      display.drawRoundRect(41, 14, 44, 21, 3, SSD1306_WHITE);
      char spdBuf[6];
      snprintf(spdBuf, sizeof(spdBuf), "%d", baseSpeed);
      display.setTextSize(2);
      int sw = strlen(spdBuf) * 12;
      display.setCursor(41 + (44 - sw) / 2, 18);
      display.print(spdBuf);
      display.setTextSize(1);

      // ---- Kartu 3: indeks + tegangan ----
      display.drawRoundRect(88, 14, 36, 21, 3, SSD1306_WHITE);
      display.setCursor(94, 17);
      display.printf("I:%d%s", aktifIdx, profilBerubah ? "*" : "");
      display.setCursor(91, 26);
      display.printf("%.1fV", teganganBaterai);

      // ---- Grafik 16 sensor + penanda posisi garis ----
      if (kalibrasiValid) {
        int xm = 10 + (int)((int64_t)pos * 105 / POS_MAKS);
        display.fillTriangle(xm - 3, 37, xm + 3, 37, xm, 41, SSD1306_WHITE);
      }
      for (uint8_t i = 0; i < NUM_SENSOR; i++) {
        uint16_t sample = kalibrasiValid ? normVal[i] : rawVal[i];
        uint16_t fullScale = kalibrasiValid ? 1000 : 4095;
        int h = ((uint32_t)sample * 9U) / fullScale;
        if (h > 9) h = 9;
        int x = 8 + i * 7;
        display.drawRect(x, 42, 5, 11, SSD1306_WHITE);
        if (h > 0) display.fillRect(x + 1, 52 - h, 3, h, SSD1306_WHITE);
      }

      // ---- Tombol aksi cepat ----
      display.drawRoundRect(2, 54, 36, 10, 3, SSD1306_WHITE);
      display.setCursor(5, 56);
      display.print(G_LEFT " CAL");

      display.drawRoundRect(41, 54, 46, 10, 3, SSD1306_WHITE);
      display.setCursor(43, 56);
      display.print("OK MENU");

      display.fillRoundRect(90, 54, 36, 10, 3, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
      display.setCursor(93, 56);
      display.print("RUN " G_RIGHT);
      display.setTextColor(SSD1306_WHITE);

      display.display();
    }
    delay(2);
  }
}

// ===================== MENU UTAMA MODEL KARUSEL =====================
struct ItemUtama {
  const char* nama;
  const char* ket;
  uint8_t     ikon;
};

const ItemUtama ITEM_UTAMA[] = {
  {"START",     "Jalankan robot",      IK_PLAY},
  {"SETTING",   "PID, speed & indeks", IK_SLIDER},
  {"SENSOR",    "Lihat 16 sensor",     IK_SENSOR},
  {"BATERAI",   "Tegangan LiPo 3S",    IK_BATT},
  {"TES MOTOR", "Uji roda kiri-kanan", IK_WHEEL},
  {"CEKPOINT",  "Urutan start-finish", IK_FLAG},
  {"ALAT",      "Tombol & info",       IK_GEAR},
};
const uint8_t JUMLAH_MENU = sizeof(ITEM_UTAMA) / sizeof(ITEM_UTAMA[0]);

// offset = pergeseran horizontal (piksel) untuk animasi geser antar ikon.
void gambarKarusel(int kursor, int offset, bool denganLabel) {
  display.clearDisplay();

  // Header
  display.fillRect(0, 0, OLED_WIDTH, 12, SSD1306_WHITE);
  gambarIkon(IK_GEAR, 3, 2, 1, SSD1306_BLACK);
  display.setTextSize(1);
  display.setTextColor(SSD1306_BLACK);
  display.setCursor(15, 2);
  display.print("MENU UTAMA");
  if (aktifIdx > 0) {
    char ib[8];
    snprintf(ib, sizeof(ib), "I%d%s", aktifIdx, profilBerubah ? "*" : "");
    display.setCursor(108 - strlen(ib) * 6, 2);
    display.print(ib);
  }
  gambarBateraiKecil(111, 2, SSD1306_BLACK);
  display.setTextColor(SSD1306_WHITE);

  // Ikon: yang di tengah jadi kartu terbalik berukuran besar (3x),
  // tetangganya kecil (2x).
  for (int k = -2; k <= 2; k++) {
    int xc = 64 + k * 38 + offset;
    if (xc < -10 || xc > 138) continue;
    int idx = ((kursor + k) % (int)JUMLAH_MENU + (int)JUMLAH_MENU) % (int)JUMLAH_MENU;
    int d = abs(xc - 64);
    if (d <= 19) {
      display.fillRoundRect(xc - 17, 14, 34, 28, 5, SSD1306_WHITE);
      gambarIkon(ITEM_UTAMA[idx].ikon, xc - 12, 16, 3, SSD1306_BLACK);
    } else {
      gambarIkon(ITEM_UTAMA[idx].ikon, xc - 8, 20, 2, SSD1306_WHITE);
    }
  }

  if (!denganLabel) return;

  // Petunjuk panah kiri/kanan
  display.fillTriangle(8, 24, 8, 34, 3, 29, SSD1306_WHITE);
  display.fillTriangle(119, 24, 119, 34, 124, 29, SSD1306_WHITE);

  // Titik posisi halaman (yang aktif memanjang)
  const int n = JUMLAH_MENU;
  int totalW = 6 + (n - 1) * 5;
  int x = (OLED_WIDTH - totalW) / 2;
  for (int i = 0; i < n; i++) {
    int w = (i == kursor) ? 6 : 2;
    display.fillRect(x, 44, w, 2, SSD1306_WHITE);
    x += w + 3;
  }

  // Nama (tebal) + keterangan
  const char* nama = ITEM_UTAMA[kursor].nama;
  int nw = strlen(nama) * 6;
  display.setCursor((OLED_WIDTH - nw) / 2, 48);
  display.print(nama);
  display.setCursor((OLED_WIDTH - nw) / 2 + 1, 48);
  display.print(nama);

  const char* ket = ITEM_UTAMA[kursor].ket;
  display.setCursor((OLED_WIDTH - strlen(ket) * 6) / 2, 57);
  display.print(ket);
}

int menuKarusel(uint8_t& kursor) {
  uint32_t lastDraw = 0;
  bool redraw = true;
  clearButtonEvents();

  while (true) {
    updateInput();
    int8_t b = getButton();
    int8_t arah = 0;
    if (b == BTN_UP || b == BTN_LEFT)        arah = -1;
    else if (b == BTN_DOWN || b == BTN_RIGHT) arah = +1;
    else if (b == BTN_OK)                    return kursor;
    else if (b == BTN_BACK)                  return -1;

    if (arah != 0) {
      // Animasi geser singkat (2 frame antara)
      for (int f = 1; f <= 2; f++) {
        gambarKarusel(kursor, -arah * f * 13, false);
        display.display();
      }
      kursor = (kursor + arah + JUMLAH_MENU) % JUMLAH_MENU;
      redraw = true;
    }

    if (redraw || millis() - lastDraw > 500) {
      redraw = false;
      lastDraw = millis();
      gambarKarusel(kursor, 0, true);
      display.display();
    }
    delay(2);
  }
}

// ===================== MENU DAFTAR =====================
int listMenu(const char* judul, const char* const* item, uint8_t n, uint8_t& kursor,
             const uint8_t* ikon = nullptr) {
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
        gambarBarisMenu(r, (top + r) == kursor, ikon ? ikon[top + r] : (uint8_t)IK_DOT, item[top + r]);
      }
      gambarScrollbar(n, top);
      gambarFooter(G_UP G_DN " Nav", "OK Buka", "BACK");
      display.display();
    }
    delay(2);
  }
}

// ===================== EDITOR PARAMETER =====================
const char* const OPSI_ONOFF[]  = {"OFF", "ON"};
const char* const OPSI_GARIS[]  = {"PUTIH", "HITAM"};
const char* const OPSI_FINISH[] = {"OFF", "HITAM", "PUTIH", "KEDUA"};
const char* const OPSI_START[]  = {"OFF", "HITAM", "PUTIH"};
const char* const OPSI_LAYAR[]  = {"MATI", "HEMAT", "PENUH"};

Param paramPID[] = {
  {"Kp", P_FLOAT, &kp, 0, 200, 0.5f,  nullptr, nullptr},
  {"Ki", P_FLOAT, &ki, 0, 50,  0.05f, nullptr, nullptr},
  {"Kd", P_FLOAT, &kd, 0, 100, 0.1f,  nullptr, nullptr},
};

Param paramSpeed[] = {
  {"Speed Lurus",  P_INT, &baseSpeed,  0,    255, 5, nullptr, nullptr},
  {"Slow Belok %", P_INT, &slowBelok,  0,     80, 5, nullptr, "OFF"},
  {"Speed Maks",   P_INT, &maxSpeed,   0,    255, 5, nullptr, nullptr},
  {"Speed Min",    P_INT, &minSpeed, -255,   255, 5, nullptr, nullptr},
  {"Turbo Lurus",  P_INT, &turbo,      0,    100, 5, nullptr, "OFF"},
  {"Speed Putar",  P_INT, &speedPutar, 0,    255, 5, nullptr, nullptr},
  {"Gain Kiri %",  P_INT, &gainKiri,  50,    120, 1, nullptr, nullptr},
  {"Gain Kanan %", P_INT, &gainKanan, 50,    120, 1, nullptr, nullptr},
};

Param paramSensor[] = {
  {"Warna Garis",  P_ENUM, &lineHitam,   0,   1,   1,  OPSI_GARIS, nullptr},
  {"Ambang Garis", P_INT,  &ambangGaris, 100, 800, 25, nullptr,    nullptr},
  {"Ambang Noise", P_INT,  &ambangNoise, 0,   200, 10, nullptr,    nullptr},
  {"Ambang Aktif", P_INT,  &ambangAktif, 200, 800, 25, nullptr,    nullptr},
};

Param paramLintasan[] = {
  {"Tahan Lurus",   P_INT,  &tahanLurus,      0, 1000, 50, nullptr,    "OFF"},
  {"Lurus Simpang", P_INT,  &lurusPerempatan, 0, 500,  25, nullptr,    "OFF"},
  {"Belok Siku",    P_ENUM, &belokSiku,       0, 1,    1,  OPSI_ONOFF, nullptr},
};

Param paramCekpoint[] = {
  {"Finish Checkpoint", P_INT, &stopGaris, 0, MAX_CHECKPOINT, 1, nullptr, "OFF"},
  {"Jeda Stop",    P_INT, &jarakStop, 0, 1000, 50, nullptr, nullptr},
};

Param paramWarnaStart[] = {
  {"Warna Start", P_ENUM, &warnaStart, 0, 2, 1, OPSI_START, nullptr},
};
Param paramTundaStart[] = {
  {"Tunda Start", P_INT, &startDelay, 0, 10, 1, nullptr, nullptr},
};

Param paramFinish[] = {
  {"Stop Warna",  P_ENUM, &finishMode,   0, 3,     1,   OPSI_FINISH, nullptr},
  {"Durasi (ms)", P_INT,  &finishDurasi, 0, 1000,  25,  nullptr,     nullptr},
  {"Mulai Cek",   P_INT,  &finishAktif,  0, 10000, 250, nullptr,     nullptr},
};

Param paramUmum[] = {
  {"Garis Hilang", P_INT,  &lostTimeout, 0, 5000, 250, nullptr,    "OFF"},
  {"Cek Baterai",  P_ENUM, &cekBaterai,  0, 1,    1,   OPSI_ONOFF, nullptr},
  {"Debug Serial", P_ENUM, &debugSerial, 0, 1,    1,   OPSI_ONOFF, nullptr},
};

// Pengaturan perangkat (global, tidak masuk ke indeks lomba)
Param paramPerangkat[] = {
  {"Layar Lari", P_ENUM, &layarLari, 0, 2, 1, OPSI_LAYAR, nullptr},
  {"Wi-Fi OTA",  P_ENUM, &wifiOta,   0, 1, 1, OPSI_ONOFF, nullptr},
};

Param paramModeBit[] = {
  {"Mode Pola Bit", P_ENUM, &modeBitSensor, 0, 1, 1, OPSI_ONOFF, nullptr},
};
Param paramSpeedBitLurus[] = {
  {"Kiri Lurus",  P_INT, &speedLurusKiri,  0, 255, 5, nullptr, nullptr},
  {"Kanan Lurus", P_INT, &speedLurusKanan, 0, 255, 5, nullptr, nullptr},
};
Param paramSpeedBitKiri[] = {
  {"PWM Kiri",  P_INT, &speedBelokKiriKiri,  -255, 255, 5, nullptr, nullptr},
  {"PWM Kanan", P_INT, &speedBelokKiriKanan, -255, 255, 5, nullptr, nullptr},
};
Param paramSpeedBitKanan[] = {
  {"PWM Kiri",  P_INT, &speedBelokKananKiri,  -255, 255, 5, nullptr, nullptr},
  {"PWM Kanan", P_INT, &speedBelokKananKanan, -255, 255, 5, nullptr, nullptr},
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
        gambarBarisParam(r, (top + r) == cur, p[top + r].label, buf, true);
      }
      gambarScrollbar(n, top);
      gambarSliderNilai(p[cur]);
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

bool editPolaSensor(const char* judul, uint16_t* pola, bool simpanAktif = true) {
  uint16_t awal = *pola;
  uint16_t edit = awal;
  uint8_t pilih = 7;
  bool redraw = true;
  uint32_t lastDraw = 0;
  clearButtonEvents();

  while (true) {
    updateInput();
    int8_t b = getButton();
    if (b == BTN_LEFT)       { pilih = (pilih == 0) ? 15 : pilih - 1; redraw = true; }
    else if (b == BTN_RIGHT) { pilih = (pilih + 1) % NUM_SENSOR; redraw = true; }
    else if (b == BTN_UP)    { edit |= (uint16_t)1U << pilih; redraw = true; }
    else if (b == BTN_DOWN)  { edit &= ~((uint16_t)1U << pilih); redraw = true; }
    else if (b == BTN_BACK)  return false;
    else if (b == BTN_OK) {
      bool changed = (edit != awal);
      *pola = edit;
      if (changed && simpanAktif) {
        saveSettings();
        profilBerubah = cekProfilBerubah();
        toast("Pola sensor", "tersimpan", 700);
      }
      return changed;
    }

    if (redraw || millis() - lastDraw > 400) {
      redraw = false;
      lastDraw = millis();
      display.clearDisplay();
      gambarJudul(judul, true);

      for (uint8_t i = 0; i < NUM_SENSOR; i++) {
        uint8_t col = i % 4;
        uint8_t row = i / 4;
        int x = 3 + col * 31;
        int y = 14 + row * 8;
        bool aktif = (edit & ((uint16_t)1U << i)) != 0;

        if (aktif) display.fillRoundRect(x, y, 27, 7, 1, SSD1306_WHITE);
        else       display.drawRoundRect(x, y, 27, 7, 1, SSD1306_WHITE);

        display.setTextColor(aktif ? SSD1306_BLACK : SSD1306_WHITE);
        display.setCursor(x + ((i == pilih) ? 1 : 5), y);
        if (i == pilih) display.print(">");
        display.printf("S%02u", (unsigned)(i + 1));
        display.setTextColor(SSD1306_WHITE);
      }

      display.setCursor(4, 46);
      display.printf("S%02u=%s  MASK:%04X", (unsigned)(pilih + 1),
                     (edit & ((uint16_t)1U << pilih)) ? "ON " : "OFF", (unsigned)edit);
      gambarFooter(G_LEFT G_RIGHT " Pos", G_UP "=1 " G_DN "=0", "OK Set");
      display.display();
    }
    delay(2);
  }
}

bool editIntegerLokal(const char* judul, const char* label, int* nilai, int min, int maks) {
  Param p = {label, P_INT, nilai, (float)min, (float)maks, 1, nullptr, nullptr};
  return editParams(judul, &p, 1, false);
}

uint8_t pilihIndeksUntukCheckpoint(uint8_t aktif) {
  char label[MAX_INDEKS + 1][24];
  const char* item[MAX_INDEKS + 1];
  uint8_t indeks[MAX_INDEKS + 1];
  uint8_t ikon[MAX_INDEKS + 1];
  uint8_t n = 1;
  snprintf(label[0], sizeof(label[0]), "TETAPKAN INDEKS LAMA");
  item[0] = label[0];
  indeks[0] = 0;
  ikon[0] = IK_DOT;

  for (uint8_t i = 1; i <= MAX_INDEKS; i++) {
    Profil profil;
    if (!bacaProfil(i, profil)) continue;
    indeks[n] = i;
    snprintf(label[n], sizeof(label[n]), "INDEKS %u  Kp %.1f", i, profil.kp);
    item[n] = label[n];
    ikon[n] = IK_FOLDER;
    n++;
  }

  static uint8_t kursor = 0;
  kursor = 0;
  for (uint8_t i = 0; i < n; i++) if (indeks[i] == aktif) kursor = i;
  int p = listMenu("PILIH INDEKS CP", item, n, kursor, ikon);
  return p < 0 ? aktif : indeks[p];
}

bool editCheckpoint(uint8_t id) {
  if (id < 1 || id > MAX_CHECKPOINT) return false;
  KonfigurasiCheckpoint& cp = konfigurasiCheckpoint[id - 1];
  static const char* const item[] = {
    "Checkpoint Aktif", "Mode Pola Sensor", "Pilih Sensor Satu2",
    "Rentang Sensor Awal", "Rentang Sensor Akhir", "Indeks Dipakai"
  };
  static const uint8_t ikon[] = {IK_CHECK, IK_SENSOR, IK_SENSOR, IK_SENSOR, IK_SENSOR, IK_FOLDER};
  static const char* const opsiMode[] = {"INDIVIDUAL", "RENTANG"};
  static uint8_t kursor = 0;
  int aktif = cp.aktif ? 1 : 0;
  int mode = cp.mode;
  int awal = cp.rentangAwal;
  int akhir = cp.rentangAkhir;
  uint8_t indeks = cp.indeksProfil;
  bool changed = false;
  char judul[20];
  snprintf(judul, sizeof(judul), "ATUR CP %02u", id);

  while (true) {
    int p = listMenu(judul, item, 6, kursor, ikon);
    if (p < 0) break;
    bool satu = false;
    if (p == 0) {
      Param param = {"Aktif", P_ENUM, &aktif, 0, 1, 1, OPSI_ONOFF, nullptr};
      satu = editParams("STATUS CHECKPOINT", &param, 1, false);
    } else if (p == 1) {
      Param param = {"Pola", P_ENUM, &mode, 0, 1, 1, opsiMode, nullptr};
      satu = editParams("MODE POLA CP", &param, 1, false);
    } else if (p == 2) {
      satu = editPolaSensor("SENSOR INDIVIDUAL", &cp.sensorMask, false);
    } else if (p == 3) {
      satu = editIntegerLokal("RENTANG SENSOR", "Sensor awal", &awal, 1, NUM_SENSOR);
    } else if (p == 4) {
      satu = editIntegerLokal("RENTANG SENSOR", "Sensor akhir", &akhir, 1, NUM_SENSOR);
    } else if (p == 5) {
      uint8_t pilihan = pilihIndeksUntukCheckpoint(indeks);
      satu = pilihan != indeks;
      indeks = pilihan;
    }
    changed = changed || satu;
  }

  cp.aktif = aktif ? 1 : 0;
  cp.mode = (uint8_t)constrain(mode, CP_SENSOR_INDIVIDUAL, CP_SENSOR_RANGE);
  cp.rentangAwal = (uint8_t)constrain(awal, 1, NUM_SENSOR);
  cp.rentangAkhir = (uint8_t)constrain(akhir, 1, NUM_SENSOR);
  cp.indeksProfil = indeks <= MAX_INDEKS ? indeks : 0;
  if (changed) {
    simpanKonfigurasiCheckpoint();
    char baris[20];
    snprintf(baris, sizeof(baris), "CP %02u tersimpan", id);
    toast(baris, nullptr, 700);
  }
  return changed;
}

bool menuKonfigurasiCheckpoint() {
  static uint8_t kursor = 0;
  static char label[MAX_CHECKPOINT][24];
  const char* item[MAX_CHECKPOINT];
  uint8_t ikon[MAX_CHECKPOINT];
  bool changed = false;
  while (true) {
    for (uint8_t i = 0; i < MAX_CHECKPOINT; i++) {
      const KonfigurasiCheckpoint& cp = konfigurasiCheckpoint[i];
      char idx[5];
      if (cp.indeksProfil == 0) snprintf(idx, sizeof(idx), "NOW");
      else snprintf(idx, sizeof(idx), "I%02u", cp.indeksProfil);
      KonfigurasiCheckpoint tampil = cp;
      tampil.aktif = 1;
      uint16_t mask = maskaCheckpoint(tampil);
      snprintf(label[i], sizeof(label[i]), "CP%02u %s %s %04X", i + 1,
               cp.aktif ? "ON" : "OFF", idx, (unsigned)mask);
      item[i] = label[i];
      ikon[i] = cp.aktif ? IK_CHECK : IK_DOT;
    }
    int p = listMenu("CHECKPOINT 1-20", item, MAX_CHECKPOINT, kursor, ikon);
    if (p < 0) return changed;
    changed = editCheckpoint((uint8_t)p + 1) || changed;
  }
}

bool menuAturanBit(bool simpanAktif = true) {
  static const char* const item[] = {
    "Mode Pola Bit", "Pola Lurus", "Pola Belok Kiri",
    "Pola Belok Kanan", "PWM Lurus",
    "PWM Belok Kiri", "PWM Belok Kanan"
  };
  static const uint8_t ikon[] = {
    IK_GEAR, IK_SENSOR, IK_SENSOR, IK_SENSOR, IK_SPEED, IK_SPEED, IK_SPEED
  };
  static uint8_t kursor = 0;
  bool changed = false;

  while (true) {
    int p = listMenu("ATURAN BIT", item, 7, kursor, ikon);
    if (p < 0) return changed;
    bool satu = false;
    switch (p) {
      case 0: satu = editParams("MODE POLA BIT", paramModeBit, 1, simpanAktif); break;
      case 1: satu = editPolaSensor("POLA LURUS", &polaLurus, simpanAktif); break;
      case 2: satu = editPolaSensor("POLA KIRI", &polaBelokKiri, simpanAktif); break;
      case 3: satu = editPolaSensor("POLA KANAN", &polaBelokKanan, simpanAktif); break;
      case 4: satu = editParams("PWM LURUS BIT", paramSpeedBitLurus, 2, simpanAktif); break;
      case 5: satu = editParams("PWM BELOK KIRI", paramSpeedBitKiri, 2, simpanAktif); break;
      case 6: satu = editParams("PWM BELOK KANAN", paramSpeedBitKanan, 2, simpanAktif); break;
    }
    changed = changed || satu;
  }
}

void lihatUrutanLomba() {
  clearButtonEvents();
  while (true) {
    display.clearDisplay();
    gambarJudul("URUTAN LOMBA", false);
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    const char* warnaMulai = (warnaStart == 1) ? "HITAM" : (warnaStart == 2 ? "PUTIH" : "OFF");
    gambarIkon(IK_PLAY, 4, 14, 1, SSD1306_WHITE);
    display.setCursor(16, 14);
    display.printf("START %ds %s", startDelay, warnaMulai);

    gambarIkon(IK_ROAD, 4, 24, 1, SSD1306_WHITE);
    display.setCursor(16, 24);
    uint8_t aktif = 0;
    for (uint8_t i = 0; i < MAX_CHECKPOINT; i++)
      if (maskaCheckpoint(konfigurasiCheckpoint[i])) aktif++;
    display.printf("POLA CHECKPOINT: %u", (unsigned)aktif);

    gambarIkon(IK_FLAG, 4, 34, 1, SSD1306_WHITE);
    display.setCursor(16, 34);
    if (stopGaris > 0) display.printf("FINISH: CP #%d", stopGaris);
    else               display.print("FINISH: MANUAL");

    gambarIkon(IK_CHECK, 4, 44, 1, SSD1306_WHITE);
    display.setCursor(16, 44);
    display.printf("JEDA STOP: %dms", jarakStop);

    gambarFooter("BACK = KEMBALI");
    display.display();

    updateInput();
    if (getButton() != BTN_NONE) return;
    delay(5);
  }
}

bool menuCekpointLomba(bool simpanAktif = true) {
  static const char* const item[] = {
    "Atur Checkpoint 1-20", "Warna Start", "Tunda Start", "Finish Checkpoint",
    "Jarak Berhenti", "Urutan Lomba"
  };
  static const uint8_t ikon[] = {IK_CHECK, IK_SENSOR, IK_PLAY, IK_FLAG, IK_WHEEL, IK_EYE};
  static uint8_t kursor = 0;
  bool changed = false;

  while (true) {
    int p = listMenu("CEKPOINT LOMBA", item, 6, kursor, ikon);
    if (p < 0) return changed;
    if (p == 0) changed = menuKonfigurasiCheckpoint() || changed;
    else if (p == 1) changed = editParams("WARNA START", paramWarnaStart, 1, simpanAktif) || changed;
    else if (p == 2) changed = editParams("TUNDA START", paramTundaStart, 1, simpanAktif) || changed;
    else if (p == 3) changed = editParams("FINISH CP", paramCekpoint, 1, simpanAktif) || changed;
    else if (p == 4) changed = editParams("JARAK FINISH", &paramCekpoint[1], 1, simpanAktif) || changed;
    else lihatUrutanLomba();
  }
}

// ===================== MENU INDEKS LOMBA =====================
static const char* ivLabel[48];
static char ivNilai[48][10];
static uint8_t ivN = 0;

void ivTambah(const char* label, const char* nilai) {
  if (ivN >= 48) return;
  ivLabel[ivN] = label;
  snprintf(ivNilai[ivN], sizeof(ivNilai[ivN]), "%s", nilai);
  ivN++;
}

void ivInt(const char* label, int v) {
  char b[12];
  snprintf(b, sizeof(b), "%d", v);
  ivTambah(label, b);
}

void ivHex(const char* label, uint16_t v) {
  char b[10];
  snprintf(b, sizeof(b), "%04X", (unsigned)v);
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
  ivInt("Gain Kiri %", p.gainKiri); ivInt("Gain Kanan %", p.gainKanan);
  ivTambah("Warna Garis", p.lineHitam ? "HITAM" : "PUTIH");
  ivTambah("Cek Baterai", p.cekBaterai ? "ON" : "OFF");
  ivTambah("Debug Serial", p.debugSerial ? "ON" : "OFF");
  ivInt("Ambang Garis", p.ambangGaris); ivInt("Ambang Noise", p.ambangNoise); ivInt("Ambang Aktif", p.ambangAktif);
  ivTambah("Kalibrasi", p.punyaKal ? "ADA" : "TIDAK");
  ivInt("Slow Belok %", p.slowBelok); ivInt("Turbo Lurus", p.turbo);
  ivInt("Tahan Lurus", p.tahanLurus); ivInt("Lurus Simpang", p.lurusPerempatan);
  ivInt("Finish Garis", p.stopGaris); ivInt("Jeda Stop", p.jarakStop);
  ivTambah("Warna Start", p.warnaStart == 1 ? "HITAM" : (p.warnaStart == 2 ? "PUTIH" : "OFF"));
  ivTambah("Mode Pola Bit", p.modeBitSensor ? "ON" : "OFF");
  ivHex("Pola Lurus", p.polaLurus); ivHex("Pola Kiri", p.polaBelokKiri);
  ivHex("Pola Kanan", p.polaBelokKanan);
  ivInt("Lurus: L", p.speedLurusKiri); ivInt("Lurus: R", p.speedLurusKanan);
  ivInt("Blk Kiri: L", p.speedBelokKiriKiri); ivInt("Blk Kiri: R", p.speedBelokKiriKanan);
  ivInt("Blk Kanan: L", p.speedBelokKananKiri); ivInt("Blk Kanan: R", p.speedBelokKananKanan);
  ivTambah("Belok Siku", p.belokSiku ? "ON" : "OFF");
  ivInt("Speed Putar", p.speedPutar);
  static const char* const namaFinish[] = {"OFF", "HITAM", "PUTIH", "KEDUA"};
  ivTambah("Stop Warna", namaFinish[constrain((int)p.finishMode, 0, 3)]);
  ivInt("Durasi Fin", p.finishDurasi); ivInt("Mulai Cek", p.finishAktif);
  ivInt("Tunda Start", p.startDelay); ivInt("Garis Hilang", p.lostTimeout);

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
        gambarBarisParam(r, (top + r) == cur, ivLabel[top + r], ivNilai[top + r], false);
      }
      gambarScrollbar(ivN, top);
      gambarFooter(G_UP G_DN " Nav", nullptr, "OK/BACK");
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
    "Setting Finish", "Setting Umum", "Aturan Bit", "Cekpoint Lomba"
  };
  static const uint8_t ikon[] = {
    IK_SLIDER, IK_SPEED, IK_SENSOR, IK_ROAD, IK_FLAG, IK_GEAR, IK_SENSOR, IK_CHECK
  };
  static uint8_t kursor = 0;
  bool adaPerubahan = false;
  char judul[24];
  snprintf(judul, sizeof(judul), "UBAH INDEKS %u", idx);

  while (true) {
    int p = listMenu(judul, kelompok, 8, kursor, ikon);
    if (p < 0) break;

    bool berubah = false;
    switch (p) {
      case 0: berubah = editParamSlot(idx, "PID",      paramPID,      3); break;
      case 1: berubah = editParamSlot(idx, "SPEED",    paramSpeed,    8); break;
      case 2: berubah = editParamSlot(idx, "SENSOR",   paramSensor,   4); break;
      case 3: berubah = editParamSlot(idx, "LINTASAN", paramLintasan, 3); break;
      case 4: berubah = editParamSlot(idx, "FINISH",   paramFinish,   3); break;
      case 5: berubah = editParamSlot(idx, "UMUM",     paramUmum,     3); break;
      case 6: berubah = menuAturanBit(false); break;
      case 7: berubah = menuCekpointLomba(false); break;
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
  static const uint8_t ikon[] = {IK_CHECK, IK_SAVE, IK_SLIDER, IK_EYE, IK_TRASH};
  static uint8_t kursor = 0;
  char judul[16];
  snprintf(judul, sizeof(judul), "INDEKS %u", idx);
  kursor = 0;

  while (true) {
    int p = listMenu(judul, item, 5, kursor, ikon);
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
  static uint8_t ikon[MAX_INDEKS];
  const char* ptr[MAX_INDEKS];

  while (true) {
    for (uint8_t i = 0; i < MAX_INDEKS; i++) {
      Profil p;
      if (bacaProfil(i + 1, p)) {
        snprintf(label[i], sizeof(label[i]), "%u Kp%.1f B%d", i + 1, p.kp, p.baseSpeed);
        ikon[i] = (aktifIdx == i + 1) ? IK_CHECK : IK_FOLDER;
      } else {
        snprintf(label[i], sizeof(label[i]), "%u (kosong)", i + 1);
        ikon[i] = IK_DOT;
      }
      ptr[i] = label[i];
    }

    char judul[24];
    judulIndeks(judul, sizeof(judul), "INDEKS");
    int p = listMenu(judul, ptr, MAX_INDEKS, kursor, ikon);
    if (p < 0) return;
    if (aksiIndeks(p + 1)) return;
  }
}

void menuSettingSensor() {
  static const char* const item[] = {
    "Parameter Sensor", "Aturan Bit", "Kalibrasi Sensor", "Hapus Kalibrasi"
  };
  static const uint8_t ikon[] = {IK_SENSOR, IK_SLIDER, IK_PLAY, IK_TRASH};
  static uint8_t kursor = 0;
  while (true) {
    int p = listMenu("SETTING SENSOR", item, 4, kursor, ikon);
    if (p < 0) return;
    if (p == 0) editParams("PARAM SENSOR", paramSensor, 4);
    else if (p == 1) menuAturanBit();
    else if (p == 2) kalibrasiSensor();
    else if (konfirmasi("Hapus kalibrasi", "sensor di flash?")) {
      clearCalibration();
      profilBerubah = cekProfilBerubah();
      toast("Kalibrasi dihapus", nullptr, 1000);
    }
  }
}

void menuSettingUmum() {
  static const char* const item[] = {
    "Parameter Umum", "Perangkat", "Reset Rekor", "Reset Setting"
  };
  static const uint8_t ikon[] = {IK_GEAR, IK_INFO, IK_FLAG, IK_TRASH};
  static uint8_t kursor = 0;
  while (true) {
    int p = listMenu("SETTING UMUM", item, 4, kursor, ikon);
    if (p < 0) return;
    if (p == 0) {
      editParams("PARAM UMUM", paramUmum, 3);
    } else if (p == 1) {
      if (editParams("PERANGKAT", paramPerangkat, 2)) terapkanWiFi();
    } else if (p == 2) {
      if (konfirmasi("Hapus semua rekor", "waktu terbaik?")) {
        hapusSemuaRekor();
        toast("Rekor dihapus", nullptr, 900);
      }
    } else if (konfirmasi("Reset setting aktif?", "Indeks tetap aman")) {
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
    "Setting Finish", "Setting Umum", "Aturan Bit",
    "Cekpoint Lomba", "Kelola Indeks"
  };
  static const uint8_t ikon[] = {
    IK_SLIDER, IK_SPEED, IK_SENSOR, IK_ROAD, IK_FLAG, IK_GEAR,
    IK_SENSOR, IK_CHECK, IK_FOLDER
  };
  static uint8_t kursor = 0;

  while (true) {
    int p = listMenu("SETTING LOMBA", item, 9, kursor, ikon);
    if (p < 0) return;

    switch (p) {
      case 0: editParams("SETTING PID",    paramPID,      3); break;
      case 1: editParams("SETTING SPEED",  paramSpeed,    8); break;
      case 2: menuSettingSensor(); break;
      case 3: editParams("LINTASAN",       paramLintasan, 3); break;
      case 4: editParams("SETTING FINISH", paramFinish,   3); break;
      case 5: menuSettingUmum(); break;
      case 6: menuAturanBit(); break;
      case 7: menuCekpointLomba(); break;
      case 8: menuSlotIndeks(); break;
    }
  }
}

// ===================== WIZARD KALIBRASI TOMBOL =====================
void layarWizardTombol(const char* l1, const char* l2, uint16_t adc) {
  display.clearDisplay();
  gambarJudul("SETUP TOMBOL", true);
  teksTengah(l1, 16, 1);
  display.fillRoundRect(6, 27, 116, 22, 4, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  teksTengah(l2, 31, 2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(40, 54);
  display.printf("ADC %4u", adc);
  display.display();
}

void kalibrasiTombol() {
  btnValid = false;

  while (true) {
    uint32_t t0 = millis(), lastDraw = 0, sum = 0, n = 0;
    while (millis() - t0 < 1500) {
      otaService();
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
        otaService();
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
        otaService();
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
    otaService();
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
      gambarJudul("KALIBRASI", true);
      teksTengah("Geser sensor di garis!", 15, 1);
      gambarBarSegmen(6, 26, 116, 10, (int)(el * 100 / CAL_TIME_MS));

      // Kotak status validasi 16 sensor secara live
      for (uint8_t i = 0; i < NUM_SENSOR; i++) {
        int x = 4 + (i % 8) * 15;
        int y = (i < 8) ? 40 : 47;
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
  gambarJudul("KALIBRASI", true);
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
      // Penanda posisi garis di bawah grafik
      int xm = 10 + (int)((int64_t)pos * 105 / POS_MAKS);
      display.fillTriangle(xm, 38, xm - 3, 42, xm + 3, 42, SSD1306_WHITE);

      display.setCursor(6, 45);
      display.printf("POS:%5ld ERR:%+4.1f", (long)pos, (pos - POS_TENGAH) / 1000.0f);
      gambarFooter("OK Mode", nullptr, "BACK");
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

      // Detail tegangan, per-sel, persen & status di kanan
      display.setCursor(38, 16);
      display.printf("VOLT : %.2f V", teganganBaterai);
      display.setCursor(38, 26);
      display.printf("CELL : %.2f V", teganganBaterai / BATT_CELLS);
      display.setCursor(38, 36);
      display.printf("PERSEN: %d %%", persen);

      const char* status = (teganganBaterai < BATT_CUTOFF_V) ? "KRITIS"
                         : (teganganBaterai < BATT_MIN_START_V ? "RENDAH" : "NORMAL");
      display.fillRoundRect(38, 44, 60, 9, 2, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
      display.setCursor(44, 45);
      display.print(status);
      display.setTextColor(SSD1306_WHITE);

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
    int8_t b = getButton();
    if (b == BTN_BACK || b == BTN_OK) return;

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
    display.setCursor(44, 15); display.print("MCU : ESP32");
    display.setCursor(44, 23); display.printf("RAM : %uk", (unsigned)(ESP.getFreeHeap() / 1024));
    display.setCursor(44, 31); display.printf("CAL : %s", kalibrasiValid ? "VALID 16" : "BELUM");
    display.setCursor(44, 39);
    if (aktifIdx > 0) display.printf("IDX : %d%s", aktifIdx, profilBerubah ? "*" : "");
    else              display.print("IDX : DEFAULT");
    display.setCursor(44, 47);
    display.printf("OTA : %s", !wifiAktif ? "OFF" : (otaReady ? "OK" : "WAIT"));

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
    if (otaUpdating) {
      stopMotor();
      break;
    }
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

      const int px[2] = {4, 68};
      const char* nama[2] = {"KIRI", "KANAN"};
      const int nilai[2] = {L, R};
      for (uint8_t m = 0; m < 2; m++) {
        bool aktif = (nilai[m] != 0);
        if (aktif) display.fillRoundRect(px[m], 15, 56, 34, 4, SSD1306_WHITE);
        else       display.drawRoundRect(px[m], 15, 56, 34, 4, SSD1306_WHITE);
        uint16_t fg = aktif ? SSD1306_BLACK : SSD1306_WHITE;
        display.setTextColor(fg);
        display.setCursor(px[m] + (56 - strlen(nama[m]) * 6) / 2, 18);
        display.print(nama[m]);
        display.drawFastHLine(px[m] + 5, 28, 46, fg);
        char nb[8];
        snprintf(nb, sizeof(nb), "%d", nilai[m]);
        display.setTextSize(2);
        display.setCursor(px[m] + (56 - strlen(nb) * 12) / 2, 32);
        display.print(nb);
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
      }
      gambarFooter("TAHAN ARAH=TES  BACK");
      display.display();
    }
    delay(2);
  }
  stopMotor();
}

// ===================== MENU ALAT =====================
void menuAlat() {
  static const char* const item[] = {"Kalibrasi Tombol", "System Info"};
  static const uint8_t ikon[] = {IK_GEAR, IK_INFO};
  static uint8_t kursor = 0;

  while (true) {
    int p = listMenu("ALAT", item, 2, kursor, ikon);
    if (p < 0) return;
    if (p == 0) kalibrasiTombol();
    else if (p == 1) layarSystemInfo();
  }
}

// ===================== TAMPILAN SAAT BERJALAN =====================
void gambarTampilanBerjalan(int32_t pos, float err, int spdNow,
                            int pwmKiri, int pwmKanan, uint32_t elapsedMs, int garis) {
  display.clearDisplay();
  display.setTextSize(1);

  // ---- Header terbalik: RUN, indeks, jumlah garis, waktu ----
  display.fillRect(0, 0, OLED_WIDTH, 12, SSD1306_WHITE);
  gambarIkon(IK_PLAY, 3, 2, 1, SSD1306_BLACK);
  display.setTextColor(SSD1306_BLACK);
  display.setCursor(13, 2);
  display.print("RUN");
  display.setCursor(38, 2);
  display.printf("#%d", aktifIdx);
  display.setCursor(62, 2);
  display.printf("G:%d", garis);
  char tb[12];
  if (elapsedMs < 60000UL) snprintf(tb, sizeof(tb), "%.1fs", elapsedMs / 1000.0f);
  else snprintf(tb, sizeof(tb), "%lu:%02lu", (unsigned long)(elapsedMs / 60000UL),
                (unsigned long)((elapsedMs % 60000UL) / 1000UL));
  display.setCursor(125 - strlen(tb) * 6, 2);
  display.print(tb);
  display.setTextColor(SSD1306_WHITE);

  // ---- Kartu lintasan mini ----
  display.drawRoundRect(2, 13, 34, 24, 3, SSD1306_WHITE);
  display.drawLine(7, 35, 13, 25, SSD1306_WHITE);
  display.drawLine(13, 25, 17, 15, SSD1306_WHITE);
  display.drawLine(23, 35, 27, 25, SSD1306_WHITE);
  display.drawLine(27, 25, 31, 15, SSD1306_WHITE);
  int carX = constrain(16 + ((int)pos - POS_TENGAH) / 2500, 11, 23);
  display.fillRoundRect(carX, 25, 7, 9, 2, SSD1306_WHITE);

  // ---- Speed ----
  display.setCursor(42, 13);
  display.print("SPEED");
  display.setTextSize(2);
  display.setCursor(42, 21);
  display.printf("%d", spdNow);
  display.setTextSize(1);

  // ---- Error + indikator posisi ----
  display.drawFastVLine(87, 13, 24, SSD1306_WHITE);
  display.setCursor(94, 13);
  display.print("ERR");
  display.setCursor(91, 22);
  display.printf("%+.2f", err);
  display.drawRect(91, 31, 31, 6, SSD1306_WHITE);
  float e = constrain(err, -7.5f, 7.5f);
  int ex = 106 + (int)(e * 13.0f / 7.5f);
  display.fillRect(ex - 1, 32, 3, 4, SSD1306_WHITE);

  // ---- PWM aktual kiri/kanan (bar dua arah, titik nol di tengah) ----
  const int pwmVal[2] = {pwmKiri, pwmKanan};
  const char* pwmLbl[2] = {"L", "R"};
  for (uint8_t m = 0; m < 2; m++) {
    int y = 38 + m * 8;
    display.setCursor(3, y);
    display.print(pwmLbl[m]);
    display.drawRect(11, y, 78, 7, SSD1306_WHITE);
    int w = abs(pwmVal[m]) * 37 / 255;
    if (w > 37) w = 37;
    if (w > 0) {
      if (pwmVal[m] >= 0) display.fillRect(50, y + 2, w, 3, SSD1306_WHITE);
      else                display.fillRect(50 - w, y + 2, w, 3, SSD1306_WHITE);
    }
    char nb[8];
    snprintf(nb, sizeof(nb), "%d", pwmVal[m]);
    display.setCursor(125 - strlen(nb) * 6, y);
    display.print(nb);
  }

  // ---- Grafik 16 sensor ----
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    int h = ((uint32_t)normVal[i] * 7U) / 1000U;
    if (h > 7) h = 7;
    int x = 8 + i * 7;
    display.drawRect(x, 54, 5, 9, SSD1306_WHITE);
    if (h > 0) display.fillRect(x + 1, 62 - h, 3, h, SSD1306_WHITE);
  }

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
    display.fillRoundRect(37, 15, 54, 37, 5, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    teksTengah(b, 19, 4);
    display.setTextColor(SSD1306_WHITE);
    gambarFooter("TEKAN TOMBOL = BATAL");
    display.display();

    clearButtonEvents();
    uint32_t t0 = millis();
    while (millis() - t0 < 1000) {
      updateInput();
      if (otaUpdating) {
        stopMotor();
        return;
      }
      if (getButton() != BTN_NONE) {
        toast("Dibatalkan", nullptr, 700);
        return;
      }
      delay(2);
    }
  }

  uint8_t indeksLomba = aktifIdx;
  bool profilBerubahSebelumLari = profilBerubah;
  Profil profilSebelumLari;
  isiProfil(profilSebelumLari);
  PengaturanAlurRun alur = {stopGaris, jarakStop, finishMode, finishDurasi, finishAktif, warnaStart};
  uint8_t checkpointAktif = checkpointPertama();
  bool modeCheckpointSensor = checkpointAktif != 0;
  if (modeCheckpointSensor) terapkanIndeksCheckpoint(checkpointAktif, alur);

  uint8_t lebarMin = jumlahSensorValid() * 3 / 4;
  if (lebarMin < 8) lebarMin = 8;

  float integral = 0;
  float derivFiltered = 0;
  int32_t pos0 = readLinePosition();
  float lastErr = (pos0 - POS_TENGAH) / 1000.0f;
  uint32_t lastRunDisplay = millis();
  // Interval gambar layar saat lari. Satu kali gambar OLED ~25 ms dan memblokir
  // loop PID, jadi semakin jarang semakin stabil. 0 = hanya satu kali di awal.
  uint32_t intervalLayar = (layarLari == 2) ? 250 : (layarLari == 1 ? 1000 : 0);
  int pwmKiriAktual = pwmAktual(baseSpeed, gainKiri);
  int pwmKananAktual = pwmAktual(baseSpeed, gainKanan);
  gambarTampilanBerjalan(pos0, lastErr, baseSpeed,
                          pwmKiriAktual, pwmKananAktual, 0, 0);
  uint32_t tStart = millis();
  uint32_t tPrev = micros();
  uint32_t lostSince = 0, lowSince = 0, lastDbg = 0;

  uint8_t jumlahValid = jumlahSensorValid();
  bool finishArmed = false, finishHitam = false;
  uint32_t finishSejak = 0;
  bool startAreaLock = (warnaStart != 0) && warnaStartPenuh();

  uint16_t polaAwalCheckpoint = modeCheckpointSensor ? maskaCheckpointAktif(checkpointAktif) : 0;
  bool checkpointSudah = modeCheckpointSensor &&
                         polaCheckpointAktif(sensorBitAktif(), polaAwalCheckpoint);
  uint16_t polaCheckpointTerkunci = checkpointSudah ? polaAwalCheckpoint : 0;
  uint32_t checkpointSejak = 0, checkpointOffSejak = 0;

  bool lebarSudah = (sensorAktif >= lebarMin);
  uint32_t lebarSejak = 0, lebarOff = 0;
  int garisKe = 0;
  bool stopArmed = false;
  uint32_t stopAt = 0, lurusSampai = 0, lurusSejak = 0;
  bool tadiPaksa = false;
  bool selesaiNormal = false;   // true bila berhenti karena finish/garis target (bukan error)

  int8_t putar = 0;
  uint32_t putarMulai = 0, sikuBoleh = 0;

  char alasanBuf[24];
  const char* alasan = "Dihentikan (tombol)";

  clearButtonEvents();

  while (true) {
    buttonsUpdate();
    if (otaUpdating) {
      stopMotor();
      alasan = "Upload OTA";
      break;
    }
    if (getButton() != BTN_NONE) break;
    batteryUpdate();

    int32_t pos = readLinePosition();
    if (startAreaLock && !warnaStartPenuh()) startAreaLock = false;
    uint32_t nowMs = millis();
    uint32_t nowU = micros();
    float dt = (nowU - tPrev) / 1000000.0f;
    tPrev = nowU;
    if (dt < 0.0005f) dt = 0.0005f;
    if (dt > 0.05f) dt = 0.05f;

    bool lebar = (sensorAktif >= lebarMin);
    if (modeCheckpointSensor) {
      uint16_t sensorBits = sensorBitAktif();
      if (checkpointSudah) {
        if (!polaCheckpointAktif(sensorBits, polaCheckpointTerkunci)) {
          if (checkpointOffSejak == 0) checkpointOffSejak = nowMs;
          else if (nowMs - checkpointOffSejak >= LEBAR_LEPAS_MS) {
            checkpointSudah = false;
            polaCheckpointTerkunci = 0;
            checkpointOffSejak = 0;
          }
        } else {
          checkpointOffSejak = 0;
        }
      } else if (checkpointAktif != 0) {
        uint16_t pola = maskaCheckpointAktif(checkpointAktif);
        if (polaCheckpointAktif(sensorBits, pola)) {
          if (checkpointSejak == 0) checkpointSejak = nowMs;
          if (nowMs - checkpointSejak >= LEBAR_STABIL_MS) {
            checkpointSudah = true;
            polaCheckpointTerkunci = pola;
            checkpointOffSejak = 0;
            checkpointSejak = 0;
            garisKe++;
            if (lurusPerempatan > 0) lurusSampai = nowMs + lurusPerempatan;

            if (alur.stopGaris > 0 && garisKe >= alur.stopGaris && !stopArmed) {
              stopArmed = true;
              stopAt = nowMs + alur.jarakStop;
            } else {
              uint8_t berikutnya = checkpointBerikutnya(checkpointAktif);
              checkpointAktif = berikutnya;
              if (berikutnya != 0 && terapkanIndeksCheckpoint(berikutnya, alur)) {
                jumlahValid = jumlahSensorValid();
                lebarMin = jumlahValid * 3 / 4;
                if (lebarMin < 8) lebarMin = 8;
                pos = readLinePosition();
                integral = 0;
                derivFiltered = 0;
                lastErr = (pos - POS_TENGAH) / 1000.0f;
                tadiPaksa = true;
              }
            }
          }
        } else {
          checkpointSejak = 0;
        }
      }
    } else if (lebar) {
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
        if (nowMs - tStart >= (uint32_t)finishAktif && !startAreaLock && !kFinish) finishArmed = true;
      } else if (kFinish) {
        finishTahan = true;
        if (finishSejak == 0) {
          finishSejak = nowMs;
          finishHitam = kHitam;
        }
        if (nowMs - finishSejak >= (uint32_t)finishDurasi) {
          alasan = finishHitam ? "Finish: semua hitam" : "Finish: semua putih";
          selesaiNormal = true;
          break;
        }
      } else {
        finishSejak = 0;
      }
    }

    if (stopArmed && (int32_t)(nowMs - stopAt) >= 0) {
      snprintf(alasanBuf, sizeof(alasanBuf), "Selesai: garis ke-%d", garisKe);
      alasan = alasanBuf;
      selesaiNormal = true;
      break;
    }

    bool lurusPaksa = ((int32_t)(lurusSampai - nowMs) > 0) || stopArmed || finishTahan;

    if (belokSiku && !modeBitSensor && putar == 0 && !lurusPaksa && !lebar && garisTerdeteksi &&
        (int32_t)(nowMs - sikuBoleh) >= 0) {
      if (aktifKanan >= SIKU_MIN_SENSOR && aktifKiri <= SIKU_LAWAN_MAKS) {
        putar = +1;
        putarMulai = nowMs + SIKU_MAJU_MS;
      } else if (aktifKiri >= SIKU_MIN_SENSOR && aktifKanan <= SIKU_LAWAN_MAKS) {
        putar = -1;
        putarMulai = nowMs + SIKU_MAJU_MS;
      }
    }

    if (putar != 0) {
      int perintahKiri;
      int perintahKanan;
      if ((int32_t)(nowMs - putarMulai) < 0) {
        perintahKiri = baseSpeed;
        perintahKanan = baseSpeed;
      } else {
        if (putar > 0) {
          perintahKiri = speedPutar;
          perintahKanan = -speedPutar;
        } else {
          perintahKiri = -speedPutar;
          perintahKanan = speedPutar;
        }
      }

      setMotorGain(perintahKiri, perintahKanan);
      pwmKiriAktual = pwmAktual(perintahKiri, gainKiri);
      pwmKananAktual = pwmAktual(perintahKanan, gainKanan);

      if ((int32_t)(nowMs - putarMulai) >= 0) {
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
      if (intervalLayar && nowMs - lastRunDisplay >= intervalLayar) {
        lastRunDisplay = nowMs;
        gambarTampilanBerjalan(pos, (pos - POS_TENGAH) / 1000.0f, baseSpeed,
                                pwmKiriAktual, pwmKananAktual, nowMs - tStart, garisKe);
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

    // Aturan pola bit membandingkan seluruh 16 blok secara persis.
    // Bit 0 adalah S1 (kiri), bit 15 adalah S16 (kanan); 1=aktif dan 0=nonaktif.
    if (modeBitSensor && !lurusPaksa) {
      uint16_t bits = sensorBitAktif();
      bool kiriCocok = polaBitCocok(bits, polaBelokKiri);
      bool kananCocok = polaBitCocok(bits, polaBelokKanan);
      bool lurusCocok = polaBitCocok(bits, polaLurus);
      bool aturanCocok = false;
      int perintahKiri = 0, perintahKanan = 0;

      if (kiriCocok && !kananCocok) {
        perintahKiri = speedBelokKiriKiri;
        perintahKanan = speedBelokKiriKanan;
        aturanCocok = true;
      } else if (kananCocok && !kiriCocok) {
        perintahKiri = speedBelokKananKiri;
        perintahKanan = speedBelokKananKanan;
        aturanCocok = true;
      } else if (!kiriCocok && !kananCocok && lurusCocok) {
        perintahKiri = speedLurusKiri;
        perintahKanan = speedLurusKanan;
        aturanCocok = true;
      }

      if (aturanCocok) {
        integral = 0;
        derivFiltered = 0;
        lastErr = err;
        tadiPaksa = true;
        setMotorGain(perintahKiri, perintahKanan);
        pwmKiriAktual = pwmAktual(perintahKiri, gainKiri);
        pwmKananAktual = pwmAktual(perintahKanan, gainKanan);

        if (intervalLayar && nowMs - lastRunDisplay >= intervalLayar) {
          lastRunDisplay = nowMs;
          int speedTampil = (abs(pwmKiriAktual) + abs(pwmKananAktual)) / 2;
          gambarTampilanBerjalan(pos, err, speedTampil,
                                  pwmKiriAktual, pwmKananAktual, nowMs - tStart, garisKe);
        }
        continue;
      }
    }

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
    pwmKiriAktual = pwmAktual(kiri, gainKiri);
    pwmKananAktual = pwmAktual(kanan, gainKanan);

    if (intervalLayar && nowMs - lastRunDisplay >= intervalLayar) {
      lastRunDisplay = nowMs;
      gambarTampilanBerjalan(pos, err, (int)spd,
                              pwmKiriAktual, pwmKananAktual, nowMs - tStart, garisKe);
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

  // Indeks CP hanya berlaku selama lari; kembalikan setting aktif setelah selesai.
  terapkanProfil(profilSebelumLari, true, false);
  aktifIdx = indeksLomba;
  profilBerubah = profilBerubahSebelumLari;

  // Rekor waktu terbaik per indeks (hanya bila selesai normal di finish/garis target)
  float rekor = bacaRekor(indeksLomba);
  bool rekorBaru = false;
  if (selesaiNormal && detik >= 1.0f && (rekor <= 0.0f || detik < rekor)) {
    tulisRekor(indeksLomba, detik);
    rekor = detik;
    rekorBaru = true;
  }

  // Ringkasan Berhenti
  tungguLepas();
  judulIndeks(judul, sizeof(judul), "BERHENTI");
  display.clearDisplay();
  gambarJudul(judul, true);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  teksTengah(alasan, 13, 1);

  char tb[16];
  snprintf(tb, sizeof(tb), "%.2fs", detik);
  teksTengah(tb, 21, 2);

  char gb[28];
  snprintf(gb, sizeof(gb), "Garis:%d  Bat:%.1fV", garisKe, teganganBaterai);
  teksTengah(gb, 38, 1);

  char rb[28];
  if (rekorBaru)      snprintf(rb, sizeof(rb), "** REKOR BARU! **");
  else if (rekor > 0) snprintf(rb, sizeof(rb), "TERBAIK: %.2fs", rekor);
  else                snprintf(rb, sizeof(rb), "TERBAIK: -");
  teksTengah(rb, 47, 1);

  gambarFooter("TEKAN TOMBOL = MENU");
  display.display();

  while (getButton() == BTN_NONE) {
    updateInput();
    delay(2);
  }
}

// ===================== SETUP & LOOP =====================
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
  loadKonfigurasiCheckpoint();
  bool kalOk = loadCalibration();
  kalibrasiValid = kalOk && (jumlahSensorValid() >= MIN_SENSOR_VALID);
  btnValid = loadTombol();

  if (aktifIdx > 0) {
    Profil t;
    if (!bacaProfil(aktifIdx, t)) aktifIdx = 0;
  }
  profilBerubah = cekProfilBerubah();

  // Koneksi Wi-Fi non-blocking supaya robot tetap boot tanpa jaringan.
  // (Bisa dimatikan lewat Setting Umum > Perangkat > Wi-Fi OTA.)
  terapkanWiFi();

  uint32_t t0 = millis();
  while (millis() - t0 < WAKTU_AVERAGE_MS + 20) {
    otaService();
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
  int p = menuKarusel(kursor);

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
    case 5: menuCekpointLomba(); break;
    case 6: menuAlat();      break;
    default: break;
  }
}
