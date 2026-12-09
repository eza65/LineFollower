/*
  =====================================================================
  LINE FOLLOWER 16 SENSOR + MENU OLED   (ESP32, Arduino-ESP32 Core 3.x)
  =====================================================================
  Digabung dari sketch uji yang sudah berjalan di robot:
    Motor.ino              -> driver motor (PWM 20 kHz, 8 bit)
    oLED.ino               -> OLED SSD1306 128x64 I2C (Adafruit)
    Voltage.ino            -> sensor tegangan baterai (pembagi 4k7 / 1k)
    SensorLineFollower.ino -> sensor 16 channel + CD4067 + kalibrasi di flash

  Library: Adafruit GFX, Adafruit SSD1306
           (Wire dan Preferences sudah bawaan ESP32)

  TOMBOL:
    6 tombol dibaca lewat 1 pin ADC (tangga resistor) di BTN_PIN.
    Nilai ADC tiap tombol dipelajari lewat wizard di OLED lalu disimpan
    di flash, jadi tidak perlu mengisi angka resistor / ADC manual.

  MENU UTAMA
    START             jalan mengikuti garis (tombol apa saja = STOP)
    Indeks Lomba      10 slot setting (PID, speed, lintasan) yang bisa
                      disimpan / dipakai / dihapus
    Kalibrasi Sensor  geser sensor 5 detik, hasil disimpan di flash
    Setting PID       Kp, Ki, Kd
    Setting Speed     speed dasar / maks / min, gain motor kiri / kanan
    Setting Sensor    warna garis, ambang garis / noise / aktif
    Setting Lintasan  fitur khusus lintasan (lihat di bawah)
    Setting Finish    berhenti otomatis di finish (semua sensor hitam / putih)
    Setting Umum      tunda start, timeout garis hilang,
                      cek baterai, debug serial
    Lihat Sensor      bar 16 sensor + posisi garis (NRM / RAW)
    Baterai           tegangan + persen seluruh paket 3S (0-12.6 V)
    Tes Motor         tahan tombol arah untuk memutar motor
    Alat              kalibrasi ulang tombol, hapus kalibrasi, reset setting

  FUNGSI TOMBOL
    ATAS / BAWAH : pilih          OK      : masuk / pilih
    KIRI / KANAN : ubah nilai     KEMBALI : keluar (nilai otomatis tersimpan)
    (tahan KIRI / KANAN = nilai berubah makin cepat)

  KONTROL PID
    error = (posisi - 7500) / 1000  -> satuan "jarak antar sensor" (+-7.5)
    koreksi = Kp*error + Ki*integral + Kd*turunan   (PWM 0-255)
    motor kiri  = speed + koreksi
    motor kanan = speed - koreksi

  FITUR LINTASAN (menu "Setting Lintasan")
    Default: slow belok 30%, timeout garis hilang 1200 ms; fitur lain OFF.
    Slow Belok (%)   speed turun otomatis saat error besar (tikungan)
    Turbo Lurus      tambahan speed (PWM) setelah lurus >250 ms
    Tahan Lurus ms   garis hilang -> tetap lurus sekian ms (garis putus-putus)
    Lurus Perempat.  garis lebar (>= 3/4 sensor hitam) -> lurus sekian ms
    Stop Garis Ke-   berhenti di garis lebar ke-N (garis finish)
    Jarak Stop ms    setelah garis ke-N, maju sekian ms baru berhenti
    Belok Siku       belokan 90 derajat -> putar di tempat
    Speed Putar      kecepatan putar saat belok siku

  FINISH (menu "Setting Finish")
    Stop di Warna   OFF / HITAM / PUTIH / KEDUA  (hitam & putih = warna lantai
                    sebenarnya, bukan relatif terhadap garis)
    Durasi (ms)     kondisi harus bertahan sekian ms sebelum robot berhenti
    Mulai Cek (ms)  pengecekan baru aktif setelah robot jalan sekian ms DAN
                    sudah pernah melihat kondisi normal (supaya kotak start
                    tidak dianggap finish)
    Selama kondisi finish terbaca, robot tetap lurus.

  INDEKS LOMBA
    Slot 1-10 menyimpan SEMUA setting lintasan:
      PID (Kp, Ki, Kd)
      Speed (dasar, maks, min, gain motor kiri / kanan)
      Sensor (warna garis, ambang garis / noise / aktif, + DATA KALIBRASI)
      Lintasan (semua isi menu Setting Lintasan)
      Finish (warna, durasi, mulai cek)
      Umum (tunda start, timeout garis hilang)
    (Cek baterai & debug serial tidak ikut, karena bukan setting lintasan.)
    Tanda [N] di judul = indeks aktif, [N*] = sudah diubah dari isi slot
    (termasuk jika sensor dikalibrasi ulang).
    "Lihat isi" di menu slot menampilkan semua nilai yang tersimpan.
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
  const char* const* opsi;      // untuk P_ENUM
  const char* nolTeks;          // teks yang ditampilkan jika nilai = 0 (boleh nullptr)
};

// ===================== PIN: MOTOR (dari Motor.ino) =====================
//Kanan
#define M1_FI 17
#define M1_BI 18

//Kiri
#define M2_FI 4
#define M2_BI 16

#define PWM_FREQ 20000
#define PWM_RESOLUTION 8

// ===================== OLED (dari oLED.ino) =====================
#define OLED_WIDTH  128
#define OLED_HEIGHT 64
#define OLED_SDA 21
#define OLED_SCL 22
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);

// ===================== BATERAI (dari Voltage.ino) =====================
#define BATTERY_PIN 13

const float R1 = 4700.0;  // 4.7k ohm
const float R2 = 1000.0;  // 1k ohm
const float FAKTOR_DIVIDER = (R1 + R2) / R2;

const unsigned long WAKTU_AVERAGE_MS = 100;   // rata-rata pembacaan
float calibrationFactor = 0.9933333;          // faktor kalibrasi
float teganganBaterai = 0.0;

#define BATT_CELLS        3                       // LiPo 3S
#define BATT_V_PENUH      12.6f                   // 100% untuk seluruh paket 3S
#define BATT_V_KOSONG     9.0f                    // 0% pada skala yang diminta: 0-12.6 V
#define BATT_MIN_START_V  (3.3f * BATT_CELLS)     // di bawah ini START ditolak
#define BATT_CUTOFF_V     (3.0f * BATT_CELLS)     // di bawah ini (>1 detik) robot berhenti

// ===================== TOMBOL (1 pin ADC, tangga resistor) =====================
// GPIO36 = input-only, ADC1. Tangga resistor harus memberi level berbeda untuk 6 tombol.
#define BTN_PIN 36

#define NUM_BTN           6
#define BTN_DEBOUNCE_MS   25
#define BTN_REPEAT_DELAY  450     // tahan > 450 ms -> mulai auto-repeat (tombol panah)
#define BTN_REPEAT_MS     90
#define BTN_LEARN_DELTA   150     // selisih ADC dari kondisi idle agar dianggap ditekan
#define BTN_GAP_MIN       60      // jarak minimal antar nilai ADC tombol

const char* const NAMA_TOMBOL[NUM_BTN] = {
  "ATAS", "BAWAH", "KIRI (-)", "KANAN (+)", "OK", "KEMBALI"
};

// ===================== SENSOR 16 CHANNEL (dari SensorLineFollower.ino) =====================
const uint8_t PIN_SIG = 27;
const uint8_t PIN_S0  = 32;
const uint8_t PIN_S1  = 33;
const uint8_t PIN_S2  = 25;
const uint8_t PIN_S3  = 26;
const uint8_t PIN_EN  = 14;

const uint8_t NUM_SENSOR = 16;
const uint8_t SELECT_PINS[4] = {PIN_S0, PIN_S1, PIN_S2, PIN_S3};

// Urutan sensor -> channel mux. Sensor 0 = sisi kiri robot.
const uint8_t CHANNEL_MAP[NUM_SENSOR] = {
  15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0
};

#define ADC_ATTEN       ADC_6db
#define SAMPLES         4      // jumlah sampel per pembacaan (rata-rata)
#define SETTLE_US       60     // waktu tunggu setelah ganti channel (us)
#define CAL_TIME_MS     5000   // lama kalibrasi
#define MIN_RANGE       30     // selisih max-min minimal agar sensor dianggap valid
#define MIN_SENSOR_VALID 8     // minimal sensor valid agar kalibrasi dianggap layak
#define NVS_NAMESPACE   "linesensor"

#define POS_TENGAH      ((NUM_SENSOR - 1) * 1000 / 2)   // 7500
#define POS_MAKS        ((NUM_SENSOR - 1) * 1000)       // 15000

// ===================== STRUKTUR SLOT INDEKS LOMBA =====================
// Format versi 2 (belum ada finish) -- hanya untuk membaca slot lama
struct ProfilV2 {
  uint8_t  magic;
  uint8_t  versi;
  uint8_t  punyaKal;          // 1 = data kalibrasi sensor ikut tersimpan
  uint8_t  cadangan;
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

// Format slot lama versi 3, dipertahankan untuk migrasi otomatis.
struct ProfilV3 {
  uint8_t  magic;
  uint8_t  versi;
  uint8_t  punyaKal;          // 1 = data kalibrasi sensor ikut tersimpan
  uint8_t  cadangan;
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

// Isi satu slot indeks lomba (disimpan utuh ke flash) -- format versi 4.
struct Profil {
  uint8_t  magic;
  uint8_t  versi;
  uint8_t  punyaKal;
  uint8_t  cadangan;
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

// Format lama (versi 1) -- hanya untuk membaca slot yang sudah tersimpan sebelumnya
struct ProfilV1 {
  uint8_t magic;
  uint8_t versi;
  int16_t baseSpeed, maxSpeed, minSpeed;
  int16_t startDelay, lostTimeout, lineHitam;
  int16_t slowBelok, turbo, tahanLurus, lurusPerempatan;
  int16_t stopGaris, jarakStop, belokSiku, speedPutar;
  float   kp, ki, kd;
};

// ===================== PARAMETER FITUR LINTASAN (boleh diubah di kode) =====================
#define LEBAR_STABIL_MS   25      // garis lebar harus terbaca stabil selama ini agar dihitung
#define LEBAR_LEPAS_MS    80      // garis lebar harus hilang selama ini agar bisa dihitung lagi
#define SLOW_ERR_PENUH    4.0f    // error (jarak antar sensor) di mana pengurangan speed mencapai maksimum
#define SLOW_DERIV_PENUH  18.0f   // perubahan arah cepat (sensor/detik) untuk respons pola zig-zag
#define TURBO_ERR_MAKS    0.6f    // error di bawah ini dianggap "lurus"
#define TURBO_WAKTU_MS    250     // lama lurus sebelum turbo aktif
#define SIKU_MIN_SENSOR   5       // sensor aktif di satu sisi agar dianggap belokan siku
#define SIKU_LAWAN_MAKS   2       // sensor aktif maksimum di sisi lawan
#define SIKU_MAJU_MS      0       // maju sebentar sebelum memutar (naikkan jika roda belum sampai sudut)
#define SIKU_MIN_MS       60      // putar minimal sekian ms sebelum boleh selesai
#define SIKU_MAKS_MS      700     // batas waktu putar (pengaman)
#define SIKU_JEDA_MS      300     // jeda sebelum belok siku bisa terpicu lagi
#define DERIV_FILTER_ALPHA 0.35f  // low-pass turunan PID untuk mengurangi jitter pembacaan sensor

#define FINISH_TOLERANSI  1       // "semua sensor" boleh kurang sekian sensor (sensor rusak / noise)

#define MAX_INDEKS        10
#define PROFIL_MAGIC      0xA5
#define PROFIL_VERSI      4
#define SETTINGS_VERSION  2

// ===================== VARIABEL GLOBAL =====================
Preferences prefs;

// --- sensor ---
uint16_t rawVal[NUM_SENSOR];
uint16_t calMin[NUM_SENSOR];
uint16_t calMax[NUM_SENSOR];
uint16_t normVal[NUM_SENSOR];   // 0 - 1000 (1000 = paling "garis")
int32_t  lastPosition = POS_TENGAH;
bool     garisTerdeteksi = false;
bool     kalibrasiValid = false;
uint8_t  sensorAktif = 0;       // jumlah sensor di atas garis (nilai > 500)
uint8_t  aktifKiri = 0;         // sensor 0..7
uint8_t  aktifKanan = 0;        // sensor 8..15

// --- setting (disimpan di flash) ---
float kp = 25.0f, ki = 0.0f, kd = 1.0f;
int   baseSpeed = 130;     // awal konservatif untuk tuning lintasan
int   maxSpeed  = 220;     // membatasi lonjakan PWM saat koreksi besar
int   minSpeed  = 0;       // -255..255 (negatif = roda boleh mundur saat belok tajam)
int   startDelay = 3;      // detik
int   lostTimeout = 1200;  // ms sebelum robot berhenti jika garis benar-benar hilang
int   lineHitam = 1;       // 1 = garis hitam di lantai putih, 0 = garis putih di lantai hitam
int   cekBaterai = 1;      // 1 = tolak START & stop otomatis jika baterai lemah
int   debugSerial = 0;     // 1 = kirim error / PWM ke Serial saat jalan (untuk Serial Plotter)

// --- setting lintasan ---
int   slowBelok = 35;       // % pengurangan speed saat tikungan/zig-zag
int   turbo = 0;            // +PWM saat lurus lama (0 = off)
int   tahanLurus = 0;       // ms tetap lurus saat garis hilang (0 = off)
int   lurusPerempatan = 0;  // ms tetap lurus setelah garis lebar (0 = off)
int   stopGaris = 0;        // berhenti di garis lebar ke-N (0 = off)
int   jarakStop = 0;        // ms maju setelah garis ke-N sebelum berhenti
int   belokSiku = 0;        // 1 = putar di tempat pada belokan 90 derajat
int   speedPutar = 130;     // PWM saat memutar

// --- setting speed tambahan & sensor ---
int   gainKiri = 100;       // % pengali PWM motor kiri (penyeimbang motor)
int   gainKanan = 100;      // % pengali PWM motor kanan
int   ambangGaris = 300;    // nilai sensor (0-1000) di atas ini = garis terdeteksi
int   ambangNoise = 50;     // nilai di bawah ini diabaikan saat menghitung posisi
int   ambangAktif = 500;    // nilai di atas ini = sensor dianggap "aktif" (garis lebar, belok siku, tampilan)

// --- finish ---
int   finishMode = 0;       // 0 = OFF, 1 = semua HITAM, 2 = semua PUTIH, 3 = keduanya
int   finishDurasi = 150;   // ms kondisi harus bertahan
int   finishAktif = 1000;   // ms setelah start, baru mulai dicek

// --- indeks lomba ---
int   aktifIdx = 0;         // 0 = belum ada indeks aktif
bool  profilBerubah = false;

// --- tombol ---
uint16_t btnAdc[NUM_BTN];
uint16_t btnIdle = 0;
uint16_t btnTol = 100;
bool     btnValid = false;
int8_t   btnCand = BTN_NONE;
int8_t   btnStable = BTN_NONE;
int8_t   btnEvent = BTN_NONE;
uint32_t btnCandSince = 0, btnPressedAt = 0, btnLastRepeat = 0;
uint16_t btnRepeatCount = 0;

int32_t absl(int32_t v) { return v < 0 ? -v : v; }

// ===================== MOTOR (dari Motor.ino) =====================
void stopMotor1() {
  ledcWrite(M1_FI, 0);
  ledcWrite(M1_BI, 0);
}

void stopMotor2() {
  ledcWrite(M2_FI, 0);
  ledcWrite(M2_BI, 0);
}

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

// Motor 1 = kanan, Motor 2 = kiri. Nilai bertanda: + maju, - mundur.
void setMotor(int kiri, int kanan) {
  if (kiri >= 0)  motor2Maju(kiri);   else motor2Mundur(-kiri);
  if (kanan >= 0) motor1Maju(kanan);  else motor1Mundur(-kanan);
}

void stopMotor() {
  stopMotor1();
  stopMotor2();
}

// Seperti setMotor(), tetapi dikali gain kiri / kanan (untuk menyeimbangkan motor).
void setMotorGain(int kiri, int kanan) {
  setMotor(kiri * gainKiri / 100, kanan * gainKanan / 100);
}

// ===================== BATERAI (dari Voltage.ino, versi non-blocking) =====================
// Rumus, pembagi, dan faktor kalibrasi sama dengan Voltage.ino. Bedanya: jendela
// rata-rata 100 ms dikumpulkan sedikit-sedikit tiap dipanggil, jadi tidak menahan loop.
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

// Persen paket 3S: linear sesuai permintaan, 0 V = 0% dan 12.6 V = 100%.
int persenBaterai(float v) {
  float p = (v - BATT_V_KOSONG) * 100.0f / (BATT_V_PENUH - BATT_V_KOSONG);
  return constrain((int)(p + 0.5f), 0, 100);
}

// ===================== FUNGSI MUX (dari SensorLineFollower.ino) =====================
void muxEnable(bool on) {
  digitalWrite(PIN_EN, on ? LOW : HIGH);   // EN aktif LOW
}

void muxSelect(uint8_t ch) {
  for (uint8_t b = 0; b < 4; b++) {
    digitalWrite(SELECT_PINS[b], (ch >> b) & 0x01);
  }
}

uint16_t readChannel(uint8_t ch) {
  muxSelect(ch);
  delayMicroseconds(SETTLE_US);
  analogRead(PIN_SIG);                     // pembacaan dummy agar sampling capacitor ADC stabil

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

// ===================== PENYIMPANAN KALIBRASI SENSOR (FLASH) =====================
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
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    Serial.println(F("Gagal membuka memori untuk menyimpan kalibrasi!"));
    return;
  }
  prefs.putUInt("sig", calSignature());
  prefs.putBytes("calMin", calMin, sizeof(calMin));
  prefs.putBytes("calMax", calMax, sizeof(calMax));
  prefs.end();
  Serial.println(F("Kalibrasi disimpan ke memori flash."));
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
  Serial.println(F("Kalibrasi tersimpan dihapus."));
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
                  sensorValid(i) ? "" : "   <-- rentang kecil, cek sensor!");
  }
}

// ===================== NORMALISASI & POSISI (dari SensorLineFollower.ino) =====================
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
    // Fotodioda + pull-up: nilai tinggi = hitam. Untuk garis putih, nilai dibalik.
    normVal[i] = lineHitam ? v : (1000 - v);
  }
}

// Mengembalikan posisi garis 0 .. 15000 (tengah = 7500)
// Sekaligus mengisi: garisTerdeteksi, sensorAktif, aktifKiri, aktifKanan.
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
    if (v > ambangNoise) {                 // abaikan noise kecil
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
    // garis hilang: tahan di sisi terakhir terlihat
    lastPosition = (lastPosition < POS_TENGAH) ? 0 : POS_MAKS;
  } else {
    lastPosition = weighted / total;
  }
  return lastPosition;
}

// ===================== SETTING AKTIF (FLASH) =====================
void setDefaults() {
  kp = 25.0f; ki = 0.0f; kd = 1.0f;
  baseSpeed = 130; maxSpeed = 220; minSpeed = 0;
  startDelay = 3;
  lostTimeout = 1200;
  lineHitam = 1;
  cekBaterai = 1;
  debugSerial = 0;
  slowBelok = 35; turbo = 0; tahanLurus = 0; lurusPerempatan = 0;
  stopGaris = 0; jarakStop = 0; belokSiku = 0; speedPutar = 130;
  gainKiri = 100; gainKanan = 100;
  ambangGaris = 300; ambangNoise = 50; ambangAktif = 500;
  finishMode = 0; finishDurasi = 150; finishAktif = 1000;
}

void saveSettings() {
  if (!prefs.begin("lfset", false)) return;
  prefs.putUShort("cfgver", SETTINGS_VERSION);
  prefs.putFloat("kp", kp);
  prefs.putFloat("ki", ki);
  prefs.putFloat("kd", kd);
  prefs.putInt("base", baseSpeed);
  prefs.putInt("maks", maxSpeed);
  prefs.putInt("min", minSpeed);
  prefs.putInt("tunda", startDelay);
  prefs.putInt("hilang", lostTimeout);
  prefs.putInt("hitam", lineHitam);
  prefs.putInt("cekbat", cekBaterai);
  prefs.putInt("dbg", debugSerial);
  prefs.putInt("slow", slowBelok);
  prefs.putInt("turbo", turbo);
  prefs.putInt("tahan", tahanLurus);
  prefs.putInt("lurusp", lurusPerempatan);
  prefs.putInt("stopg", stopGaris);
  prefs.putInt("jarak", jarakStop);
  prefs.putInt("siku", belokSiku);
  prefs.putInt("putar", speedPutar);
  prefs.putInt("gkiri", gainKiri);
  prefs.putInt("gkanan", gainKanan);
  prefs.putInt("ambg", ambangGaris);
  prefs.putInt("ambn", ambangNoise);
  prefs.putInt("amba", ambangAktif);
  prefs.putInt("fmode", finishMode);
  prefs.putInt("fdur", finishDurasi);
  prefs.putInt("faktif", finishAktif);
  prefs.putInt("aktif", aktifIdx);
  prefs.end();
}

void loadSettings() {
  if (!prefs.begin("lfset", false)) return;
  if (prefs.getUShort("cfgver", 0) != SETTINGS_VERSION) {
    prefs.end();
    setDefaults();
    saveSettings();
    Serial.println(F("Setting awal baru diterapkan; profil indeks lomba tetap tersimpan."));
    return;
  }
  kp = prefs.getFloat("kp", kp);
  ki = prefs.getFloat("ki", ki);
  kd = prefs.getFloat("kd", kd);
  baseSpeed = prefs.getInt("base", baseSpeed);
  maxSpeed = prefs.getInt("maks", maxSpeed);
  minSpeed = prefs.getInt("min", minSpeed);
  startDelay = prefs.getInt("tunda", startDelay);
  lostTimeout = prefs.getInt("hilang", lostTimeout);
  lineHitam = prefs.getInt("hitam", lineHitam);
  cekBaterai = prefs.getInt("cekbat", cekBaterai);
  debugSerial = prefs.getInt("dbg", debugSerial);
  slowBelok = prefs.getInt("slow", slowBelok);
  turbo = prefs.getInt("turbo", turbo);
  tahanLurus = prefs.getInt("tahan", tahanLurus);
  lurusPerempatan = prefs.getInt("lurusp", lurusPerempatan);
  stopGaris = prefs.getInt("stopg", stopGaris);
  jarakStop = prefs.getInt("jarak", jarakStop);
  belokSiku = prefs.getInt("siku", belokSiku);
  speedPutar = prefs.getInt("putar", speedPutar);
  gainKiri = prefs.getInt("gkiri", gainKiri);
  gainKanan = prefs.getInt("gkanan", gainKanan);
  ambangGaris = prefs.getInt("ambg", ambangGaris);
  ambangNoise = prefs.getInt("ambn", ambangNoise);
  ambangAktif = prefs.getInt("amba", ambangAktif);
  finishMode = prefs.getInt("fmode", finishMode);
  finishDurasi = prefs.getInt("fdur", finishDurasi);
  finishAktif = prefs.getInt("faktif", finishAktif);
  aktifIdx = prefs.getInt("aktif", 0);
  prefs.end();

  // jaga-jaga jika isi flash tidak wajar
  baseSpeed = constrain(baseSpeed, 0, 255);
  maxSpeed = constrain(maxSpeed, 0, 255);
  minSpeed = constrain(minSpeed, -255, 255);
  startDelay = constrain(startDelay, 0, 10);
  lostTimeout = constrain(lostTimeout, 0, 5000);
  lineHitam = constrain(lineHitam, 0, 1);
  cekBaterai = constrain(cekBaterai, 0, 1);
  debugSerial = constrain(debugSerial, 0, 1);
  slowBelok = constrain(slowBelok, 0, 80);
  turbo = constrain(turbo, 0, 100);
  tahanLurus = constrain(tahanLurus, 0, 1000);
  lurusPerempatan = constrain(lurusPerempatan, 0, 500);
  stopGaris = constrain(stopGaris, 0, 9);
  jarakStop = constrain(jarakStop, 0, 1000);
  belokSiku = constrain(belokSiku, 0, 1);
  speedPutar = constrain(speedPutar, 0, 255);
  gainKiri = constrain(gainKiri, 50, 120);
  gainKanan = constrain(gainKanan, 50, 120);
  ambangGaris = constrain(ambangGaris, 100, 800);
  ambangNoise = constrain(ambangNoise, 0, 200);
  ambangAktif = constrain(ambangAktif, 200, 800);
  finishMode = constrain(finishMode, 0, 3);
  finishDurasi = constrain(finishDurasi, 0, 1000);
  finishAktif = constrain(finishAktif, 0, 10000);
  aktifIdx = constrain(aktifIdx, 0, MAX_INDEKS);
}

// ===================== INDEKS LOMBA (10 SLOT DI FLASH) =====================
void isiProfil(Profil& p) {
  memset(&p, 0, sizeof(p));
  p.magic = PROFIL_MAGIC;
  p.versi = PROFIL_VERSI;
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
  if (kalibrasiValid) {                       // kalibrasi sensor ikut disimpan di slot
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

  if (p.punyaKal && terapkanKalibrasi) {       // pakai juga kalibrasi sensor milik slot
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
  } else if (len == sizeof(ProfilV3)) {       // migrasi format sebelumnya
    ProfilV3 o;
    prefs.getBytes(key, &o, sizeof(ProfilV3));
    if (o.magic == PROFIL_MAGIC && o.versi == 3) {
      memset(&p, 0, sizeof(p));
      p.magic = PROFIL_MAGIC;
      p.versi = PROFIL_VERSI;
      p.punyaKal = o.punyaKal;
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
  } else if (len == sizeof(ProfilV2)) {       // slot versi 2 (belum ada finish)
    ProfilV2 o;
    prefs.getBytes(key, &o, sizeof(ProfilV2));
    if (o.magic == PROFIL_MAGIC && o.versi == 2) {
      memset(&p, 0, sizeof(p));
      p.magic = PROFIL_MAGIC;
      p.versi = PROFIL_VERSI;
      p.punyaKal = o.punyaKal;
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
  } else if (len == sizeof(ProfilV1)) {       // slot lama (tanpa sensor & gain): diubah ke format baru
    ProfilV1 o;
    prefs.getBytes(key, &o, sizeof(ProfilV1));
    if (o.magic == PROFIL_MAGIC && o.versi == 1) {
      memset(&p, 0, sizeof(p));
      p.magic = PROFIL_MAGIC;
      p.versi = PROFIL_VERSI;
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

// true jika setting sekarang berbeda dengan isi slot indeks aktif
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

// Membuat judul "DASAR", "DASAR [3]" atau "DASAR [3*]" (* = setting sudah diubah dari slot)
void judulIndeks(char* buf, size_t n, const char* dasar) {
  if (aktifIdx > 0) snprintf(buf, n, "%s [%d%s]", dasar, aktifIdx, profilBerubah ? "*" : "");
  else              snprintf(buf, n, "%s", dasar);
}

// ===================== TOMBOL (ADC ladder) =====================
uint16_t bacaAdcTombol() {
  uint32_t s = 0;
  for (uint8_t i = 0; i < 4; i++) s += analogRead(BTN_PIN);
  return s / 4;
}

// Jarak terkecil antara dua nilai ADC (termasuk nilai idle).
uint16_t gapTombolTerkecil() {
  uint16_t v[NUM_BTN + 1];
  for (uint8_t i = 0; i < NUM_BTN; i++) v[i] = btnAdc[i];
  v[NUM_BTN] = btnIdle;

  for (uint8_t i = 1; i <= NUM_BTN; i++) {          // urutkan (insertion sort)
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

// Tombol terdekat dengan nilai ADC (atau BTN_NONE jika tidak ada yang ditekan).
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

// Dipanggil terus-menerus. Menghasilkan 1 event per penekanan (+ auto-repeat tombol panah).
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

void clearButtonEvents() {
  btnEvent = BTN_NONE;
}

// ===================== INPUT UMUM =====================
void cekSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'p' || c == 'P') {
      printCalibration();
      Serial.printf("Kp=%.2f Ki=%.2f Kd=%.2f | speed dasar=%d maks=%d min=%d | indeks aktif=%d\n",
                    kp, ki, kd, baseSpeed, maxSpeed, minSpeed, aktifIdx);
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

// ===================== TAMPILAN OLED: HELPER =====================
void teksTengah(const char* s, int y, uint8_t size) {
  display.setTextSize(size);
  int w = strlen(s) * 6 * size;
  display.setCursor((OLED_WIDTH - w) / 2, y);
  display.print(s);
  display.setTextSize(1);
}

void gambarJudul(const char* judul, bool tampilVolt) {
  display.fillRect(0, 0, OLED_WIDTH, 12, SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextColor(SSD1306_BLACK);
  display.setCursor(4, 2);
  display.print(judul);
  if (tampilVolt) {
    float level = constrain(teganganBaterai / BATT_V_PENUH, 0.0f, 1.0f);
    int fill = (int)(8.0f * level + 0.5f);
    display.drawRoundRect(110, 2, 14, 8, 2, SSD1306_BLACK);
    display.fillRect(124, 4, 2, 4, SSD1306_BLACK);
    if (fill > 0) display.fillRect(112, 4, fill, 4, SSD1306_BLACK);
  }
  display.drawFastHLine(0, 11, OLED_WIDTH, SSD1306_BLACK);
  display.setTextColor(SSD1306_WHITE);
}

// Baris ke-r (0..3) pada daftar. Nilai (opsional) rata kanan.
void gambarBaris(uint8_t r, bool terpilih, const char* label, const char* nilai) {
  int y = 13 + r * 10;
  if (terpilih) {
    display.fillRoundRect(1, y - 1, 123, 10, 2, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.fillTriangle(3, y + 1, 3, y + 7, 7, y + 4, SSD1306_BLACK);
  } else {
    display.setTextColor(SSD1306_WHITE);
  }
  display.setCursor(terpilih ? 9 : 5, y);
  display.print(label);
  if (nilai) {
    display.setCursor(121 - strlen(nilai) * 6, y);
    display.print(nilai);
  }
  display.setTextColor(SSD1306_WHITE);
}

void gambarScrollbar(uint8_t n, uint8_t top) {
  const uint8_t visibleRows = 4;
  if (n <= visibleRows) return;
  const int trackY = 13;
  const int trackH = 40;
  int thumbH = trackH * visibleRows / n;
  if (thumbH < 5) thumbH = 5;
  int y = trackY + (trackH - thumbH) * top / (n - visibleRows);
  display.drawRoundRect(126, trackY, 2, trackH, 1, SSD1306_WHITE);
  display.fillRoundRect(125, y, 4, thumbH, 1, SSD1306_WHITE);
}

void gambarFooter(const char* teks) {
  display.drawFastHLine(0, 55, OLED_WIDTH, SSD1306_WHITE);
  int w = strlen(teks) * 6;
  display.setCursor((OLED_WIDTH - w) / 2, 56);
  display.print(teks);
}

void toast(const char* l1, const char* l2, uint16_t ms) {
  display.clearDisplay();
  display.drawRoundRect(3, 7, 122, 50, 5, SSD1306_WHITE);
  display.drawFastHLine(12, 15, 104, SSD1306_WHITE);
  if (l2) {
    teksTengah(l1, 21, 1);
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
  display.drawRoundRect(3, 5, 122, 54, 5, SSD1306_WHITE);
  display.fillRoundRect(4, 6, 120, 12, 3, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  teksTengah("KONFIRMASI", 8, 1);
  display.setTextColor(SSD1306_WHITE);
  teksTengah(l1, 23, 1);
  teksTengah(l2, 33, 1);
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

// ===================== MENU DAFTAR =====================
// Mengembalikan indeks item yang dipilih (OK), atau -1 jika KEMBALI.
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

    if (redraw || millis() - lastDraw > 400) {   // refresh berkala agar tegangan di judul ikut update
      redraw = false;
      lastDraw = millis();
      display.clearDisplay();
      gambarJudul(judul, true);
      for (uint8_t r = 0; r < visibleRows && top + r < n; r++) {
        gambarBaris(r, (top + r) == kursor, item[top + r], nullptr);
      }
      gambarScrollbar(n, top);
      gambarFooter("UP/DN PILIH   OK=BUKA");
      display.display();
    }
    delay(2);
  }
}

// ===================== EDITOR PARAMETER =====================
const char* const OPSI_ONOFF[] = {"OFF", "ON"};
const char* const OPSI_GARIS[] = {"PUTIH", "HITAM"};
const char* const OPSI_FINISH[] = {"OFF", "HITAM", "PUTIH", "KEDUA"};

Param paramPID[] = {
  {"Kp", P_FLOAT, &kp, 0, 200, 0.5f,  nullptr, nullptr},
  {"Ki", P_FLOAT, &ki, 0, 50,  0.05f, nullptr, nullptr},
  {"Kd", P_FLOAT, &kd, 0, 100, 0.1f,  nullptr, nullptr},
};

Param paramSpeed[] = {
  {"Speed Lurus",      P_INT, &baseSpeed,  0,    255, 5, nullptr, nullptr},
  {"Reduksi Belok %", P_INT, &slowBelok,    0,     80, 5, nullptr, "OFF"},
  {"Speed Maks",       P_INT, &maxSpeed,    0,    255, 5, nullptr, nullptr},
  {"Speed Min",        P_INT, &minSpeed, -255,    255, 5, nullptr, nullptr},
  {"Turbo Lurus",      P_INT, &turbo,       0,    100, 5, nullptr, "OFF"},
  {"Speed Putar",      P_INT, &speedPutar,  0,    255, 5, nullptr, nullptr},
  {"Gain Kiri (%)",    P_INT, &gainKiri,   50,    120, 1, nullptr, nullptr},
  {"Gain Kanan (%)",   P_INT, &gainKanan,  50,    120, 1, nullptr, nullptr},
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
  {"Stop di Warna",   P_ENUM, &finishMode,   0, 3,     1,   OPSI_FINISH, nullptr},
  {"Durasi (ms)",     P_INT,  &finishDurasi, 0, 1000,  25,  nullptr,     nullptr},
  {"Mulai Cek (ms)",  P_INT,  &finishAktif,  0, 10000, 250, nullptr,     nullptr},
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
  int mult = (btnRepeatCount < 6) ? 1 : (btnRepeatCount < 16 ? 5 : 10);   // makin cepat jika ditahan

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

// UP/DOWN pilih parameter, KIRI/KANAN ubah nilai, OK/KEMBALI simpan & keluar.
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
      gambarFooter("UP/DN PILIH < > UBAH");
      display.display();
    }
    delay(2);
  }

  if (changed) {
    if (simpanAktif) {
      saveSettings();
      profilBerubah = cekProfilBerubah();
      toast("Tersimpan", nullptr, 600);
    }
  }
  return changed;
}

// ===================== MENU INDEKS LOMBA =====================
// Daftar nilai untuk layar "Lihat isi" indeks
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

// Layar baca-saja: menampilkan semua nilai yang tersimpan di slot.
void lihatIsiIndeks(uint8_t idx) {
  Profil p;
  if (!bacaProfil(idx, p)) {
    toast("Indeks masih kosong", nullptr, 1000);
    return;
  }

  ivN = 0;
  ivFloat("Kp", p.kp);
  ivFloat("Ki", p.ki);
  ivFloat("Kd", p.kd);
  ivInt("Speed Lurus", p.baseSpeed);
  ivInt("Speed Maks", p.maxSpeed);
  ivInt("Speed Min", p.minSpeed);
  ivInt("Gain Kiri (%)", p.gainKiri);
  ivInt("Gain Kanan (%)", p.gainKanan);
  ivTambah("Warna Garis", p.lineHitam ? "HITAM" : "PUTIH");
  ivTambah("Cek Baterai", p.cekBaterai ? "ON" : "OFF");
  ivTambah("Debug Serial", p.debugSerial ? "ON" : "OFF");
  ivInt("Ambang Garis", p.ambangGaris);
  ivInt("Ambang Noise", p.ambangNoise);
  ivInt("Ambang Aktif", p.ambangAktif);
  ivTambah("Kalibrasi Sensor", p.punyaKal ? "ADA" : "TIDAK");
  ivInt("Reduksi Belok %", p.slowBelok);
  ivInt("Turbo Lurus", p.turbo);
  ivInt("Tahan Lurus ms", p.tahanLurus);
  ivInt("Lurus Perempat.", p.lurusPerempatan);
  ivInt("Stop Garis Ke-", p.stopGaris);
  ivInt("Jarak Stop ms", p.jarakStop);
  ivTambah("Belok Siku", p.belokSiku ? "ON" : "OFF");
  ivInt("Speed Putar", p.speedPutar);
  {
    static const char* const namaFinish[] = {"OFF", "HITAM", "PUTIH", "KEDUA"};
    ivTambah("Finish Warna", namaFinish[constrain((int)p.finishMode, 0, 3)]);
  }
  ivInt("Finish Durasi", p.finishDurasi);
  ivInt("Finish Mulai", p.finishAktif);
  ivInt("Tunda Start (s)", p.startDelay);
  ivInt("Timeout Hilang", p.lostTimeout);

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

  // Simpan setting yang sedang aktif, lalu pinjam variabelnya untuk editor slot.
  Profil settingAktif;
  isiProfil(settingAktif);
  int indeksAktifAwal = aktifIdx;
  bool profilBerubahAwal = profilBerubah;
  // Jika slot ini sedang aktif dan punya perubahan belum disimpan, jadikan itu nilai awal editor.
  if (idx == indeksAktifAwal && profilBerubahAwal) salinSettingKeProfil(slot);
  terapkanProfil(slot, false, false);  // jangan mengganti kalibrasi/simpan NVS saat mengedit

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
    salinSettingKeProfil(slot);  // pertahankan kalibrasi sensor milik slot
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

// Aksi untuk satu slot. Mengembalikan true jika indeks dipakai (kembali ke menu utama).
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

    if (p == 0) {                                         // pakai
      if (!terisi) {
        toast("Indeks masih kosong", nullptr, 1200);
      } else if (pakaiIndeks(idx)) {
        snprintf(t1, sizeof(t1), "Indeks %u dipakai", idx);
        toast(t1, nullptr, 900);
        return true;
      }
    } else if (p == 1) {                                  // simpan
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
    } else if (p == 2) {                                  // ubah isi slot
      ubahIsiIndeks(idx);
    } else if (p == 3) {                                  // lihat isi
      lihatIsiIndeks(idx);
    } else if (p == 4) {                                  // hapus
      if (!terisi) {
        toast("Indeks masih kosong", nullptr, 1000);
      } else {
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

// Semua kelompok tuning dan pengelolaan profil ada di dalam menu ini.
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
  teksTengah(l1, 17, 1);
  display.fillRoundRect(13, 27, 102, 21, 4, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  teksTengah(l2, 30, 2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(43, 53);
  display.printf("ADC %4u", adc);
  display.display();
}

void kalibrasiTombol() {
  btnValid = false;          // matikan pembacaan tombol normal selama wizard

  while (true) {
    // ---- 1. ukur kondisi idle (tidak ada tombol ditekan) ----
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

    // ---- 2. pelajari tiap tombol ----
    for (uint8_t b = 0; b < NUM_BTN; b++) {
      uint32_t pressStart = 0, acc = 0, cnt = 0;
      lastDraw = 0;

      while (true) {                                   // tunggu ditekan & stabil
        uint16_t v = bacaAdcTombol();
        if (abs((int)v - (int)btnIdle) > BTN_LEARN_DELTA) {
          if (pressStart == 0) {
            pressStart = millis();
            acc = 0;
            cnt = 0;
          }
          if (millis() - pressStart > 150) {           // abaikan 150 ms pertama (transisi)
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

      uint32_t relStart = 0;                           // tunggu dilepas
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

    // ---- 3. validasi: semua nilai harus berbeda jelas ----
    if (gapTombolTerkecil() < BTN_GAP_MIN) {
      display.clearDisplay();
      gambarJudul("KALIBRASI TOMBOL", true);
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
  Serial.println(F("Kalibrasi tombol selesai & disimpan."));
  toast("Tombol tersimpan!", nullptr, 1200);
}

// ===================== KALIBRASI SENSOR (dengan progres OLED) =====================
void calibrate() {
  Serial.println(F("\n== KALIBRASI: geser sensor di atas garis & lantai selama 5 detik =="));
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

    if (millis() - lastDraw >= 150) {
      lastDraw = millis();
      uint32_t el = millis() - t0;
      if (el > CAL_TIME_MS) el = CAL_TIME_MS;

      display.clearDisplay();
      gambarJudul("KALIBRASI", true);
      teksTengah("Geser sensor!", 16, 1);
      display.drawRoundRect(4, 28, 120, 11, 4, SSD1306_WHITE);
      int progressW = (int)(116UL * el / CAL_TIME_MS);
      if (progressW > 0) display.fillRoundRect(6, 31, progressW, 5, 2, SSD1306_WHITE);
      display.setCursor(4, 43);
      display.printf("Sensor valid: %u/%u", jumlahSensorValid(), NUM_SENSOR);
      display.setCursor(4, 54);
      display.printf("Sisa: %.1f s", (CAL_TIME_MS - el) / 1000.0);
      display.display();
    }
  }

  printCalibration();
  saveCalibration();
  kalibrasiValid = (jumlahSensorValid() >= MIN_SENSOR_VALID);
  Serial.println(F("== Kalibrasi selesai ==\n"));
}

void kalibrasiSensor() {
  clearButtonEvents();
  display.clearDisplay();
  gambarJudul("KALIBRASI SENSOR", true);
  display.setCursor(0, 15); display.print("Setelah OK, geser");
  display.setCursor(0, 25); display.print("sensor melintasi");
  display.setCursor(0, 35); display.print("garis & lantai");
  display.setCursor(0, 45); display.print("selama 5 detik.");
  display.setCursor(0, 55); display.print("OK=mulai BACK=batal");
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

  // ---- layar hasil ----
  uint8_t valid = jumlahSensorValid();
  display.clearDisplay();
  gambarJudul("HASIL KALIBRASI", true);
  display.setCursor(0, 15);
  display.printf("Sensor valid: %u/%u", valid, NUM_SENSOR);

  if (valid < NUM_SENSOR) {
    char lemah[24] = "";
    int len = 0;
    for (uint8_t i = 0; i < NUM_SENSOR && len < 14; i++) {
      if (!sensorValid(i)) len += snprintf(lemah + len, sizeof(lemah) - len, "%u ", i);
    }
    display.setCursor(0, 26);
    display.print("Lemah: ");
    display.print(lemah);
  }

  display.setCursor(0, 38);
  display.print(kalibrasiValid ? "Tersimpan di flash." : "GAGAL, ulangi!");
  display.setCursor(0, 54);
  display.print("Tekan tombol apa saja");
  display.display();

  tungguLepas();
  while (getButton() == BTN_NONE) {
    updateInput();
    delay(2);
  }
}

// ===================== LIHAT SENSOR =====================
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
      gambarJudul(raw ? "SENSOR RAW" : "SENSOR NORM", true);
      display.setCursor(2, 14);
      display.printf("POS:%5ld ERR:%+4.1f", (long)pos,
                     (pos - POS_TENGAH) / 1000.0f);

      for (uint8_t i = 0; i < NUM_SENSOR; i++) {
        int x = i * 8 + 1;
        int h = raw ? ((int)rawVal[i] * 19 / 4095) : ((int)normVal[i] * 19 / 1000);
        if (h > 19) h = 19;
        if (h > 0) display.fillRoundRect(x, 44 - h, 6, h, 1, SSD1306_WHITE);
        if (normVal[i] > ambangAktif) display.fillRoundRect(x, 47, 6, 5, 1, SSD1306_WHITE);
        else display.drawRoundRect(x, 47, 6, 5, 1, SSD1306_WHITE);
      }
      display.drawFastHLine(0, 45, OLED_WIDTH, SSD1306_WHITE);
      display.drawFastVLine(64, 24, 21, SSD1306_WHITE);
      gambarFooter("L/R/OK RAW-NORM  BACK");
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
      gambarJudul("BATERAI", false);

      char b[16];
      snprintf(b, sizeof(b), "%.2f V", teganganBaterai);
      teksTengah(b, 15, 2);

      char c[24];
      snprintf(c, sizeof(c), "%d%%", persen);
      teksTengah(c, 33, 2);
      teksTengah(teganganBaterai < BATT_MIN_START_V ? "3S - VOLTASE RENDAH" : "TOTAL PAKET 3S", 50, 1);

      display.drawRoundRect(10, 59, 108, 5, 2, SSD1306_WHITE);
      display.fillRoundRect(12, 60, 104 * persen / 100, 3, 1, SSD1306_WHITE);
      display.display();
    }
    delay(2);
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
      display.drawRoundRect(4, 16, 58, 31, 4, SSD1306_WHITE);
      display.drawRoundRect(66, 16, 58, 31, 4, SSD1306_WHITE);
      display.setCursor(20, 19); display.print("KIRI");
      display.setCursor(81, 19); display.print("KANAN");
      display.drawFastHLine(9, 29, 48, SSD1306_WHITE);
      display.drawFastHLine(71, 29, 48, SSD1306_WHITE);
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
  static const char* const item[] = {"Kalibrasi Tombol"};
  static uint8_t kursor = 0;

  while (true) {
    int p = listMenu("ALAT", item, 1, kursor);
    if (p < 0) return;
    if (p == 0) kalibrasiTombol();
  }
}

void gambarLogoCheetobot(int cx, int y) {
  // Maskot sederhana: kepala cheetah/robot dengan telinga, mata, dan totol.
  display.drawLine(cx, y + 1, cx, y + 5, SSD1306_WHITE);
  display.fillCircle(cx, y + 1, 2, SSD1306_WHITE);
  display.fillTriangle(cx - 12, y + 9, cx - 10, y + 2, cx - 4, y + 7, SSD1306_WHITE);
  display.fillTriangle(cx + 12, y + 9, cx + 10, y + 2, cx + 4, y + 7, SSD1306_WHITE);
  display.fillRoundRect(cx - 12, y + 6, 24, 19, 5, SSD1306_WHITE);
  display.fillCircle(cx - 5, y + 14, 2, SSD1306_BLACK);
  display.fillCircle(cx + 5, y + 14, 2, SSD1306_BLACK);
  display.fillCircle(cx - 8, y + 10, 1, SSD1306_BLACK);
  display.fillCircle(cx,     y + 9, 1, SSD1306_BLACK);
  display.fillCircle(cx + 8, y + 10, 1, SSD1306_BLACK);
  display.fillTriangle(cx, y + 17, cx - 2, y + 16, cx + 2, y + 16, SSD1306_BLACK);
  display.drawFastHLine(cx - 3, y + 21, 7, SSD1306_BLACK);
}

void gambarBarSensorJalan(int32_t pos, float err, int kiri, int kanan) {
  display.clearDisplay();
  gambarJudul("CHEETOBOT RUN", true);
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(2, 11);
  display.printf("POS:%5ld E:%+4.1f", (long)pos, err);

  // 16 bar dari sensor kiri ke kanan; tinggi mengikuti nilai normalisasi 0..1000.
  display.drawRoundRect(1, 23, 126, 28, 3, SSD1306_WHITE);
  const int chartX = 7, chartBase = 47, barWidth = 6, gap = 7, maxHeight = 18;
  for (uint8_t i = 0; i < NUM_SENSOR; i++) {
    int tinggi = ((int)normVal[i] * maxHeight + 500) / 1000;
    if (tinggi < 1 && normVal[i] > 0) tinggi = 1;
    if (tinggi > maxHeight) tinggi = maxHeight;
    int x = chartX + i * gap;
    if (tinggi > 0) display.fillRect(x, chartBase - tinggi, barWidth, tinggi, SSD1306_WHITE);
    if (normVal[i] > 500) display.fillRect(x, 48, barWidth, 2, SSD1306_WHITE);
    else                  display.drawFastHLine(x, 49, barWidth, SSD1306_WHITE);
  }
  display.drawFastVLine(64, 24, 3, SSD1306_WHITE);   // penanda tengah array
  display.drawFastHLine(2, 53, 124, SSD1306_WHITE);
  display.setCursor(4, 56);
  display.printf("L%4d  R%4d", kiri, kanan);
  display.display();
}

// ===================== MODE JALAN (PID + FITUR LINTASAN) =====================
void jalankanRobot() {
  char judul[24];

  // ---- syarat ----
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

  // ---- hitung mundur (tombol apa saja = batal) ----
  judulIndeks(judul, sizeof(judul), "SIAP");
  for (int s = startDelay; s > 0; s--) {
    char b[4];
    snprintf(b, sizeof(b), "%d", s);
    display.clearDisplay();
    gambarJudul(judul, true);
    display.drawRoundRect(37, 15, 54, 38, 5, SSD1306_WHITE);
    teksTengah(b, 19, 4);
    teksTengah("TEKAN TOMBOL = BATAL", 56, 1);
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

  // ---- siapkan ----
  uint8_t lebarMin = jumlahSensorValid() * 3 / 4;        // "garis lebar" = >= 3/4 sensor hitam
  if (lebarMin < 8) lebarMin = 8;

  float integral = 0;
  float derivFiltered = 0;
  int32_t pos0 = readLinePosition();
  float lastErr = (pos0 - POS_TENGAH) / 1000.0f;
  uint32_t lastRunDisplay = millis();
  gambarBarSensorJalan(pos0, lastErr, 0, 0);
  uint32_t tStart = millis();
  uint32_t tPrev = micros();
  uint32_t lostSince = 0, lowSince = 0, lastDbg = 0;

  uint8_t jumlahValid = jumlahSensorValid();             // untuk deteksi "semua sensor" (finish)
  bool finishArmed = false, finishHitam = false;
  uint32_t finishSejak = 0;

  bool lebarSudah = (sensorAktif >= lebarMin);           // jika start di atas garis lebar, tidak dihitung
  uint32_t lebarSejak = 0, lebarOff = 0;
  int garisKe = 0;
  bool stopArmed = false;
  uint32_t stopAt = 0, lurusSampai = 0, lurusSejak = 0;
  bool tadiPaksa = false;

  int8_t putar = 0;                                      // 0 = normal, -1 = putar kiri, +1 = putar kanan
  uint32_t putarMulai = 0, sikuBoleh = 0;

  char alasanBuf[24];
  const char* alasan = "Dihentikan (tombol)";

  clearButtonEvents();

  while (true) {
    buttonsUpdate();
    if (getButton() != BTN_NONE) break;          // tombol apa saja = STOP
    batteryUpdate();

    // ---- baca garis ----
    int32_t pos = readLinePosition();
    uint32_t nowMs = millis();
    uint32_t nowU = micros();
    float dt = (nowU - tPrev) / 1000000.0f;
    tPrev = nowU;
    if (dt < 0.0005f) dt = 0.0005f;
    if (dt > 0.05f) dt = 0.05f;

    // ---- garis lebar: perempatan / garis finish ----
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

    // ---- finish: semua sensor hitam / putih ----
    bool finishTahan = false;
    if (finishMode > 0) {
      bool semuaGaris  = (sensorAktif + FINISH_TOLERANSI >= jumlahValid);   // hampir semua sensor di atas garis
      bool semuaLantai = !garisTerdeteksi;                                  // tidak ada sensor di atas garis
      bool kHitam = lineHitam ? semuaGaris  : semuaLantai;                  // warna sebenarnya (bukan relatif garis)
      bool kPutih = lineHitam ? semuaLantai : semuaGaris;
      bool kFinish = ((finishMode == 1 || finishMode == 3) && kHitam) ||
                     ((finishMode == 2 || finishMode == 3) && kPutih);

      if (!finishArmed) {
        // baru aktif setelah waktu mulai terlewati DAN kondisi finish sedang tidak terbaca
        if (nowMs - tStart >= (uint32_t)finishAktif && !kFinish) finishArmed = true;
      } else if (kFinish) {
        finishTahan = true;                                                 // tetap lurus selama dicek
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

    // ---- belok siku 90 derajat: putar di tempat ----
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
        setMotorGain(baseSpeed, baseSpeed);                  // maju sebentar dulu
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
          tadiPaksa = true;                              // lewati turunan 1 siklus
        }
      }
      continue;
    }

    // ---- garis hilang: tahan lurus (garis putus-putus), lalu cari sisi terakhir ----
    bool tahan = false;
    if (!garisTerdeteksi) {
      if (lostSince == 0) lostSince = nowMs;
      if (tahanLurus > 0 && nowMs - lostSince < (uint32_t)tahanLurus) tahan = true;
    } else {
      lostSince = 0;
    }

    // ---- PID ----
    float err = (pos - POS_TENGAH) / 1000.0f;    // + = garis di sisi kanan robot
    bool paksa = lurusPaksa || tahan;
    if (paksa) {
      err = 0;                                   // abaikan posisi, tetap lurus
      integral = 0;
      derivFiltered = 0;
    } else if (garisTerdeteksi) {
      integral += err * dt;
      if (ki > 0.0001f) {                        // anti-windup: Ki*integral maks +-100 PWM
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

    // ---- speed adaptif ----
    float aerr = fabsf(err);
    float spd = baseSpeed;
    if (slowBelok > 0) {
      // Turunkan speed saat garis menjauh dari tengah ATAU saat zig-zag berubah cepat.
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

    int kiri  = (int)(spd + out);
    int kanan = (int)(spd - out);
    kiri  = constrain(kiri,  minSpeed, maxSpeed);
    kanan = constrain(kanan, minSpeed, maxSpeed);
    setMotorGain(kiri, kanan);

    // OLED diperbarui 4 kali/detik agar bar sensor terbaca tanpa menghambat PID setiap loop.
    if (nowMs - lastRunDisplay >= 250) {
      lastRunDisplay = nowMs;
      gambarBarSensorJalan(pos, err, kiri, kanan);
    }

    // ---- garis hilang terlalu lama ----
    if (!garisTerdeteksi && !lurusPaksa && lostTimeout > 0 && nowMs - lostSince > (uint32_t)lostTimeout) {
      alasan = "Garis hilang";
      break;
    }

    // ---- baterai habis ----
    if (cekBaterai && teganganBaterai > 1.0f && teganganBaterai < BATT_CUTOFF_V) {
      if (lowSince == 0) lowSince = nowMs;
      else if (nowMs - lowSince > 1000) {
        alasan = "Baterai habis";
        break;
      }
    } else {
      lowSince = 0;
    }

    // ---- debug (Serial Plotter) ----
    if (debugSerial && nowMs - lastDbg >= 50) {
      lastDbg = nowMs;
      Serial.printf("err:%.2f,L:%d,R:%d\n", err, kiri, kanan);
    }
  }

  stopMotor();
  float detik = (millis() - tStart) / 1000.0f;

  // ---- ringkasan ----
  tungguLepas();
  judulIndeks(judul, sizeof(judul), "BERHENTI");
  display.clearDisplay();
  gambarJudul(judul, true);
  display.setCursor(0, 14); display.print(alasan);
  display.setCursor(0, 25); display.printf("Waktu  : %.1f s", detik);
  display.setCursor(0, 35); display.printf("Garis  : %d", garisKe);
  display.setCursor(0, 45); display.printf("Baterai: %.2f V", teganganBaterai);
  display.setCursor(0, 55); display.print("Tekan tombol apa saja");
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

  // ---- motor (Motor.ino) ----
  ledcAttach(M1_FI, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(M1_BI, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(M2_FI, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(M2_BI, PWM_FREQ, PWM_RESOLUTION);
  stopMotor();

  // ---- ADC: baterai (Voltage.ino), tombol, sensor (SensorLineFollower.ino) ----
  analogReadResolution(12);                          // 0 - 4095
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

  // ---- OLED (oLED.ino) ----
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED tidak terdeteksi!");
    while (1) delay(100);
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // ---- data tersimpan ----
  loadSettings();
  bool kalOk = loadCalibration();
  kalibrasiValid = kalOk && (jumlahSensorValid() >= MIN_SENSOR_VALID);
  btnValid = loadTombol();

  if (aktifIdx > 0) {                                // indeks aktif yang slotnya sudah hilang -> abaikan
    Profil t;
    if (!bacaProfil(aktifIdx, t)) aktifIdx = 0;
  }
  profilBerubah = cekProfilBerubah();

  // ---- baca baterai pertama kali (100 ms) ----
  uint32_t t0 = millis();
  while (millis() - t0 < WAKTU_AVERAGE_MS + 20) {
    batteryUpdate();
    delayMicroseconds(500);
  }

  // ---- splash pembuka CHEETOBOT ----
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.drawRoundRect(1, 1, 126, 62, 8, SSD1306_WHITE);
  gambarLogoCheetobot(64, 3);
  teksTengah("CHEETOBOT", 31, 2);
  display.drawFastHLine(20, 51, 88, SSD1306_WHITE);
  teksTengah("LINE FOLLOWER", 54, 1);
  display.display();
  delay(1800);

  // ---- tombol belum pernah dipelajari -> jalankan wizard ----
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

  Serial.println(F("Siap. Kirim 'p' untuk melihat data kalibrasi & setting."));
}

void loop() {
  static uint8_t kursor = 0;
  char judul[24];
  judulIndeks(judul, sizeof(judul), "MENU");
  int p = listMenu(judul, MENU_UTAMA, JUMLAH_MENU, kursor);

  switch (p) {
    case 0: jalankanRobot();       break;
    case 1: menuIndeks();          break;
    case 2: lihatSensor();         break;
    case 3: layarBaterai();        break;
    case 4: tesMotor();            break;
    case 5: menuAlat();            break;
    default: break;
  }
}
