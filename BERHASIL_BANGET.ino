
#include <EEPROM.h>

// ==================================================
// LINE FOLLOWER 6 SENSOR
// ARDUINO UNO + L298N
//
// SUSUNAN SENSOR FISIK:
// A0 = DEPAN ATAS
// A4 = TEPI KIRI
// A3 = KIRI
// A2 = KANAN
// A1 = TEPI KANAN
// A5 = BELAKANG
//
// URUTAN POSISI GARIS:
// A4 -> A3 -> A2 -> A1
//
// HITAM = ADC BESAR
// PUTIH = ADC KECIL
// ==================================================

// ================= PIN MOTOR =================

const int ENA = 6;
const int IN1 = 7;
const int IN2 = 8;

const int IN3 = 9;
const int IN4 = 10;
const int ENB = 5;

// ================= PIN SENSOR =================

const int JUMLAH_SENSOR = 6;

// Urutan HARUS sesuai kalibrasi EEPROM
const int PIN_SENSOR[6] = {
  A0, A1, A2, A3, A4, A5
};

const int LED = 13;

// ================= START =================

const bool PAKAI_TOMBOL = false;
const int PIN_TOMBOL = 2;

// ================= MODE =================

const bool MODE_TES_SENSOR = false;

// Nonaktifkan finish selama pengujian belokan
const bool PAKAI_DETEKSI_FINISH = false;

// ================= KECEPATAN =================

const int KECEPATAN = 100;
const int KECEPATAN_CARI = 200;

// Kecepatan pencarian kanan
const int KECEPATAN_PUTAR = 250;

const int KOREKSI_A = 0;
const int KOREKSI_B = 0;

// Arah motor
const bool BALIK_A = false;
const bool BALIK_B = true;

// ================= PID =================

float Kp = 0.15;
float Ki = 0.0;
float Kd = 0.0;

// ================= SENSOR =================

const int AMBANG_GARIS = 500;

// ================= FINISH =================

const unsigned long WAKTU_ABAIKAN_STOP = 2500;
const unsigned long STOP_DURASI = 30;
const unsigned long MAJU_SEBELUM_STOP = 100;
const unsigned long WAKTU_HILANG_STOP = 1500;

// ================= LOOP =================

const unsigned long PERIODE_LOOP = 5;

// ================= EEPROM =================

const byte TANDA_VALID = 0xA5;

struct DataKalibrasi {
  byte tanda;
  int putih[JUMLAH_SENSOR];
  int hitam[JUMLAH_SENSOR];
  int ambang[JUMLAH_SENSOR];
};

DataKalibrasi kal;

// ================= VARIABEL =================

int mentah[6];
int nilai[6];

int posisi = 0;
int posisiTerakhir = 0;

float errorLama = 0;
float integral = 0;

unsigned long waktuMulai = 0;
unsigned long waktuLoop = 0;
unsigned long waktuLebar = 0;
unsigned long waktuHilang = 0;

bool sudahLepasStart = false;

int lastKiri = 0;
int lastKanan = 0;

const char* modeAktif = "START";

int arahBelokan = 0;
// -1 = kiri
//  1 = kanan

unsigned long waktuMulaiCari = 0;

const unsigned long BATAS_WAKTU_CARI = 1000;

// ==================================================
// MOTOR
// ==================================================

void motorA(bool maju, int kecepatan) {

  if (BALIK_A) maju = !maju;

  digitalWrite(IN1, maju ? LOW : HIGH);
  digitalWrite(IN2, maju ? HIGH : LOW);

  analogWrite(ENA, constrain(kecepatan, 0, 255));
}

void motorB(bool maju, int kecepatan) {

  if (BALIK_B) maju = !maju;

  digitalWrite(IN3, maju ? LOW : HIGH);
  digitalWrite(IN4, maju ? HIGH : LOW);

  analogWrite(ENB, constrain(kecepatan, 0, 255));
}

void setMotor(int kiri, int kanan) {

  lastKiri = kiri;
  lastKanan = kanan;

  motorA(kiri >= 0, abs(kiri));
  motorB(kanan >= 0, abs(kanan));
}

void berhenti() {

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// ==================================================
// KALIBRASI EEPROM
// ==================================================

bool muatKalibrasi() {

  EEPROM.get(0, kal);

  if (kal.tanda != TANDA_VALID) {
    return false;
  }

  for (int i = 0; i < JUMLAH_SENSOR; i++) {

    if (kal.hitam[i] <= kal.putih[i]) {
      return false;
    }
  }

  return true;
}

// ==================================================
// BACA SENSOR
// ==================================================

void bacaSensor() {

  for (int i = 0; i < JUMLAH_SENSOR; i++) {

    mentah[i] = analogRead(PIN_SENSOR[i]);

    long selisih =
      kal.hitam[i] - kal.putih[i];

    if (selisih < 1) selisih = 1;

    long n =
      (long)(mentah[i] - kal.putih[i])
      * 1000L / selisih;

    nilai[i] = constrain(n, 0, 1000);
  }
}

// ==================================================
// DETEKSI HITAM
// ==================================================

bool hitam(int i) {

  return nilai[i] > AMBANG_GARIS;
}

bool garisDepan() {

  return hitam(0);
}

bool garisBelakang() {

  return hitam(5);
}

bool semuaPutih() {


  for (int i = 0; i < JUMLAH_SENSOR; i++) {

    if (hitam(i)) {
      return false;
    }
  }

  return true;
}

// ==================================================
// HITUNG POSISI GARIS
// ==================================================

bool hitungPosisi() {

  // A4 = KIRI PALING LUAR
  // A3 = KIRI
  // A2 = KANAN
  // A1 = KANAN PALING LUAR

  const int bobot[4] = {
    -1500,
    -500,
    500,
    1500
  };

  long total = 0;
  long jumlah = 0;

  for (int i = 0; i < 4; i++) {

    int n = nilai[i + 1];

    total += (long)n * bobot[i];
    jumlah += n;
  }

  if (jumlah < 200) {

    return false;
  }

  posisi = total / jumlah;

  posisiTerakhir = posisi;

  return true;
}

// ==================================================
// DEBUG SENSOR
// ==================================================

void tampilkanSensor() {

  Serial.print(F("A0:"));
  Serial.print(hitam(0));

  Serial.print(F(" A4:"));
  Serial.print(hitam(1));

  Serial.print(F(" A3:"));
  Serial.print(hitam(2));

  Serial.print(F(" A2:"));
  Serial.print(hitam(3));

  Serial.print(F(" A1:"));
  Serial.print(hitam(4));

  Serial.print(F(" A5:"));
  Serial.print(hitam(5));

  Serial.print(F(" POS:"));
  Serial.print(posisi);

  Serial.print(F(" MODE:"));
  Serial.print(modeAktif);

  Serial.print(F(" MOTOR KIRI:"));
  Serial.print(lastKiri);

  Serial.print(F(" MOTOR KANAN:"));
  Serial.println(lastKanan);
}

// ==================================================
// BERHENTI FINISH
// ==================================================

void selesaiStop(const __FlashStringHelper* alasan) {

  setMotor(KECEPATAN, KECEPATAN);

  delay(MAJU_SEBELUM_STOP);

  berhenti();

  digitalWrite(LED, HIGH);

  Serial.println(alasan);

  while (true) {
    berhenti();
  }
}

// ==================================================
// SETUP
// ==================================================

void setup() {

  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(LED, OUTPUT);

  berhenti();

  if (!muatKalibrasi()) {

    Serial.println(F("KALIBRASI EEPROM TIDAK VALID"));

    Serial.println(
      F("Lakukan kalibrasi ulang dengan urutan sensor baru."));

    while (true) {

      digitalWrite(LED, HIGH);
      delay(300);

      digitalWrite(LED, LOW);
      delay(300);
    }
  }

  Serial.println(F("KALIBRASI BERHASIL"));

  if (PAKAI_TOMBOL) {

    pinMode(PIN_TOMBOL, INPUT_PULLUP);

    Serial.println(F("TEKAN TOMBOL START"));

    while (digitalRead(PIN_TOMBOL) == HIGH) {
    }

    delay(300);

  } else {

    Serial.println(F("ROBOT SIAP"));

    for (int i = 0; i < 6; i++) {

      digitalWrite(LED, HIGH);
      delay(250);

      digitalWrite(LED, LOW);
      delay(250);
    }
  }

  waktuMulai = millis();
  waktuLoop = millis();

  Serial.println(F("ROBOT MULAI"));
}

// ==================================================
// LOOP UTAMA
// ==================================================

void loop() {

  if (MODE_TES_SENSOR) {

    bacaSensor();
    hitungPosisi();
    tampilkanSensor();

    delay(150);
    return;
  }

  unsigned long sekarang = millis();

  if (sekarang - waktuLoop < PERIODE_LOOP) {
    return;
  }

  float dt =
    (sekarang - waktuLoop) / 1000.0;

  waktuLoop = sekarang;

  // BACA SENSOR
  bacaSensor();

  bool adaGaris = hitungPosisi();

  // ================================================
  // DETEKSI FINISH OPSIONAL
  // ================================================

  if (PAKAI_DETEKSI_FINISH) {

    int jumlah = 0;

    for (int i = 1; i <= 4; i++) {
      if (hitam(i)) jumlah++;
    }

    bool lebar = (jumlah >= 4);

    if (!lebar) {
      sudahLepasStart = true;
    }

    bool siapStop =
      sudahLepasStart && (sekarang - waktuMulai > WAKTU_ABAIKAN_STOP);

    if (siapStop && lebar && !garisDepan()) {

      if (waktuLebar == 0) {
        waktuLebar = sekarang;
      }

      if (sekarang - waktuLebar >= STOP_DURASI) {

        selesaiStop(F("FINISH TERDETEKSI"));
      }

    } else {

      waktuLebar = 0;
    }

    if (semuaPutih()) {

      if (waktuHilang == 0) {
        waktuHilang = sekarang;
      }

      if (
        siapStop && sekarang - waktuHilang > WAKTU_HILANG_STOP) {

        selesaiStop(F("GARIS HILANG TERLALU LAMA"));
      }

    } else {

      waktuHilang = 0;
    }
  }

  // ================================================
  // DEBUG SERIAL
  // ================================================

  static unsigned long tPrint = 0;

  if (sekarang - tPrint >= 200) {

    tPrint = sekarang;

    tampilkanSensor();
  }

  // ================================================
  // KETIKA GARIS HILANG
  // CARI KE KANAN
  // ================================================

  // ================================================
  // KETIKA GARIS HILANG
  // CARI SESUAI ARAH TERAKHIR
  // ================================================

  if (!adaGaris) {

    modeAktif = "CARI GARIS";

    integral = 0;
    errorLama = 0;

    if (waktuMulaiCari == 0) {
      waktuMulaiCari = sekarang;
    }

    // Cari sesuai arah belokan terakhir
    if (arahBelokan == -1) {

      // Cari ke kiri
      setMotor(
        -KECEPATAN_PUTAR,
        KECEPATAN_PUTAR);

    } else {

      // Cari ke kanan
      setMotor(
        KECEPATAN_PUTAR,
        -KECEPATAN_PUTAR);
    }

    return;
  }

  // Jika garis ditemukan kembali
  waktuMulaiCari = 0;
  arahBelokan = 0;

  // ================================================
  // PID LINE FOLLOWER
  // ================================================

  modeAktif = "PID";

  float error = posisi;
  if (posisi < -800) {
    arahBelokan = -1;
  }

  if (posisi > 800) {
    arahBelokan = 1;
  }

  integral += error * dt;

  integral = constrain(
    integral,
    -2000,
    2000);

  float turunan = 0;

  if (dt > 0) {

    turunan =
      (error - errorLama) / dt;
  }

  errorLama = error;

  float koreksi =
    Kp * error + Ki * integral + Kd * turunan;

  int dasar = KECEPATAN;

  // Kurangi kecepatan saat tikungan
  if (abs(posisi) > 800) {
    dasar = KECEPATAN - 20;
  }

  // ================================================
  // MOTOR KIRI DAN KANAN
  // ================================================

  int kiri =
    dasar + KOREKSI_A + (int)koreksi;

  int kanan =
    dasar + KOREKSI_B - (int)koreksi;

  kiri = constrain(kiri, 0, 255);
  kanan = constrain(kanan, 0, 255);

  setMotor(kiri, kanan);
}
