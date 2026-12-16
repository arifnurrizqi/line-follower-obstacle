/*
  =====================================================================
  ROBOT LINE FOLLOWER 4WD + OBSTACLE AVOIDANCE (FSM)
  Board  : UNO WiFi R3 (ATmega328P)  -> upload ke ATmega328P
  Driver : L293D Motor Shield (library AFMotor)
  Sensor : TCRT5000 5 kanal (A0..A4), HC-SR04 + servo SG90 (scan)
  Kendali: Fuzzy Sugeno orde-0 (BAGIAN INI TIDAK DIUBAH dari versi jalan)
  =====================================================================

  ASUMSI PIN (WAJIB DICEK SESUAI KABEL ASLI ROBOT ANDA!)
   - HC-SR04 TRIG -> A5
   - HC-SR04 ECHO -> D2
   - Servo SG90   -> D10 (header SER2 pada motor shield)
  Pin lain yang dipakai shield (jangan dipakai): D3,D4,D5,D6,D7,D8,D11,D12.
  Pin bebas selain itu: D13, D9 (SER1). D0/D1 = serial (jangan dipakai).
  Kalau kabel Anda berbeda, ubah 3 konstanta PIN_TRIG/PIN_ECHO/PIN_SERVO.

  URUTAN PENGUJIAN (JANGAN LONCAT!)
   1. MODE_TES = 2 -> tes servo: pastikan "KIRI" benar-benar menghadap kiri.
      Kalau tertukar, tukar nilai SERVO_KIRI dan SERVO_KANAN.
   2. MODE_TES = 1 -> tes jarak: halangi sensor, cocokkan dengan penggaris.
   3. MODE_TES = 3 -> tes belok: ukur belok 90 derajat, atur TURN_90_MS.
   4. MODE_TES = 0, AKTIFKAN_OBSTACLE = 0 -> line follower saja. Pastikan
      perilakunya SAMA dengan versi lama (lihat catatan loop cepat di bawah).
   5. AKTIFKAN_OBSTACLE = 1 -> uji obstacle satu per satu.

  CATATAN PENTING: versi lama mencetak debug serial setiap putaran loop,
  sehingga loop tertahan ~20 Hz oleh kecepatan serial. Versi ini mencetak
  telemetri hanya 5 Hz, jadi loop jauh lebih cepat. Fuzzy-nya tidak punya
  memori sehingga aman, tetapi respons robot bisa terasa lebih "tajam".
  Uji ulang line follower sebelum menambah obstacle.

  LOG SERIAL:
   - DIP switch 3,4 ON, buka Serial Monitor 9600 baud. Robot mencetak
     peristiwa ([STATE], [SCAN], [EVT], [FAULT], [RINGKAS]) dan satu baris
     data 5 kali/detik berformat  $STATE,jarak,error_x100,marker,bypass_ok
     yang bisa disalin ke spreadsheet untuk menghitung metrik uji.
   - ESP8266 pada papan tidak digunakan.
  =====================================================================
*/

#include <AFMotor.h>
#include <Servo.h>

#include "config.h"
#include "fuzzy_sugeno.h"

AF_DCMotor motorKiriDepan(KANAL_KIRI_DEPAN);
AF_DCMotor motorKiriBelakang(KANAL_KIRI_BELAKANG);
AF_DCMotor motorKananDepan(KANAL_KANAN_DEPAN);
AF_DCMotor motorKananBelakang(KANAL_KANAN_BELAKANG);

// ---------------------- VARIABEL GLOBAL ----------------------
Servo servoScan;

int sensorValue[5];
int totalAktif = 0;
float lastError = 0;
float errorTerakhir = 0;
unsigned long lostLineStart = 0;
bool lineLost = false;

enum State : uint8_t {
  ST_START, ST_FOLLOW, ST_CONFIRM, ST_STOP_ALERT, ST_SCAN, ST_BYPASS,
  ST_SEARCH, ST_REALIGN, ST_RESUME, ST_DEST, ST_FAULT
};
enum BypassStep : uint8_t {
  B_PIVOT_OUT, B_SIDE, B_PIVOT_PAR, B_PASS, B_CLEAR, B_PIVOT_IN
};

State state = ST_START;
unsigned long stateT = 0;
BypassStep bypassStep = B_PIVOT_OUT;
unsigned long stepT = 0;
bool bypassKiri = true;

uint16_t jarakNow = JARAK_JAUH_CM;
unsigned long tJarak = 0;
unsigned long jarakBolehSetelah = 0;
uint8_t emergCount = 0;
bool servoDepan = true;

uint8_t confirmCnt = 0;
bool passSeen = false;
uint8_t passFarCnt = 0;
unsigned long tSeen = 0;
unsigned long blackStart = 0;
unsigned long tArmMarker = 0;
unsigned long tMulai = 0;
unsigned long tTelemetri = 0;
uint16_t dKiri = 0, dTengah = 0, dKanan = 0;

// Penghitung untuk laporan pengujian
uint16_t cntObstacle = 0, cntFalseAlarm = 0, cntBypassOK = 0;
uint16_t cntPassTimeout = 0, cntFault = 0;


// ---------------------- PROTOTIPE FUNGSI ----------------------
// (ditulis eksplisit agar aman dari kekhasan auto-prototype Arduino IDE)
void masukState(State s);
void fault(const __FlashStringHelper* pesan);
void nextStep(BypassStep s);
void pantauObstacle(bool jarakBaru);
void cekMarker();
void pivotArah(bool kiri, float spd);
uint16_t bacaJarakSekali();
uint16_t bacaJarakMedian();
bool updateJarak();
void servoKe(uint8_t sudut);
void lakukanScan();
uint8_t langkahIkutiGaris(float base);
void bacaSensor();
int bacaSatuSensor(uint8_t pin);
void jalankanMotor(float kiriSpeed, float kananSpeed);
void setSisiMotor(AF_DCMotor &motorDepan, AF_DCMotor &motorBelakang, float speed);
void berhenti();
const __FlashStringHelper* namaState(State s);
void cetakRingkasan();
void telemetri();
#if MODE_TES != 0
void jalankanTes();
#endif

// ============================================================
//                         SETUP
// ============================================================
void setup() {
  Serial.begin(9600);

  pinMode(PIN_S1, INPUT);
  pinMode(PIN_S2, INPUT);
  pinMode(PIN_S3, INPUT);
  pinMode(PIN_S4, INPUT);
  pinMode(PIN_S5, INPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);

  motorKananDepan.setSpeed(BASE_SPEED);
  motorKananBelakang.setSpeed(BASE_SPEED);
  motorKiriDepan.setSpeed(BASE_SPEED);
  motorKiriBelakang.setSpeed(BASE_SPEED);
  berhenti();

  servoScan.attach(PIN_SERVO);
  servoKe(SERVO_TENGAH);

  Serial.println(F("=== Robot Line Follower 4WD + Obstacle Avoidance ==="));
#if MODE_TES != 0
  Serial.print(F("MODE TES = "));
  Serial.println(MODE_TES);
#else
  Serial.println(F("Mulai dalam 3 detik. Letakkan robot di atas garis."));
#endif
  delay(500);
  masukState(ST_START);
}

// ============================================================
//                          LOOP
// ============================================================
void loop() {
#if MODE_TES != 0
  jalankanTes();
  return;
#endif

  bacaSensor();
  totalAktif = sensorValue[0] + sensorValue[1] + sensorValue[2] +
               sensorValue[3] + sensorValue[4];
  bool jarakBaru = updateJarak();

  switch (state) {
    // ---------------------------------------------------------
    case ST_START:
      berhenti();
      if (millis() - stateT >= START_DELAY_MS) {
        tMulai = millis();
        tArmMarker = millis() + MARKER_ARM_MS;
        masukState(ST_FOLLOW);
      }
      break;

    // ---------------------------------------------------------
    case ST_FOLLOW: {
      uint8_t r = langkahIkutiGaris(BASE_SPEED);
      if (r == 2) { fault(F("GARIS HILANG")); break; }
      cekMarker();
      if (state != ST_FOLLOW) break;
      pantauObstacle(jarakBaru);
      break;
    }

    // ---------------------------------------------------------
    case ST_CONFIRM: {
      uint8_t r = langkahIkutiGaris(CONFIRM_SPEED);
      if (r == 2) { fault(F("GARIS HILANG")); break; }
      if (jarakBaru) {
        if (emergCount >= 1) {
          berhenti();
          masukState(ST_STOP_ALERT);
        } else if (jarakNow <= D_DECISION_CM) {
          confirmCnt++;
          if (confirmCnt >= CONFIRM_N) {
            berhenti();
            cntObstacle++;
            masukState(ST_STOP_ALERT);
          }
        } else {
          cntFalseAlarm++;          // sampel berikutnya lebih jauh: bukan obstacle
          masukState(ST_FOLLOW);
        }
      }
      break;
    }

    // ---------------------------------------------------------
    case ST_STOP_ALERT:
      berhenti();
      if (millis() - stateT >= STOP_SETTLE_MS) {
        uint16_t d = bacaJarakMedian();   // robot diam -> blocking tidak masalah
        if (d > D_DECISION_CM) {
          cntFalseAlarm++;
          masukState(ST_RESUME);
        } else {
          masukState(ST_SCAN);
        }
      }
      break;

    // ---------------------------------------------------------
    case ST_SCAN:
      berhenti();
      lakukanScan();                      // blocking disengaja: robot berhenti
      if (dTengah > D_DECISION_CM + 10) { // obstacle ternyata sudah tidak ada
        cntFalseAlarm++;
        masukState(ST_RESUME);
        break;
      }
      {
        bool kiriAman = (dKiri >= MIN_CLEAR_CM);
        bool kananAman = (dKanan >= MIN_CLEAR_CM);
        if (!kiriAman && !kananAman) {
          fault(F("TIDAK ADA SISI AMAN"));
          break;
        }
        if (kiriAman && kananAman) bypassKiri = (dKiri >= dKanan);
        else bypassKiri = kiriAman;
      }
      Serial.print(F("[EVT] bypass ke "));
      Serial.println(bypassKiri ? F("KIRI") : F("KANAN"));
      bypassStep = B_PIVOT_OUT;
      stepT = millis();
      masukState(ST_BYPASS);
      break;

    // ---------------------------------------------------------
    case ST_BYPASS: {
      // Safety: hanya valid saat sensor menghadap depan robot
      if (jarakBaru && servoDepan && emergCount >= 2) {
        fault(F("EMERGENCY SAAT BYPASS"));
        break;
      }
      unsigned long t = millis() - stepT;
      switch (bypassStep) {
        case B_PIVOT_OUT:
          pivotArah(bypassKiri, TURN_SPEED);
          if (t >= TURN_90_MS) nextStep(B_SIDE);
          break;

        case B_SIDE:
          jalankanMotor(BYPASS_SPEED, BYPASS_SPEED);
          if (t >= SIDE_MS) nextStep(B_PIVOT_PAR);
          break;

        case B_PIVOT_PAR:
          pivotArah(!bypassKiri, TURN_SPEED);
          if (t >= TURN_90_MS) nextStep(B_PASS);
          break;

        case B_PASS:
          jalankanMotor(BYPASS_SPEED, BYPASS_SPEED);
          if (jarakBaru) {
            if (jarakNow < PASS_NEAR_CM) {
              passSeen = true;
              passFarCnt = 0;
            } else if (passSeen && jarakNow >= PASS_FAR_CM) {
              passFarCnt++;
            }
          }
          if (passSeen && passFarCnt >= PASS_FAR_N) {
            nextStep(B_CLEAR);
          } else if (t >= PASS_MAX_MS) {
            cntPassTimeout++;   // obstacle tidak pernah "terlihat" / tidak lewat
            Serial.println(F("[EVT] PASS timeout (dianggap lewat)"));
            nextStep(B_CLEAR);
          }
          break;

        case B_CLEAR:
          jalankanMotor(BYPASS_SPEED, BYPASS_SPEED);
          if (t >= CLEAR_MS) nextStep(B_PIVOT_IN);
          break;

        case B_PIVOT_IN:
          pivotArah(!bypassKiri, TURN_SPEED);   // menuju sisi garis
          if (t >= TURN_90_MS) {
            berhenti();
            delay(STEP_PAUSE_MS);
            masukState(ST_SEARCH);
          }
          break;
      }
      break;
    }

    // ---------------------------------------------------------
    case ST_SEARCH:
      if (jarakBaru && emergCount >= 2) { fault(F("EMERGENCY SAAT SEARCH")); break; }
      jalankanMotor(BYPASS_SPEED, BYPASS_SPEED);
      if (totalAktif > 0) {
        if (tSeen == 0) tSeen = millis();
        if (millis() - tSeen >= LINE_CONFIRM_MS) {
          berhenti();
          delay(STEP_PAUSE_MS);
          masukState(ST_REALIGN);
        }
      } else {
        tSeen = 0;
      }
      if (state == ST_SEARCH && millis() - stateT >= SEARCH_TIMEOUT_MS) {
        fault(F("REACQUISITION TIMEOUT"));
      }
      break;

    // ---------------------------------------------------------
    case ST_REALIGN: {
      pivotArah(bypassKiri, REALIGN_SPEED);   // putar kembali ke arah rute
      bool ok = sensorValue[2] && !sensorValue[0] && !sensorValue[4];
      if (ok) {
        if (tSeen == 0) tSeen = millis();
        if (millis() - tSeen >= REALIGN_STABLE_MS) {
          berhenti();
          cntBypassOK++;
          tArmMarker = millis() + MARKER_REARM_MS;
          masukState(ST_RESUME);
          break;
        }
      } else {
        tSeen = 0;
      }
      if (millis() - stateT >= REALIGN_MAX_MS) fault(F("REALIGN TIMEOUT"));
      break;
    }

    // ---------------------------------------------------------
    case ST_RESUME: {
      float r = (float)(millis() - stateT) / (float)RESUME_MS;
      if (r > 1.0) r = 1.0;
      float base = SEARCH_SPEED + r * (BASE_SPEED - SEARCH_SPEED);
      uint8_t lr = langkahIkutiGaris(base);
      if (lr == 2) { fault(F("GARIS HILANG")); break; }
      pantauObstacle(jarakBaru);
      if (state == ST_RESUME && r >= 1.0) masukState(ST_FOLLOW);
      break;
    }

    // ---------------------------------------------------------
    case ST_DEST:
      berhenti();
      break;

    case ST_FAULT:
      berhenti();
      break;
  }

  telemetri();
}

// ============================================================
//                 PEMANTAUAN OBSTACLE & MARKER
// ============================================================
// Dipanggil dari FOLLOW dan RESUME.
void pantauObstacle(bool jarakBaru) {
#if AKTIFKAN_OBSTACLE
  if (!jarakBaru) return;
  if (emergCount >= 1) {                 // jarak <= 10 cm -> berhenti dulu
    berhenti();
    masukState(ST_STOP_ALERT);
    return;
  }
  if (jarakNow <= D_DECISION_CM) {       // 10 < jarak <= 25 cm -> konfirmasi
    confirmCnt = 1;
    masukState(ST_CONFIRM);
  }
#endif
}

void cekMarker() {
  if (millis() < tArmMarker) { blackStart = 0; return; }
  if (totalAktif == 5) {
    if (blackStart == 0) blackStart = millis();
    else if (millis() - blackStart >= MARKER_CONFIRM_MS) {
      berhenti();
      masukState(ST_DEST);
      Serial.println(F("[EVT] DESTINATION_REACHED"));
      cetakRingkasan();
    }
  } else {
    blackStart = 0;
  }
}

// ============================================================
//                     LANGKAH MANUVER
// ============================================================
void nextStep(BypassStep s) {
  berhenti();
  delay(STEP_PAUSE_MS);          // robot diam sebentar, aman
  bypassStep = s;
  stepT = millis();
  switch (s) {
    case B_PIVOT_PAR:
      // sensor diarahkan ke sisi obstacle untuk mendeteksi "terlewati"
      servoKe(bypassKiri ? SERVO_KANAN : SERVO_KIRI);
      break;
    case B_PASS:
      passSeen = false;
      passFarCnt = 0;
      break;
    case B_PIVOT_IN:
      servoKe(SERVO_TENGAH);
      break;
    default:
      break;
  }
}

void pivotArah(bool kiri, float spd) {
  if (kiri) jalankanMotor(-spd, spd);   // kiri mundur, kanan maju
  else jalankanMotor(spd, -spd);        // kiri maju, kanan mundur
}

// ============================================================
//                        SENSOR JARAK
// ============================================================
uint16_t bacaJarakSekali() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long d = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (d == 0) return JARAK_JAUH_CM;
  return (uint16_t)(d / 58UL);
}

uint16_t bacaJarakMedian() {
  uint16_t a = bacaJarakSekali(); delay(INTERVAL_JARAK_MS);
  uint16_t b = bacaJarakSekali(); delay(INTERVAL_JARAK_MS);
  uint16_t c = bacaJarakSekali();
  uint16_t t;
  if (a > b) { t = a; a = b; b = t; }
  if (b > c) { t = b; b = c; c = t; }
  if (a > b) { t = a; a = b; b = t; }
  return b;
}

// Non-blocking (kecuali pulseIn maks ~6 ms). Mengembalikan true bila ada data baru.
bool updateJarak() {
#if AKTIFKAN_OBSTACLE
  unsigned long now = millis();
  if (now < jarakBolehSetelah) return false;
  if (now - tJarak < INTERVAL_JARAK_MS) return false;
  tJarak = now;
  jarakNow = bacaJarakSekali();
  if (jarakNow <= D_EMERGENCY_CM) {
    if (emergCount < 255) emergCount++;
  } else {
    emergCount = 0;
  }
  return true;
#else
  return false;
#endif
}

void servoKe(uint8_t sudut) {
  servoScan.write(sudut);
  servoDepan = (sudut == SERVO_TENGAH);
  jarakNow = JARAK_JAUH_CM;
  emergCount = 0;
  jarakBolehSetelah = millis() + SERVO_SETTLE_MS;
}

// Scan kiri-tengah-kanan, masing-masing median 3 sampel. Robot HARUS diam.
void lakukanScan() {
  servoScan.write(SERVO_KIRI);
  delay(SERVO_SETTLE_MS);
  dKiri = bacaJarakMedian();

  servoScan.write(SERVO_TENGAH);
  delay(SERVO_SETTLE_MS);
  dTengah = bacaJarakMedian();

  servoScan.write(SERVO_KANAN);
  delay(SERVO_SETTLE_MS);
  dKanan = bacaJarakMedian();

  servoKe(SERVO_TENGAH);
  delay(SERVO_SETTLE_MS);

  Serial.print(F("[SCAN] kiri="));
  Serial.print(dKiri);
  Serial.print(F(" tengah="));
  Serial.print(dTengah);
  Serial.print(F(" kanan="));
  Serial.println(dKanan);
}

// ============================================================
//                 FOLLOW LINE (LOGIKA LAMA, DIBUNGKUS)
// ============================================================
// Return: 0 = ok, 1 = garis hilang (sedang mencari), 2 = timeout garis hilang
uint8_t langkahIkutiGaris(float base) {
  if (totalAktif == 0) {
    if (!lineLost) {
      lineLost = true;
      lostLineStart = millis();
    }
    if (millis() - lostLineStart < LOST_LINE_TIMEOUT) {
      if (lastError < -0.1) {
        jalankanMotor(-SEARCH_SPEED, SEARCH_SPEED);
      } else if (lastError > 0.1) {
        jalankanMotor(SEARCH_SPEED, -SEARCH_SPEED);
      } else {
        berhenti();
      }
      return 1;
    }
    berhenti();
    return 2;
  }

  lineLost = false;

  float weightedSum = (sensorValue[0] * -2) + (sensorValue[1] * -1) +
                      (sensorValue[2] * 0) + (sensorValue[3] * 1) +
                      (sensorValue[4] * 2);
  float error = weightedSum / (float)totalAktif;
  lastError = error;
  errorTerakhir = error;

  float output = hitungOutputFuzzySugeno(error);
  float kiriSpeed = base + output;
  float kananSpeed = base - output;
  jalankanMotor(kiriSpeed, kananSpeed);
  return 0;
}

// ============================================================
//                     SENSOR GARIS & MOTOR
// ============================================================
void bacaSensor() {
  sensorValue[0] = bacaSatuSensor(PIN_S1);
  sensorValue[1] = bacaSatuSensor(PIN_S2);
  sensorValue[2] = bacaSatuSensor(PIN_S3);
  sensorValue[3] = bacaSatuSensor(PIN_S4);
  sensorValue[4] = bacaSatuSensor(PIN_S5);
}

int bacaSatuSensor(uint8_t pin) {
  int raw = digitalRead(pin);
  int kenaGaris = (raw == HIGH) ? 1 : 0;
  if (SENSOR_INVERT) kenaGaris = !kenaGaris;
  return kenaGaris;
}

void jalankanMotor(float kiriSpeed, float kananSpeed) {
  setSisiMotor(motorKiriDepan, motorKiriBelakang, kiriSpeed);
  setSisiMotor(motorKananDepan, motorKananBelakang, kananSpeed);
}

void setSisiMotor(AF_DCMotor &motorDepan, AF_DCMotor &motorBelakang, float speed) {
  uint8_t arah = (speed >= 0) ? FORWARD : BACKWARD;
  uint8_t spd = (uint8_t)constrain(fabs(speed), 0, 255);
  motorDepan.setSpeed(spd);
  motorBelakang.setSpeed(spd);
  motorDepan.run(arah);
  motorBelakang.run(arah);
}

void berhenti() {
  motorKananDepan.run(RELEASE);
  motorKananBelakang.run(RELEASE);
  motorKiriDepan.run(RELEASE);
  motorKiriBelakang.run(RELEASE);
}

// ============================================================
//                    STATE, FAULT, TELEMETRI
// ============================================================
const __FlashStringHelper* namaState(State s) {
  switch (s) {
    case ST_START:      return F("START");
    case ST_FOLLOW:     return F("FOLLOW_LINE");
    case ST_CONFIRM:    return F("OBSTACLE_CONFIRM");
    case ST_STOP_ALERT: return F("STOP_ALERT");
    case ST_SCAN:       return F("SCAN");
    case ST_BYPASS:     return F("BYPASS");
    case ST_SEARCH:     return F("SEARCH_LINE");
    case ST_REALIGN:    return F("REALIGN");
    case ST_RESUME:     return F("RESUME");
    case ST_DEST:       return F("DESTINATION_REACHED");
    default:            return F("FAULT");
  }
}

void masukState(State s) {
  state = s;
  stateT = millis();
  tSeen = 0;
  blackStart = 0;
  Serial.print(F("[STATE] "));
  Serial.println(namaState(s));
}

void fault(const __FlashStringHelper* pesan) {
  berhenti();
  servoKe(SERVO_TENGAH);
  cntFault++;
  Serial.print(F("[FAULT] "));
  Serial.println(pesan);
  masukState(ST_FAULT);
  cetakRingkasan();
}

void cetakRingkasan() {
  Serial.print(F("[RINGKAS] waktu_ms="));
  Serial.print(millis() - tMulai);
  Serial.print(F(" obstacle="));
  Serial.print(cntObstacle);
  Serial.print(F(" false_alarm="));
  Serial.print(cntFalseAlarm);
  Serial.print(F(" bypass_ok="));
  Serial.print(cntBypassOK);
  Serial.print(F(" pass_timeout="));
  Serial.print(cntPassTimeout);
  Serial.print(F(" fault="));
  Serial.println(cntFault);
}

// Baris data log (5 Hz), mudah disalin ke spreadsheet:
//   $STATE,jarak_cm,error_x100,marker,bypass_ok
void telemetri() {
  if (millis() - tTelemetri < TELEMETRI_MS) return;
  tTelemetri = millis();
  Serial.print('$');
  Serial.print(namaState(state));
  Serial.print(',');
  Serial.print(jarakNow);
  Serial.print(',');
  Serial.print((int)(errorTerakhir * 100.0));
  Serial.print(',');
  Serial.print(state == ST_DEST ? 1 : 0);
  Serial.print(',');
  Serial.println(cntBypassOK);
}

// ============================================================
//                        MODE TES
// ============================================================
#if MODE_TES != 0
void jalankanTes() {
#if MODE_TES == 1
  servoScan.write(SERVO_TENGAH);
  Serial.print(F("Jarak depan (cm): "));
  Serial.println(bacaJarakMedian());
  delay(200);
#elif MODE_TES == 2
  Serial.println(F("Servo -> KIRI (cek: harus menghadap kiri robot)"));
  servoScan.write(SERVO_KIRI);
  delay(1200);
  Serial.print(F("  jarak: ")); Serial.println(bacaJarakMedian());
  Serial.println(F("Servo -> TENGAH"));
  servoScan.write(SERVO_TENGAH);
  delay(1200);
  Serial.print(F("  jarak: ")); Serial.println(bacaJarakMedian());
  Serial.println(F("Servo -> KANAN (cek: harus menghadap kanan robot)"));
  servoScan.write(SERVO_KANAN);
  delay(1200);
  Serial.print(F("  jarak: ")); Serial.println(bacaJarakMedian());
#elif MODE_TES == 3
  // Letakkan robot di lantai lintasan. Ukur sudut belok hasilnya.
  Serial.println(F("PIVOT KIRI (TURN_90_MS)"));
  pivotArah(true, TURN_SPEED);
  delay(TURN_90_MS);
  berhenti();
  delay(2500);
  Serial.println(F("PIVOT KANAN (TURN_90_MS)"));
  pivotArah(false, TURN_SPEED);
  delay(TURN_90_MS);
  berhenti();
  delay(2500);
  Serial.println(F("MAJU (SIDE_MS) - ukur jaraknya"));
  jalankanMotor(BYPASS_SPEED, BYPASS_SPEED);
  delay(SIDE_MS);
  berhenti();
  delay(4000);
#endif
}
#endif
