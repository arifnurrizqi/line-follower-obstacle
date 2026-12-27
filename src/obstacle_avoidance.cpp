/*
  =====================================================================
  ROBOT LINE FOLLOWER 4WD + OBSTACLE AVOIDANCE (FSM)
  Board  : UNO WiFi R3 (ATmega328P)  -> upload ke ATmega328P
  Driver : L293D Motor Shield (library AFMotor)
  Sensor : TCRT5000 5 kanal (A0..A4), SRF05 + servo SG90 (scan)
  Kendali: Fuzzy Sugeno orde-0 (BAGIAN INI TIDAK DIUBAH dari versi jalan)
  =====================================================================

  ASUMSI PIN (WAJIB DICEK SESUAI KABEL ASLI ROBOT ANDA!)
   - SRF05 TRIG -> A5
   - SRF05 ECHO -> D2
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

#include <Arduino.h>
#include <Servo.h>

#include "config.h"
#include "fuzzy_sugeno.h"
#include "motor.h"
#include "line_sensor.h"
#include "obstacle_avoidance.h"
#include "ultrasonic.h"
#include "telemetry.h"

namespace {

// ---------------------- VARIABEL GLOBAL ----------------------
Servo servoScan;

float lastError = 0;
float errorTerakhir = 0;
unsigned long lostLineStart = 0;
bool lineLost = false;
bool pernahBacaGaris = false;
bool jedaSudut = false;
bool sudutSiap = false;
unsigned long waktuSudut = 0;
unsigned long waktuGarisTengah = 0;
int8_t arahGarisTerakhir = 0; // -1 kiri, +1 kanan
unsigned long waktuArahGaris = 0;

enum BypassStep : uint8_t {
  B_PIVOT_OUT, B_SIDE, B_CHECK_PAR, B_PIVOT_PAR, B_PASS, B_CLEAR, B_CHECK_RETURN, B_PIVOT_IN
};

State state = ST_START;
unsigned long stateT = 0;
BypassStep bypassStep = B_PIVOT_OUT;
unsigned long stepT = 0;
bool bypassKiri = true;

uint16_t jarakNow = JARAK_JAUH_CM;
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
uint16_t dKiri = 0, dTengah = 0, dKanan = 0;

// Penghitung untuk laporan pengujian
StatistikRobot statistik{};


// ---------------------- PROTOTIPE FUNGSI ----------------------
// (ditulis eksplisit agar aman dari kekhasan auto-prototype Arduino IDE)
void masukState(State s);
void fault(const __FlashStringHelper* pesan);
void nextStep(BypassStep s);
void pantauObstacle(bool jarakBaru);
void cekMarker();
void pivotArah(bool kiri, float spd);
bool updateJarak();
void servoKe(uint8_t sudut);
void lakukanScan();
uint8_t langkahIkutiGaris(float base, float skalaMotor = 1.0f);
#if MODE_TES != 0
void jalankanTes();
#endif

// ============================================================
//                         SETUP
// ============================================================
void inisialisasiRobotInternal() {
  Serial.begin(9600);

  inisialisasiSensorGaris();
  inisialisasiUltrasonik();

  inisialisasiMotor();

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
void logSensorRealign(const __FlashStringHelper* label) {
  Serial.print(label);
  Serial.print(F(" S1-S5="));
  for (uint8_t i = 0; i < 5; i++) Serial.print(sensorValue[i]);
  Serial.println();
}

void jalankanRobotInternal() {
#if MODE_TES != 0
  jalankanTes();
  return;
#endif

#if CORNER_STOP_TEST
  static bool stopSudutTerkunci = false;
  if (stopSudutTerkunci) return;
#endif

#if CORNER_APPROACH_SLOW
  static int8_t pasanganTerakhir = 0;
  static unsigned long waktuPasangan = 0;
  static bool perlambatanAktif = false;
  static unsigned long waktuPelanTerakhir = 0;
#endif

  bacaSensor();
#if CORNER_APPROACH_SLOW
  const unsigned long sekarang = millis();
  if (perlambatanAktif && sekarang - waktuPelanTerakhir >= CORNER_TEST_SLOW_HOLD_MS) {
    perlambatanAktif = false;
  }
#endif

#if CORNER_STOP_TEST
  if (state == ST_FOLLOW && totalAktif == 3 && sensorValue[2]) {
    const bool kiri = sensorValue[0] && sensorValue[1];
    const bool kanan = sensorValue[3] && sensorValue[4];
    if (kiri || kanan) {
      berhenti();
      stopSudutTerkunci = true;
      Serial.println(kiri ? F("[TES] STOP SUDUT KIRI S1-S5=11100")
                          : F("[TES] STOP SUDUT KANAN S1-S5=00111"));
      Serial.println(perlambatanAktif ? F("[TES] PERLAMBATAN=YA")
                                    : F("[TES] PERLAMBATAN=TIDAK"));
      return;
    }
  }

#endif

#if CORNER_APPROACH_SLOW
  int8_t pasangan = 0;
  if (state == ST_FOLLOW && totalAktif == 2 && sensorValue[2]) {
    if (sensorValue[1]) pasangan = -1;
    else if (sensorValue[3]) pasangan = 1;
  }
  if (pasangan != pasanganTerakhir) {
    pasanganTerakhir = pasangan;
    waktuPasangan = sekarang;
  }
  if (pasangan != 0 && sekarang - waktuPasangan >= CORNER_TEST_PAIR_MS) {
    perlambatanAktif = true;
    waktuPelanTerakhir = sekarang;
  }
#endif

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
#if CORNER_APPROACH_SLOW
      const float skala = (perlambatanAktif || jedaSudut) ? CORNER_TEST_PWM_SCALE : 1.0f;
      uint8_t r = langkahIkutiGaris(BASE_SPEED, skala);
#else
      uint8_t r = langkahIkutiGaris(BASE_SPEED);
#endif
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
            statistik.cntObstacle++;
            masukState(ST_STOP_ALERT);
          }
        } else {
          statistik.cntFalseAlarm++;          // sampel berikutnya lebih jauh: bukan obstacle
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
          statistik.cntFalseAlarm++;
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
        statistik.cntFalseAlarm++;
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
          if (t >= SIDE_MS) nextStep(B_CHECK_PAR);
          break;

        case B_CHECK_PAR:
        case B_CHECK_RETURN: {
          // nextStep sudah menghentikan motor. Tunggu sensor menghadap sisi dalam.
          if (t < SERVO_SETTLE_MS) break;
          const bool cekKembali = bypassStep == B_CHECK_RETURN;
          const uint16_t jarak = bacaJarakMedian();
          Serial.print(cekKembali ? F("[CEK] arah kembali cm=") : F("[CEK] arah sejajar cm="));
          Serial.println(jarak);
          if (jarak < MIN_CLEAR_CM) {
            fault(cekKembali ? F("ARAH KEMBALI TERHALANG") : F("ARAH SEJAJAR TERHALANG"));
          } else {
            nextStep(cekKembali ? B_PIVOT_IN : B_PIVOT_PAR);
          }
          break;
        }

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
            } else {
              passFarCnt = 0;
            }
          }
          if (passSeen && passFarCnt >= PASS_FAR_N) {
            nextStep(B_CLEAR);
          } else if (t >= PASS_MAX_MS) {
            statistik.cntPassTimeout++;   // obstacle tidak pernah "terlihat" / tidak lewat
            fault(F("PASS TIMEOUT"));
          }
          break;

        case B_CLEAR:
          jalankanMotor(BYPASS_SPEED, BYPASS_SPEED);
          if (t >= CLEAR_MS) nextStep(B_CHECK_RETURN);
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
          logSensorRealign(bypassKiri ? F("[REALIGN] pivot kiri") : F("[REALIGN] pivot kanan"));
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
      const bool garisTengah = sensorValue[2] && !sensorValue[0] && !sensorValue[4];
      if (garisTengah) {
        berhenti(); // jangan melewati garis sambil menunggu konfirmasi
        if (tSeen == 0) tSeen = millis();
        if (millis() - tSeen >= REALIGN_STABLE_MS) {
          berhenti();
          statistik.cntBypassOK++;
          tArmMarker = millis() + MARKER_REARM_MS;
          masukState(ST_RESUME);
          break;
        }
      } else {
        tSeen = 0;
        if (millis() - stateT < REALIGN_MAX_MS) {
          pivotArah(bypassKiri, REALIGN_SPEED);
        }
      }
      if (millis() - stateT >= REALIGN_MAX_MS) {
        fault(F("REALIGN TIMEOUT"));
        logSensorRealign(F("[REALIGN] posisi akhir"));
      }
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

  kirimTelemetri(state, jarakNow, errorTerakhir, statistik.cntBypassOK);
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
  if (jedaSudut) { blackStart = 0; return; }
  if (millis() < tArmMarker) { blackStart = 0; return; }
  if (totalAktif == 5) {
    if (blackStart == 0) blackStart = millis();
    else if (millis() - blackStart >= MARKER_CONFIRM_MS) {
      berhenti();
      masukState(ST_DEST);
      Serial.println(F("[EVT] DESTINATION_REACHED"));
      catatRingkasan(tMulai, statistik);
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
    case B_CHECK_PAR:
    case B_CHECK_RETURN:
      // Arah ini akan menjadi arah maju setelah pivot berikutnya.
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


// Mengambil sampel saat interval SRF05 terpenuhi. pulseIn dapat menunggu hingga 30 ms.
bool updateJarak() {
#if AKTIFKAN_OBSTACLE
  unsigned long now = millis();
  if (now < jarakBolehSetelah) return false;
  if (!siapBacaJarak()) return false;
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
uint8_t langkahIkutiGaris(float base, float skalaMotor) {
  const unsigned long sekarang = millis();
  if (jedaSudut) {
    if (sekarang - waktuSudut < CORNER_PAUSE_MS) {
      berhenti();
      return 1;
    }
    jedaSudut = false;
  }

  const bool garisDiTengah = sensorValue[2] && !sensorValue[0] && !sensorValue[4] &&
                            sensorValue[1] == sensorValue[3];
  if (garisDiTengah) {
    sudutSiap = true;
    waktuGarisTengah = sekarang;
  }

  if (sudutSiap && sekarang - waktuGarisTengah <= CORNER_APPROACH_MS &&
      totalAktif == 3 && sensorValue[2]) {
    const bool sudutKiri = sensorValue[0] && sensorValue[1];
    const bool sudutKanan = sensorValue[3] && sensorValue[4];
    if (sudutKiri || sudutKanan) {
      sudutSiap = false;
      jedaSudut = true;
      waktuSudut = sekarang;
      lastError = hitungErrorGaris();
      errorTerakhir = lastError;
      arahGarisTerakhir = sudutKiri ? -1 : 1;
      waktuArahGaris = sekarang;
      berhenti();
      Serial.println(sudutKiri ? F("[EVT] JEDA SUDUT KIRI") : F("[EVT] JEDA SUDUT KANAN"));
      return 1;
    }
  }

  if (totalAktif == 0) {
    const bool baruHilang = !lineLost;
    if (baruHilang) {
      lineLost = true;
      lostLineStart = millis();
    }
    const unsigned long durasiHilang = millis() - lostLineStart;
#if CORNER_APPROACH_SLOW && !CORNER_STOP_TEST
    // Error ±1,5 atau lebih berarti garis terakhir berada di tepi sensor.
    const bool langsungPivotTepi = fabs(lastError) >= CORNER_EDGE_ERROR;
#else
    const bool langsungPivotTepi = false;
#endif
    if (pernahBacaGaris && !langsungPivotTepi && durasiHilang < LINE_GAP_GRACE_MS) {
      const float koreksi = hitungOutputFuzzySugeno(lastError) * 0.5f;
      jalankanMotor(SEARCH_SPEED + koreksi, SEARCH_SPEED - koreksi);
      return 1;
    }
    if (pernahBacaGaris && fabs(lastError) <= 0.1f && durasiHilang < LINE_GAP_CENTER_MS) {
      jalankanMotor(SEARCH_SPEED, SEARCH_SPEED);
      return 1;
    }
    if (durasiHilang < LOST_LINE_TIMEOUT) {
      if (!pernahBacaGaris) {
        berhenti();
      } else if (arahGarisTerakhir != 0 &&
                 lostLineStart - waktuArahGaris <= LINE_TURN_HINT_MS) {
        pivotArah(arahGarisTerakhir < 0, langsungPivotTepi ? CORNER_EDGE_PIVOT_PWM : SEARCH_SPEED);
        if (langsungPivotTepi && baruHilang) {
          Serial.println(arahGarisTerakhir < 0 ? F("[EVT] PIVOT TEPI KIRI")
                                               : F("[EVT] PIVOT TEPI KANAN"));
        }
      } else {
        // Jika arah belum diketahui, sapu kiri sebentar lalu ke kanan.
        pivotArah(durasiHilang < LINE_GAP_CENTER_MS + LINE_SWEEP_FIRST_MS, SEARCH_SPEED);
      }
      return 1;
    }
    berhenti();
    return 2;
  }

  lineLost = false;

  pernahBacaGaris = true;
  float error = hitungErrorGaris();
  lastError = error;
  if (fabs(error) > 0.1f) {
    arahGarisTerakhir = error < 0 ? -1 : 1;
    waktuArahGaris = millis();
  }
  errorTerakhir = error;

#if CORNER_APPROACH_SLOW && !CORNER_STOP_TEST
  if (fabs(error) >= CORNER_EDGE_ERROR) {
    pivotArah(error < 0, CORNER_EDGE_PIVOT_PWM);
    return 0;
  }
#endif

  float output = hitungOutputFuzzySugeno(error);
  float kiriSpeed = base + output;
  float kananSpeed = base - output;
  jalankanMotor(kiriSpeed * skalaMotor, kananSpeed * skalaMotor);
  return 0;
}

// ============================================================
//                    TRANSISI STATE DAN FAULT
// ============================================================
void masukState(State s) {
  if (s != ST_FOLLOW && s != ST_CONFIRM && s != ST_RESUME) {
    jedaSudut = false;
    sudutSiap = false;
  }
  state = s;
  stateT = millis();
  tSeen = 0;
  blackStart = 0;
  catatState(s);
}

void fault(const __FlashStringHelper* pesan) {
  berhenti();
  servoKe(SERVO_TENGAH);
  statistik.cntFault++;
  Serial.print(F("[FAULT] "));
  Serial.println(pesan);
  masukState(ST_FAULT);
  catatRingkasan(tMulai, statistik);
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

}

void inisialisasiRobot() {
  inisialisasiRobotInternal();
}

void jalankanRobot() {
  jalankanRobotInternal();
}
