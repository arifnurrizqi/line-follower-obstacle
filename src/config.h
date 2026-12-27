#pragma once

#include <Arduino.h>

// ---------------------- SAKLAR KOMPILASI ----------------------
#ifndef MODE_TES
#define MODE_TES 0          // 0=normal, 1=tes jarak, 2=tes servo, 3=tes belok
#endif
#ifndef AKTIFKAN_OBSTACLE
#define AKTIFKAN_OBSTACLE 1
#endif

#ifndef CORNER_STOP_TEST
#define CORNER_STOP_TEST 0
#endif

#ifndef CORNER_APPROACH_SLOW
#define CORNER_APPROACH_SLOW 0
#endif

#if CORNER_APPROACH_SLOW
const unsigned long CORNER_TEST_PAIR_MS = 25;
const unsigned long CORNER_TEST_SLOW_HOLD_MS = 120;
#if CORNER_STOP_TEST
const float CORNER_TEST_PWM_SCALE = 0.75f;
#else
const float CORNER_TEST_PWM_SCALE = 0.90f;
#endif
const float CORNER_EDGE_ERROR = 1.5f;
#endif

// ---------------------- KONFIGURASI MOTOR ----------------------
// M1/M2 = KIRI, M3/M4 = KANAN (sesuai wiring asli)
const uint8_t KANAL_KIRI_DEPAN = 1;
const uint8_t KANAL_KIRI_BELAKANG = 2;
const uint8_t KANAL_KANAN_DEPAN = 3;
const uint8_t KANAL_KANAN_BELAKANG = 4;

// ---------------------- KONFIGURASI SENSOR GARIS ----------------------
const uint8_t PIN_S1 = A0;
const uint8_t PIN_S2 = A1;
const uint8_t PIN_S3 = A2;
const uint8_t PIN_S4 = A3;
const uint8_t PIN_S5 = A4;
const bool SENSOR_INVERT = true; // putih=HIGH, hitam=LOW (sudah dikonfirmasi)

// ---------------------- SENSOR JARAK + SERVO (ASUMSI PIN) ----------------------
const uint8_t PIN_TRIG = A5;
const uint8_t PIN_ECHO = 2;
const uint8_t PIN_SERVO = 10;

const uint8_t SERVO_KIRI = 170;   // arah sensor menghadap KIRI robot
const uint8_t SERVO_TENGAH = 90;  // menghadap depan
const uint8_t SERVO_KANAN = 10;   // arah sensor menghadap KANAN robot
const unsigned long SERVO_SETTLE_MS = 400;

// ---------------------- KECEPATAN ----------------------
const uint8_t BASE_SPEED = 160;
const uint8_t SEARCH_SPEED = 100;
const uint8_t CORNER_EDGE_PIVOT_PWM = 120;
const uint8_t CONFIRM_SPEED = 120;  // kecepatan saat konfirmasi obstacle
const uint8_t BYPASS_SPEED = 120;   // maju saat manuver bypass
const uint8_t TURN_SPEED = 140;     // pivot 90 derajat
const uint8_t REALIGN_SPEED = TURN_SPEED; // sama dengan PWM pivot bypass yang dikalibrasi

const unsigned long LINE_GAP_GRACE_MS = 250; // toleransi putus baca sesaat
const unsigned long LINE_GAP_CENTER_MS = 450; // maju pelan jika garis terakhir di tengah
const unsigned long LINE_TURN_HINT_MS = 400; // umur maksimum petunjuk sisi
const unsigned long LINE_SWEEP_FIRST_MS = 350; // pivot kiri pertama tanpa petunjuk
const unsigned long LOST_LINE_TIMEOUT = 1500;
const unsigned long CORNER_PAUSE_MS = 60; // jeda motor saat mendeteksi sudut siku
const unsigned long CORNER_APPROACH_MS = 500; // pola terpusat harus baru terlihat

// ---------------------- JARAK / OBSTACLE ----------------------
const uint16_t D_DECISION_CM = 25;   // mulai konfirmasi avoidance (20-25 cm)
const uint16_t D_EMERGENCY_CM = 10;  // berhenti darurat
const uint8_t CONFIRM_N = 3;         // jumlah sampel berurutan untuk konfirmasi
const uint16_t MIN_CLEAR_CM = 30;    // ruang bebas minimum agar sisi dianggap aman
const uint16_t JARAK_JAUH_CM = 400;  // nilai bila tidak ada echo
const unsigned long ECHO_TIMEOUT_US = 30000UL; // 30 ms
const unsigned long INTERVAL_JARAK_MS = 60;   // minimal antar-ukur SRF05

// ---------------------- PARAMETER BYPASS (HARUS DIKALIBRASI!) ----------------------
// Semua angka di bawah ini ADALAH TEBAKAN AWAL. Ukur di robot Anda.
const unsigned long TURN_90_MS = 1200;       // lama pivot 90 derajat pada TURN_SPEED
const unsigned long SIDE_MS = 1200;          // maju menyamping untuk menjauhi obstacle
const unsigned long PASS_MAX_MS = 6000;     // batas maju sejajar obstacle
const unsigned long CLEAR_MS = 800;        // maju tambahan agar bodi belakang lolos
const unsigned long STEP_PAUSE_MS = 100;    // jeda berhenti antar-langkah manuver
const uint16_t PASS_NEAR_CM = 40;           // obstacle dianggap "terlihat" di samping
const uint16_t PASS_FAR_CM = 50;            // obstacle dianggap "terlewati"
const uint8_t PASS_FAR_N = 3;               // sampel berurutan untuk "terlewati"

const unsigned long SEARCH_TIMEOUT_MS = 5000;  // reacquisition maksimum (naskah: 5 s)
const unsigned long LINE_CONFIRM_MS = 30;      // garis valid minimal sekian ms
const unsigned long REALIGN_MAX_MS = 2500;
const unsigned long REALIGN_STABLE_MS = 30;
const unsigned long RESUME_MS = 800;           // rampa kecepatan
const unsigned long STOP_SETTLE_MS = 400;

// ---------------------- MARKER TUJUAN ----------------------
const unsigned long MARKER_CONFIRM_MS = 250;   // semua sensor hitam minimal sekian ms
const unsigned long MARKER_ARM_MS = 3000;      // marker diabaikan setelah mulai
const unsigned long MARKER_REARM_MS = 500;     // setelah bypass selesai
const unsigned long START_DELAY_MS = 3000;

const unsigned long TELEMETRI_MS = 200;
