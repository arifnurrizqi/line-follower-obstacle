#include "fuzzy_sugeno.h"

// ---------------------- FUZZY SUGENO (TIDAK DIUBAH) ----------------------
const float Z_NB = -150.0;
const float Z_NS = -90.0;
const float Z_Z = 0.0;
const float Z_PS = 90.0;
const float Z_PB = 150.0;

// ============================================================
//                     FUZZY LOGIC SUGENO (ASLI)
// ============================================================
static float mfBahuKiri(float x, float a, float b) {
  if (x <= a) return 1.0;
  if (x >= b) return 0.0;
  return (b - x) / (b - a);
}

static float mfBahuKanan(float x, float a, float b) {
  if (x <= a) return 0.0;
  if (x >= b) return 1.0;
  return (x - a) / (b - a);
}

static float mfSegitiga(float x, float a, float b, float c) {
  if (x <= a || x >= c) return 0.0;
  if (x == b) return 1.0;
  if (x < b) return (x - a) / (b - a);
  return (c - x) / (c - b);
}

float hitungOutputFuzzySugeno(float error) {
  float muNB = mfBahuKiri(error, -2.0, -1.0);
  float muNS = mfSegitiga(error, -2.0, -1.0, 0.0);
  float muZ = mfSegitiga(error, -1.0, 0.0, 1.0);
  float muPS = mfSegitiga(error, 0.0, 1.0, 2.0);
  float muPB = mfBahuKanan(error, 1.0, 2.0);

  float pembilang = (muNB * Z_NB) + (muNS * Z_NS) + (muZ * Z_Z) +
                    (muPS * Z_PS) + (muPB * Z_PB);
  float penyebut = muNB + muNS + muZ + muPS + muPB;

  if (penyebut < 0.0001) return 0.0;
  return pembilang / penyebut;
}
