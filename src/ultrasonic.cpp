#include "ultrasonic.h"
#include "config.h"

namespace {
unsigned long triggerTerakhir = 0;
}

void inisialisasiUltrasonik() {
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
}

bool siapBacaJarak() {
  return millis() - triggerTerakhir >= INTERVAL_JARAK_MS;
}

uint16_t bacaJarakSekali() {
  const unsigned long jeda = millis() - triggerTerakhir;
  if (jeda < INTERVAL_JARAK_MS) delay(INTERVAL_JARAK_MS - jeda);
  triggerTerakhir = millis();
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  const unsigned long durasiUs = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (durasiUs == 0) return JARAK_JAUH_CM;
  // Jarak (cm) = durasi (us) * 0,0343 / 2, dibulatkan ke bawah.
  return static_cast<uint16_t>(durasiUs * 343UL / 20000UL);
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
