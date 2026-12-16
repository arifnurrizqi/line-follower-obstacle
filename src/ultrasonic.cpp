#include "ultrasonic.h"
#include "config.h"

void inisialisasiUltrasonik() {
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
}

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
