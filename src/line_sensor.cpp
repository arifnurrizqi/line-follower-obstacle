#include "line_sensor.h"
#include "config.h"

int sensorValue[5];
int totalAktif = 0;

void inisialisasiSensorGaris() {
  pinMode(PIN_S1, INPUT);
  pinMode(PIN_S2, INPUT);
  pinMode(PIN_S3, INPUT);
  pinMode(PIN_S4, INPUT);
  pinMode(PIN_S5, INPUT);
}

static int bacaSatuSensor(uint8_t pin);

void bacaSensor() {
  sensorValue[0] = bacaSatuSensor(PIN_S1);
  sensorValue[1] = bacaSatuSensor(PIN_S2);
  sensorValue[2] = bacaSatuSensor(PIN_S3);
  sensorValue[3] = bacaSatuSensor(PIN_S4);
  sensorValue[4] = bacaSatuSensor(PIN_S5);
  totalAktif = sensorValue[0] + sensorValue[1] + sensorValue[2] +
               sensorValue[3] + sensorValue[4];
}

static int bacaSatuSensor(uint8_t pin) {
  int raw = digitalRead(pin);
  int kenaGaris = (raw == HIGH) ? 1 : 0;
  if (SENSOR_INVERT) kenaGaris = !kenaGaris;
  return kenaGaris;
}

float hitungErrorGaris() {
  if (totalAktif == 0) return 0.0;
  float weightedSum = (sensorValue[0] * -2) + (sensorValue[1] * -1) +
                      (sensorValue[2] * 0) + (sensorValue[3] * 1) +
                      (sensorValue[4] * 2);
  return weightedSum / (float)totalAktif;
}
