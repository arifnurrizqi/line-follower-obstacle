#include "motor.h"
#include "config.h"
#include <AFMotor.h>

namespace {
AF_DCMotor motorKiriDepan(KANAL_KIRI_DEPAN);
AF_DCMotor motorKiriBelakang(KANAL_KIRI_BELAKANG);
AF_DCMotor motorKananDepan(KANAL_KANAN_DEPAN);
AF_DCMotor motorKananBelakang(KANAL_KANAN_BELAKANG);
}

static void setSisiMotor(AF_DCMotor &motorDepan, AF_DCMotor &motorBelakang, float speed);

void inisialisasiMotor() {
  motorKananDepan.setSpeed(BASE_SPEED);
  motorKananBelakang.setSpeed(BASE_SPEED);
  motorKiriDepan.setSpeed(BASE_SPEED);
  motorKiriBelakang.setSpeed(BASE_SPEED);
  berhenti();
}

void jalankanMotor(float kiriSpeed, float kananSpeed) {
  setSisiMotor(motorKiriDepan, motorKiriBelakang, kiriSpeed);
  setSisiMotor(motorKananDepan, motorKananBelakang, kananSpeed);
}

static void setSisiMotor(AF_DCMotor &motorDepan, AF_DCMotor &motorBelakang, float speed) {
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
