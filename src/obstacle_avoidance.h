#pragma once

#include <Arduino.h>

enum State : uint8_t {
  ST_START, ST_FOLLOW, ST_CONFIRM, ST_STOP_ALERT, ST_SCAN, ST_BYPASS,
  ST_SEARCH, ST_REALIGN, ST_RESUME, ST_DEST, ST_FAULT
};

void inisialisasiRobot();
void jalankanRobot();
