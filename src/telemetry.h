#pragma once

#include "obstacle_avoidance.h"

struct StatistikRobot {
  uint16_t cntObstacle;
  uint16_t cntFalseAlarm;
  uint16_t cntBypassOK;
  uint16_t cntPassTimeout;
  uint16_t cntFault;
};

void catatState(State state);
void catatRingkasan(unsigned long tMulai, const StatistikRobot& statistik);
void kirimTelemetri(State state, uint16_t jarak, float error, uint16_t bypassOk);
