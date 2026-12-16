#include "telemetry.h"
#include "config.h"

namespace {
unsigned long tTelemetri = 0;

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
}

void catatState(State state) {
  Serial.print(F("[STATE] "));
  Serial.println(namaState(state));
}

void catatRingkasan(unsigned long tMulai, const StatistikRobot& statistik) {
  Serial.print(F("[RINGKAS] waktu_ms="));
  Serial.print(millis() - tMulai);
  Serial.print(F(" obstacle="));
  Serial.print(statistik.cntObstacle);
  Serial.print(F(" false_alarm="));
  Serial.print(statistik.cntFalseAlarm);
  Serial.print(F(" bypass_ok="));
  Serial.print(statistik.cntBypassOK);
  Serial.print(F(" pass_timeout="));
  Serial.print(statistik.cntPassTimeout);
  Serial.print(F(" fault="));
  Serial.println(statistik.cntFault);
}

// Baris data log (5 Hz), mudah disalin ke spreadsheet:
//   $STATE,jarak_cm,error_x100,marker,bypass_ok
void kirimTelemetri(State state, uint16_t jarakNow, float errorTerakhir, uint16_t cntBypassOK) {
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
