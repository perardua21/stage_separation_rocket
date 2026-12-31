#pragma once

#include <Arduino.h>

#include "board_pins.h"
#include "flight_config.h"

inline bool stageLinkConnected() {
  return digitalRead(BoardPins::kStageId) == LOW;
}

inline bool checkStageLinkAtBoot() {
  const uint32_t startMs = millis();
  while (millis() - startMs < FlightConfig::kStageLinkBootCheckMs) {
    if (!stageLinkConnected()) return false;
    delay(10);
  }
  return stageLinkConnected();
}
