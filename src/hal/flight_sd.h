#pragma once

#include <SD.h>
#include <SPI.h>

#include "board_pins.h"

inline bool mountFlightSd(SPIClass& spi) {
  constexpr uint32_t kSdSpiHz = 16000000;
  spi.begin(BoardPins::kSdSck, BoardPins::kSdMiso, BoardPins::kSdMosi,
            BoardPins::kSdCs);
  if (!SD.begin(BoardPins::kSdCs, spi, kSdSpiHz)) return false;
  if (SD.cardType() != CARD_NONE) return true;
  SD.end();
  return false;
}
