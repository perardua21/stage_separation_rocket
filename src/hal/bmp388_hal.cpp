#include "hal/bmp388_hal.h"

#include <Wire.h>
#include <cmath>

#include "board_pins.h"

namespace {
constexpr float kSeaLevelPressureHpa = 1013.25f;
constexpr uint8_t kMinDiscardedStartupSamples = 3;
constexpr uint32_t kStartupWarmupMs = 750;
}

bool Bmp388Hal::begin() {
  Wire.begin(BoardPins::kBmpSda, BoardPins::kBmpScl, 400000);
  if (!device_.begin_I2C(0x77, &Wire)) return false;
  chipId_ = device_.chipID();
  // BMP388 reports chip ID 0x50. Reject a BMP390 (0x60) so an unintended
  // sensor substitution cannot silently change the flight configuration.
  if (chipId_ != BMP3_CHIP_ID) return false;
  device_.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
  device_.setPressureOversampling(BMP3_OVERSAMPLING_8X);
  device_.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
  device_.setOutputDataRate(BMP3_ODR_25_HZ);
  firstSuccessfulReadMs_ = 0;
  discardedStartupSamples_ = 0;
  return true;
}

bool Bmp388Hal::read(Bmp388Reading& reading, uint32_t nowMs) {
  if (!device_.performReading()) return false;
  // Start conversions without publishing the startup readings. A successful
  // bus read immediately after boot can still contain an initial outlier.
  if (discardedStartupSamples_ < kMinDiscardedStartupSamples) {
    if (discardedStartupSamples_ == 0) firstSuccessfulReadMs_ = nowMs;
    ++discardedStartupSamples_;
    return false;
  }
  if (nowMs - firstSuccessfulReadMs_ < kStartupWarmupMs) return false;
  if (!std::isfinite(device_.pressure) || device_.pressure <= 0.0f ||
      !std::isfinite(device_.temperature)) return false;
  reading.sampleMs = nowMs;
  reading.pressurePa = device_.pressure;
  reading.temperatureC = device_.temperature;
  // readAltitude() would trigger another conversion via readPressure().
  const float pressureHpa = reading.pressurePa / 100.0f;
  reading.absoluteAltitudeM =
      44330.0f * (1.0f - std::pow(pressureHpa / kSeaLevelPressureHpa, 0.1903f));
  return true;
}
