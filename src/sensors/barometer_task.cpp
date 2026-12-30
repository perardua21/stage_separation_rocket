#include "sensors/barometer_task.h"

#include <Arduino.h>

#include <algorithm>
#include <array>
#include <cmath>

#include "flight_config.h"

namespace {
constexpr uint32_t kPeriodMs = 50;
constexpr uint32_t kBaselineDurationMs = 10000;
// ARM 때 다시 영점을 잡을 때는 센서가 이미 안정된 상태이므로 2 초면 된다.
constexpr uint32_t kRezeroDurationMs = 2000;
}  // namespace

bool BarometerTask::start(BaseType_t core) {
  return xTaskCreatePinnedToCore(entry, "barometer", 4096, this, 3, nullptr,
                                 core) == pdPASS;
}

void BarometerTask::entry(void* context) {
  static_cast<BarometerTask*>(context)->run();
}

void BarometerTask::run() {
  const bool ready = barometer_.begin();
  stats_.barometerStartup = ready ? RuntimeStats::Startup::Ready
                                  : RuntimeStats::Startup::Failed;

  // 1) 전원 투입 직후의 초기 영점. 이게 끝날 때까지 기압은 invalid 다.
  uint32_t initialStartMs = 0;
  bool haveBaseline = false;
  uint32_t initialSamples = 0;
  float initialSumM = 0.0f;
  float baselineAltitudeM = 0.0f;
  BoosterBootCheck bootCheck = boosterBootRecord_ ? BoosterBootCheck::Pending
                                                  : BoosterBootCheck::Normal;
  std::array<float, 3> bootAltitudes{};
  size_t bootAltitudeCount = 0;

  // 2) ARM 때의 재영점. 수집하는 동안에도 직전 영점으로 계속 valid 값을
  //    내보낸다. 새 평균이 완성되는 순간에만 영점을 교체한다. 그래서
  //    재영점 중에 발사되더라도 고도가 invalid 로 비는 구간이 없다.
  bool rezeroing = false;
  uint32_t rezeroStartMs = 0;
  uint32_t rezeroSamples = 0;
  float rezeroSumM = 0.0f;

  float filteredAltitudeM = 0.0f;
  float previousAltitudeM = 0.0f;
  uint32_t previousSampleMs = 0;
  std::array<float, 3> recentAltitudes{};
  size_t nextAltitude = 0;
  bool seedMedian = true;

  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    const uint32_t nowMs = millis();

    if (stats_.rezeroBarometer) {
      stats_.rezeroBarometer = false;
      if (haveBaseline) {
        rezeroing = true;
        rezeroStartMs = nowMs;
        rezeroSamples = 0;
        rezeroSumM = 0.0f;
        Serial.println("[BARO] re-zeroing (2 s)");
      }
    }
    if (stats_.abortRezeroBarometer) {
      stats_.abortRezeroBarometer = false;
      if (rezeroing) {
        rezeroing = false;
        Serial.println("[BARO] re-zero aborted (launch); keeping old zero");
      }
    }

    Bmp388Reading reading;
    if (ready && barometer_.read(reading, nowMs) && std::isfinite(reading.absoluteAltitudeM)) {
      bool valid = false;
      float verticalVelocityMps = 0.0f;

      if (bootCheck == BoosterBootCheck::Pending) {
        bootAltitudes[bootAltitudeCount++] = reading.absoluteAltitudeM;
        if (bootAltitudeCount == bootAltitudes.size()) {
          std::sort(bootAltitudes.begin(), bootAltitudes.end());
          const auto& saved = *boosterBootRecord_;
          const float relativeAltitudeM = bootAltitudes[1] - saved.groundAltitudeM;
          if (std::isfinite(relativeAltitudeM) &&
              FlightConfig::boosterRestartRecoveryNeeded(relativeAltitudeM)) {
            baselineAltitudeM = saved.groundAltitudeM;
            filteredAltitudeM = previousAltitudeM = relativeAltitudeM;
            previousSampleMs = reading.sampleMs;
            haveBaseline = valid = true;
            bootCheck = saved.chuteRequested ? BoosterBootCheck::RecoveryChuteRequested
                                            : BoosterBootCheck::Recovery;
            Serial.printf("[BARO] restored flight zero %.2f m abs; reboot altitude %.2f m\n",
                          baselineAltitudeM, relativeAltitudeM);
          } else {
            bootCheck = BoosterBootCheck::Normal;
          }
        }
      } else if (!haveBaseline) {
        // Give the baseline its full window after the HAL startup warmup.
        if (initialSamples == 0) initialStartMs = reading.sampleMs;
        initialSumM += reading.absoluteAltitudeM;
        ++initialSamples;
        if (nowMs - initialStartMs >= kBaselineDurationMs &&
            initialSamples > 0) {
          baselineAltitudeM = initialSumM / initialSamples;
          haveBaseline = true;
          Serial.printf("[BARO] zero = %.2f m abs\n", baselineAltitudeM);
        }
      } else {
        if (rezeroing) {
          rezeroSumM += reading.absoluteAltitudeM;
          ++rezeroSamples;
          if (nowMs - rezeroStartMs >= kRezeroDurationMs && rezeroSamples > 0) {
            baselineAltitudeM = rezeroSumM / rezeroSamples;
            rezeroing = false;
            // 영점이 튀므로 필터와 속도 이력을 같이 초기화한다. 그러지
            // 않으면 교체 직후 한 샘플에 큰 가짜 수직속도가 나온다.
            filteredAltitudeM = reading.absoluteAltitudeM - baselineAltitudeM;
            previousAltitudeM = filteredAltitudeM;
            previousSampleMs = 0;
            seedMedian = true;
            Serial.printf("[BARO] re-zero done = %.2f m abs\n",
                          baselineAltitudeM);
          }
        }

        const float relativeAltitudeM = reading.absoluteAltitudeM - baselineAltitudeM;
        if (seedMedian) {
          recentAltitudes.fill(relativeAltitudeM);
          nextAltitude = 0;
          seedMedian = false;
        }
        recentAltitudes[nextAltitude] = relativeAltitudeM;
        nextAltitude = (nextAltitude + 1) % recentAltitudes.size();
        auto sorted = recentAltitudes;
        std::sort(sorted.begin(), sorted.end());
        filteredAltitudeM =
            0.25f * sorted[1] + 0.75f * filteredAltitudeM;
        if (previousSampleMs != 0 && reading.sampleMs > previousSampleMs) {
          verticalVelocityMps =
              (filteredAltitudeM - previousAltitudeM) /
              ((reading.sampleMs - previousSampleMs) / 1000.0f);
        }
        previousAltitudeM = filteredAltitudeM;
        previousSampleMs = reading.sampleMs;
        valid = true;
      }

      SensorMessage message;
      message.source = SensorSource::Barometer;
      message.timestampMs = reading.sampleMs;
      message.altitudeM = filteredAltitudeM;
      message.verticalVelocityMps = verticalVelocityMps;
      message.valid = valid;
      message.boosterBootCheck = bootCheck;
      message.groundReferenceAltitudeM = baselineAltitudeM;
      if (xQueueSend(channels_.sensor, &message, 0) != pdTRUE) {
        ++stats_.droppedSensorSamples;
      }
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPeriodMs));
  }
}
