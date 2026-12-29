#include "missions/logging/flight_log_task.h"

#include "board_pins.h"
#include "flight_config.h"

#if defined(NURA_INDOOR_NO_SD) && NURA_INDOOR_NO_SD && \
    defined(NURA_ENABLE_HEATER_OUTPUTS) && NURA_ENABLE_HEATER_OUTPUTS
#error "The SD-free indoor test requires heater outputs to be disabled."
#endif

void writeCsvRow(Print& out, const FlightSnapshot& frame) {
  out.printf("%lu,%s,%s,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%lu,%lu,%u,%u\n",
             static_cast<unsigned long>(frame.timestampMs),
             frame.role == VehicleRole::Booster ? "BOOSTER" : "SUSTAINER",
             flightStateName(frame.state), reasonCodeName(frame.reason),
             frame.sensor.accelerationG, frame.sensor.altitudeM,
             frame.sensor.verticalVelocityMps, frame.sensor.tiltDeg,
             frame.sensor.integratedVelocityMps, frame.sensor.batteryV,
             frame.maxAltitudeM,
             static_cast<unsigned long>(frame.droppedLogFrames),
             static_cast<unsigned long>(frame.droppedTelemetryFrames),
             frame.separationSeen ? 1u : 0u, frame.heaterArmed ? 1u : 0u);
}

bool FlightLogTask::start(BaseType_t core) {
  return xTaskCreatePinnedToCore(entry, "flight_log", 6144, this, 2, nullptr,
                                 core) == pdPASS;
}

void FlightLogTask::entry(void* context) {
  static_cast<FlightLogTask*>(context)->run();
}

void FlightLogTask::run() {
  File file;
#if defined(NURA_INDOOR_NO_SD) && NURA_INDOOR_NO_SD
  Serial.println("[SD] skipped (INDOOR TEST; USB logs)");
  stats_.sdStartup = RuntimeStats::Startup::Skipped;
#else
  sdSpi_.begin(BoardPins::kSdSck, BoardPins::kSdMiso, BoardPins::kSdMosi,
               BoardPins::kSdCs);
  const bool sdReady = SD.begin(BoardPins::kSdCs, sdSpi_, 16000000);
  Serial.printf("[SD] %s\n", sdReady ? "mounted" : "NOT MOUNTED");
  if (sdReady) {
    file = SD.open("/flight.csv", FILE_APPEND);
    if (!file) {
      Serial.println("[SD] /flight.csv open FAILED");
    } else if (file.size() == 0) {
      file.println("ms,role,state,reason,accel_g,alt_m,vel_mps,tilt_deg,"
                   "integrated_vel_mps,battery_v,max_alt_m,log_drop,tlm_drop,"
                   "sep,heat_arm");
    }
  }
  stats_.sdStartup = file ? RuntimeStats::Startup::Ready
                          : RuntimeStats::Startup::Failed;
#endif

  FlightSnapshot frame;
  uint32_t rowsSinceFlush = 0;
  uint32_t lastWriteMs = 0;
  uint32_t groundStartMs = 0;
  bool onGround = false;
  FlightState lastWrittenState = FlightState::Init;
  for (;;) {
    const TickType_t wait = file && onGround
                               ? pdMS_TO_TICKS(FlightConfig::kDescentLogPeriodMs)
                               : portMAX_DELAY;
    if (xQueueReceive(channels_.log, &frame, wait) != pdTRUE) {
      if (file && onGround &&
          millis() - groundStartMs >= FlightConfig::kGroundLogMs) {
        file.close();
      }
      continue;
    }
    if (frame.state == FlightState::Ground && !onGround) {
      onGround = true;
      groundStartMs = frame.timestampMs;
    }
    if (onGround && frame.timestampMs - groundStartMs >= FlightConfig::kGroundLogMs) {
      if (file) file.close();
      continue;
    }
    if ((frame.state == FlightState::Deploy || frame.state == FlightState::Ground) &&
        frame.state == lastWrittenState &&
        frame.timestampMs - lastWriteMs < FlightConfig::kDescentLogPeriodMs) {
      continue;
    }
    if (file) {
      writeCsvRow(file, frame);
      lastWrittenState = frame.state;
      lastWriteMs = frame.timestampMs;
      // 화약이 터지는 구간에서는 전원이 끊길 수 있으므로 매 줄 flush 한다.
      if (frame.heaterArmed || frame.state == FlightState::Apogee ||
          frame.reason == ReasonCode::ImuInvalid ||
          frame.reason == ReasonCode::BarometerInvalid ||
          ++rowsSinceFlush >= 20) {
        file.flush();
        rowsSinceFlush = 0;
      }
    }
  }
}
