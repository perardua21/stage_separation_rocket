#include "missions/logging/flight_log_task.h"

#include <LittleFS.h>

#include "board_pins.h"
#include "flight_config.h"

#if defined(NURA_INDOOR_NO_SD) && NURA_INDOOR_NO_SD && \
    defined(NURA_ENABLE_HEATER_OUTPUTS) && NURA_ENABLE_HEATER_OUTPUTS
#error "The SD-free indoor test requires heater outputs to be disabled."
#endif

namespace {
void writeFlightLogHeader(File& file) {
  if (file.size() != 0) return;
  file.println("ms,role,state,reason,accel_g,alt_m,vel_mps,tilt_deg,"
               "integrated_vel_mps,battery_v,max_alt_m,log_drop,tlm_drop,"
               "sep,heat_arm");
}
}  // namespace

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

void writeSeparationDiagnosticRow(Print& out, const FlightSnapshot& frame) {
  const auto& diagnostic = frame.separationDiagnostic;
  out.printf("%lu,%lu,%lu,%.3f,%.3f,%.3f,%u,%u,%u,%u,%u,%u\n",
             static_cast<unsigned long>(frame.timestampMs),
             static_cast<unsigned long>(diagnostic.separationMs),
             static_cast<unsigned long>(frame.timestampMs - diagnostic.separationMs),
             diagnostic.preSeparationAltitudeM, frame.sensor.tiltDeg,
             frame.sensor.integratedVelocityMps, diagnostic.altitudeValid ? 1u : 0u,
             diagnostic.afterMinDelay ? 1u : 0u, diagnostic.withinWindow ? 1u : 0u,
             diagnostic.tiltOk ? 1u : 0u, diagnostic.velocityOk ? 1u : 0u,
             diagnostic.altitudeOk ? 1u : 0u);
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
  File flashFile;
  File apogeeFile;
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
    } else {
      writeFlightLogHeader(file);
    }
    const char* apogeePath = role_ == VehicleRole::Booster ? "/s1_coast_apogee.csv"
                                                         : "/s2_coast_apogee.csv";
    apogeeFile = SD.open(apogeePath, FILE_APPEND);
    if (!apogeeFile) {
      Serial.printf("[SD] %s open FAILED\n", apogeePath);
    } else if (apogeeFile.size() == 0) {
      apogeeFile.println("ms,baro_ms,alt_m,vel_mps,predicted_apogee_m");
    }
  }
  if (role_ == VehicleRole::Sustainer) {
    // 기존 파일을 보존하기 위해 마운트 실패 시 자동 포맷하지 않는다.
    if (LittleFS.begin(false)) {
      flashFile = LittleFS.open("/s2_recovery.csv", FILE_APPEND);
      if (flashFile) writeFlightLogHeader(flashFile);
    }
    Serial.printf("[FLASH] /s2_recovery.csv %s\n", flashFile ? "ready" : "unavailable");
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
    const TickType_t wait = (file || flashFile) && onGround
                               ? pdMS_TO_TICKS(FlightConfig::kDescentLogPeriodMs)
                               : portMAX_DELAY;
    if (xQueueReceive(channels_.log, &frame, wait) != pdTRUE) {
      if (onGround && millis() - groundStartMs >= FlightConfig::kGroundLogMs) {
        if (file) file.close();
        if (flashFile) flashFile.close();
      }
      continue;
    }
    if (frame.state == FlightState::Ground && !onGround) {
      onGround = true;
      groundStartMs = frame.timestampMs;
    }
    if (apogeeFile) {
      if (frame.apogeePredictionValid) {
        apogeeFile.printf("%lu,%lu,%.3f,%.3f,%.3f\n",
                          static_cast<unsigned long>(frame.timestampMs),
                          static_cast<unsigned long>(frame.sensor.barometerTimestampMs),
                          frame.sensor.altitudeM, frame.sensor.verticalVelocityMps,
                          frame.predictedApogeeM);
      } else if (frame.state == FlightState::Apogee || frame.state == FlightState::Deploy ||
                 frame.state == FlightState::Ground) {
        apogeeFile.close();
      }
    }
    if (onGround && frame.timestampMs - groundStartMs >= FlightConfig::kGroundLogMs) {
      if (file) file.close();
      if (flashFile) flashFile.close();
      continue;
    }
    const bool recoveryFrame = frame.state == FlightState::Deploy ||
                               frame.state == FlightState::Ground;
    if (recoveryFrame && frame.state == lastWrittenState &&
        frame.timestampMs - lastWriteMs < FlightConfig::kDescentLogPeriodMs) {
      continue;
    }
    if (file) {
      if (frame.separationDiagnosticValid) {
        File separationLog = SD.open("/s2_separation.csv", FILE_APPEND);
        if (separationLog) {
          if (separationLog.size() == 0) {
            separationLog.println("ms,sep_ms,since_sep_ms,pre_sep_alt_m,tilt_deg,"
                                  "integrated_vel_mps,alt_valid,min_delay_ok,window_ok,"
                                  "tilt_ok,velocity_ok,altitude_ok");
          }
          writeSeparationDiagnosticRow(separationLog, frame);
          separationLog.close();
        } else {
          Serial.println("[SD] /s2_separation.csv open FAILED");
        }
      }
      writeCsvRow(file, frame);
    }
    if (flashFile && recoveryFrame) writeCsvRow(flashFile, frame);
    if (file || (flashFile && recoveryFrame)) {
      lastWrittenState = frame.state;
      lastWriteMs = frame.timestampMs;
      // 화약이 터지는 구간에서는 전원이 끊길 수 있으므로 매 줄 flush 한다.
      if (frame.heaterArmed || frame.state == FlightState::Apogee ||
          frame.reason == ReasonCode::ImuInvalid ||
          frame.reason == ReasonCode::BarometerInvalid ||
          ++rowsSinceFlush >= 20) {
        if (file) file.flush();
        if (apogeeFile && frame.state == FlightState::Coast) apogeeFile.flush();
        if (flashFile && recoveryFrame) flashFile.flush();
        rowsSinceFlush = 0;
      }
    }
  }
}
