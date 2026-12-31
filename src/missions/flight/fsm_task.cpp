#include "missions/flight/fsm_task.h"

#include <Arduino.h>

#include <cmath>

#include "board_pins.h"
#include "hal/stage_link_input.h"
#include "missions/logging/flight_log_task.h"

namespace {
constexpr uint32_t kImuStaleMs = 200;
constexpr uint32_t kBarometerStaleMs = 250;
constexpr uint32_t kBoosterImuSilenceMs = 30;
constexpr uint32_t kBoosterPollMs = 5;

constexpr bool isForwardStale(uint32_t now, uint32_t previous, uint32_t limitMs) {
  const uint32_t ageMs = now - previous;
  // A small backward step appears in the upper half of the millis() range.
  return ageMs > limitMs && ageMs < 0x80000000u;
}

static_assert(!isForwardStale(1884u, 1885u, kImuStaleMs));
static_assert(!isForwardStale(1200u, 1000u, kImuStaleMs));
static_assert(isForwardStale(1201u, 1000u, kImuStaleMs));
static_assert(isForwardStale(200u, 0xffffffffu, kImuStaleMs));

bool isBoosterInFlight(FlightState state) {
  return state == FlightState::Launch || state == FlightState::Separating ||
         state == FlightState::Coast || state == FlightState::Recovery ||
         state == FlightState::Apogee || state == FlightState::Deploy;
}

void logSensorFault(const FlightSnapshot& snapshot, bool invalid, bool& wasInvalid,
                    ReasonCode reason, QueueHandle_t logQueue, RuntimeStats& stats) {
  if (invalid && !wasInvalid) {
    Serial.printf("[SENSOR FAULT] B %s %s at %lu ms\n",
                  flightStateName(snapshot.state), reasonCodeName(reason),
                  static_cast<unsigned long>(snapshot.timestampMs));
    FlightSnapshot event = snapshot;
    event.reason = reason;
    if (xQueueSend(logQueue, &event, 0) != pdTRUE) ++stats.droppedLogFrames;
  }
  wasInvalid = invalid;
}
}  // namespace

bool FsmTask::start(BaseType_t core) {
  return xTaskCreatePinnedToCore(entry, "fsm", 6144, this, 5, nullptr, core) ==
         pdPASS;
}

void FsmTask::entry(void* context) { static_cast<FsmTask*>(context)->run(); }

void FsmTask::run() {
  SensorMessage message;
  SensorSample sample;
  uint32_t lastBarometerMs = 0;
  uint32_t lastImuMs = 0;
  bool imuLossReported = false;
  bool boosterImuWasInvalid = false;
  bool boosterBarometerWasInvalid = false;
  std::optional<float> boosterGroundReferenceM;
  const bool isBooster = machine_.snapshot().role == VehicleRole::Booster;

  for (;;) {
    const auto state = static_cast<FlightState>(stats_.currentState);
    const bool initializing = state == FlightState::Init;
    const bool boosterInFlight = isBooster && isBoosterInFlight(state);
    const bool watchBoosterSensors = isBooster &&
        (state == FlightState::Armed || boosterInFlight);
    const bool watchSustainerRecovery = !isBooster &&
        (state == FlightState::Ride || state == FlightState::Separated ||
         state == FlightState::Igniting || state == FlightState::Boost ||
         state == FlightState::Coast || state == FlightState::Recovery ||
         state == FlightState::Apogee || state == FlightState::Deploy);
    const uint32_t lastStepMs = sample.timestampMs;
    const TickType_t wait = watchBoosterSensors ? pdMS_TO_TICKS(kBoosterPollMs)
        : (initializing || watchSustainerRecovery) ? pdMS_TO_TICKS(100) : portMAX_DELAY;
    const bool received = xQueueReceive(channels_.sensor, &message, wait) == pdTRUE;
    const bool receivedBarometer = received && message.source == SensorSource::Barometer;
    const bool receivedStageLink = received && message.source == SensorSource::StageLink;
    if (initializing) {
      using Startup = RuntimeStats::Startup;
      const Startup imu = stats_.imuStartup;
      const Startup barometer = stats_.barometerStartup;
      const Startup sd = stats_.sdStartup;
      const Startup radio = stats_.radioStartup;
      const Startup stageLink = stats_.stageLinkStartup;
      const bool separated = sample.separationDetected || (receivedStageLink && message.separationDetected);
      sample.peripheralsReady = (sd == Startup::Ready || sd == Startup::Skipped) &&
          radio == Startup::Ready &&
          stageLink == Startup::Ready && !separated && stageLinkConnected();
      if (isBooster && receivedBarometer) sample.boosterBootCheck = message.boosterBootCheck;
      const bool bootCheckPending = isBooster && sample.boosterBootCheck == BoosterBootCheck::Pending &&
          barometer != Startup::Failed;
      sample.initializationFailed = !bootCheckPending &&
          (imu == Startup::Failed || barometer == Startup::Failed || sd == Startup::Failed ||
           stageLink == Startup::Failed || separated);
    }
    const bool reportingStartupFailure = initializing && sample.initializationFailed && !receivedBarometer;
    bool evaluate = reportingStartupFailure;
    if (reportingStartupFailure) {
      sample.timestampMs = millis();
    } else if (received && message.source == SensorSource::Power) {
      if (message.valid) sample.batteryV = message.batteryV;
    } else if (receivedStageLink) {
      // 단방향 래치. 한 번 true 가 되면 내려가지 않는다.
      if (message.separationDetected && !sample.separationDetected) {
        sample.separationDetected = true;
        sample.separationTimestampMs = message.timestampMs;
        if (watchSustainerRecovery) {
          sample.timestampMs = millis();
          sample.imuValid = sample.imuValid &&
              !isForwardStale(sample.timestampMs, lastImuMs, kImuStaleMs);
          evaluate = true;
        }
      }
    } else if (receivedBarometer) {
      sample.altitudeM = message.altitudeM;
      sample.verticalVelocityMps = message.verticalVelocityMps;
      sample.barometerValid = message.valid;
      sample.barometerTimestampMs = message.timestampMs;
      lastBarometerMs = message.timestampMs;

      if (isBooster && message.valid && std::isfinite(message.groundReferenceAltitudeM)) {
        boosterGroundReferenceM = message.groundReferenceAltitudeM;
      }
      if (initializing && isBooster && sample.boosterBootCheck == BoosterBootCheck::Normal &&
          boosterFlightStore_.record() && !boosterFlightStore_.clear()) {
        Serial.println("[RECOVERY] failed to clear prior flight record");
      }
      const bool restoredBoosterReference = isBooster && message.valid &&
          (message.boosterBootCheck == BoosterBootCheck::Recovery ||
           message.boosterBootCheck == BoosterBootCheck::RecoveryChuteRequested);
      const bool startupBarometerUpdate = initializing &&
          (sample.initializationFailed || restoredBoosterReference);
      // IMU가 중단되면 기압계 샘플로 고도 기반 전이와 타임아웃을 평가한다.
      if (startupBarometerUpdate) {
        sample.timestampMs = message.timestampMs;
        evaluate = true;
      } else if (lastImuMs != 0 && isForwardStale(message.timestampMs, lastImuMs, kImuStaleMs)) {
        if (!boosterInFlight && !imuLossReported) {
          imuLossReported = true;
          Serial.printf("[FSM] IMU stale: baro=%lu ms, last_imu=%lu ms, diff=%lu ms\n",
                        static_cast<unsigned long>(message.timestampMs),
                        static_cast<unsigned long>(lastImuMs),
                        static_cast<unsigned long>(message.timestampMs - lastImuMs));
        }
        sample.timestampMs = message.timestampMs;
        sample.imuValid = false;
        sample.tiltDeg = kTiltUnavailableDeg;
        evaluate = true;
      }
    } else if (received) {
      lastImuMs = message.timestampMs;
      imuLossReported = false;
      sample.timestampMs = message.timestampMs;
      sample.imuTimestampMs = message.timestampMs;
      sample.accelerationG = message.accelerationG;
      sample.tiltDeg = message.tiltDeg;
      sample.integratedVelocityMps = message.integratedVelocityMps;
      sample.imuValid = message.valid;
      sample.barometerValid = sample.barometerValid &&
          !isForwardStale(message.timestampMs, lastBarometerMs, kBarometerStaleMs);
      evaluate = true;
    }

    if (!evaluate) {
      const uint32_t now = millis();
      const uint32_t imuLimitMs = boosterInFlight ? kBoosterImuSilenceMs : kImuStaleMs;
      // 센서 큐가 조용하거나 다른 입력만 올 때도 회수 타이머를 평가한다.
      const bool boosterPoll = watchBoosterSensors && isForwardStale(now, lastImuMs, imuLimitMs) &&
          isForwardStale(now, lastStepMs, kBoosterPollMs - 1);
      const bool sustainerPoll = watchSustainerRecovery &&
          isForwardStale(now, lastStepMs, kImuStaleMs);
      if (!boosterPoll && !sustainerPoll) {
        continue;
      }
      sample.timestampMs = now;
      sample.imuValid = false;
      sample.tiltDeg = kTiltUnavailableDeg;
      sample.barometerValid = sample.barometerValid &&
          !isForwardStale(now, lastBarometerMs, kBarometerStaleMs);
    }
    if ((isBooster || watchSustainerRecovery || state == FlightState::Ground) &&
        sample.timestampMs - lastStepMs >= 0x80000000u) {
      // 타이머 갱신 뒤 지연된 센서 메시지가 들어와도 FSM 시각은 역행하지 않는다.
      sample.timestampMs = lastStepMs;
    }

    // Commands are events. Consume all queued commands, retaining the newest
    // one for this state-machine update.
    ControlCommand pending = ControlCommand::None;
    ControlCommand command;
    while (xQueueReceive(channels_.command, &command, 0) == pdTRUE) {
      pending = command;
    }

    StateMachineUpdate update = machine_.step(sample, pending);
    update.snapshot.droppedLogFrames = stats_.droppedLogFrames;
    update.snapshot.droppedTelemetryFrames = stats_.droppedTelemetryFrames;
    stats_.pyroPermission = update.snapshot.pyroPermission;
    stats_.currentState = static_cast<uint8_t>(update.snapshot.state);
    // 화약이 터지는 구간에서는 배터리 레일을 100 Hz 로 받는다. 전압이
    // 얼마나 내려앉는지가 재설계 판단 근거가 된다.
    stats_.fastPowerSampling =
        update.snapshot.heaterArmed || update.snapshot.state == FlightState::Apogee;

    if (boosterInFlight || (isBooster && update.snapshot.state == FlightState::Launch)) {
      logSensorFault(update.snapshot, !sample.imuValid, boosterImuWasInvalid,
                     ReasonCode::ImuInvalid, channels_.log, stats_);
      logSensorFault(update.snapshot, !sample.barometerValid, boosterBarometerWasInvalid,
                     ReasonCode::BarometerInvalid, channels_.log, stats_);
    }

    if (update.stateChanged) {
      // ARM 에 들어간 순간 기압 영점을 다시 잡는다. 전원 투입 직후 10 초
      // 평균은 BMP388 이 안정되기 전 값이 섞여 실측 -9.6 m 오차가 남았다.
      if (update.snapshot.state == FlightState::Armed) {
        stats_.rezeroBarometer = true;
      }
      // 발사하거나 1단이 SAFE로 돌아가면 진행 중인 재영점을 취소한다.
      if (update.snapshot.state == FlightState::Launch ||
          update.snapshot.state == FlightState::Ride ||
          (isBooster && state == FlightState::Armed &&
           update.snapshot.state == FlightState::Safe)) {
        stats_.abortRezeroBarometer = true;
      }
      if (isBooster && update.snapshot.state == FlightState::Launch &&
          boosterGroundReferenceM && !boosterFlightStore_.save({*boosterGroundReferenceM, 0})) {
        Serial.println("[RECOVERY] failed to save booster ground reference");
      }
      if (isBooster && update.snapshot.state == FlightState::Ground &&
          boosterFlightStore_.record() && !boosterFlightStore_.clear()) {
        Serial.println("[RECOVERY] failed to clear booster flight record after landing");
      }
      Serial.printf("[FSM] %s -> %s (%s) at %lu ms\n",
                    update.snapshot.role == VehicleRole::Booster ? "B" : "S",
                    flightStateName(update.snapshot.state),
                    reasonCodeName(update.snapshot.reason),
                    static_cast<unsigned long>(update.snapshot.timestampMs));
      if (update.snapshot.state == FlightState::Boost) {
        Serial.printf("[S2 BOOST] T_ign=%lu ms\n",
                      static_cast<unsigned long>(update.snapshot.sustainerIgnitionMs));
      }
    }

    if (update.snapshot.separationDiagnosticValid) {
      Serial.print("[S2 SEP CHECK] ");
      writeSeparationDiagnosticRow(Serial, update.snapshot);
    }

    if (update.actuatorCommandValid) {
      if (isBooster && update.actuator.channel == ActuatorChannel::Heater2 &&
          update.actuator.enabled && boosterFlightStore_.record()) {
        auto record = *boosterFlightStore_.record();
        record.chuteRequested = 1;
        if (!boosterFlightStore_.save(record)) Serial.println("[RECOVERY] failed to save CH2 request");
      }
      if (xQueueSend(channels_.actuator, &update.actuator, 0) != pdTRUE) {
        // The command could not be delivered to the output task.
      }
    }
    if (update.snapshot.state != FlightState::Init &&
        update.snapshot.state != FlightState::Safe &&
        update.snapshot.state != FlightState::Fault &&
        xQueueSend(channels_.log, &update.snapshot, 0) != pdTRUE) {
      ++stats_.droppedLogFrames;
    }
    if (xQueueOverwrite(channels_.telemetry, &update.snapshot) != pdTRUE) {
      ++stats_.droppedTelemetryFrames;
    }

    digitalWrite(BoardPins::kLedGreen,
                 update.snapshot.state == FlightState::Safe ||
                         update.snapshot.state == FlightState::Ground
                     ? HIGH
                     : LOW);
    digitalWrite(BoardPins::kLedRed,
                 update.snapshot.state == FlightState::Armed ||
                         update.snapshot.state == FlightState::Apogee ||
                         update.snapshot.state == FlightState::Fault
                     ? HIGH
                     : LOW);
  }
}
