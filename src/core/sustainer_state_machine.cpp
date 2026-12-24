#include "core/flight_state_machine.h"

#include "flight_config.h"

namespace {
constexpr uint32_t kSustainerApogeeEarliestFromLaunchMs = 2000;
constexpr uint32_t kSustainerApogeeTimeoutFromLaunchMs = 9000;  // 스택 시뮬레이션 필요
constexpr uint32_t kSustainerDeployDelayMs = 500;
constexpr uint32_t kSustainerApogeeDurationMs = 2000;
constexpr uint32_t kSustainerLandingTimeoutMs = 140000;
constexpr float kSustainerFastDescentMps = 15.0f;
constexpr uint32_t kSustainerFastDescentConfirmMs = 1000;
}  // namespace

void FlightStateMachine::stepSustainer(StateMachineUpdate& update,
                                       const SensorSample& sample,
                                       ControlCommand command) {
  const uint32_t now = sample.timestampMs;
  switch (state_) {
    case FlightState::Init:
      if (sample.initializationFailed) {
        transition(update, FlightState::Fault, ReasonCode::InitFailed, now);
      } else if (sample.imuValid && sample.barometerValid && sample.peripheralsReady) {
        transition(update, FlightState::Safe, ReasonCode::None, now);
      }
      break;

    case FlightState::Safe:
      if (command == ControlCommand::Arm) {
        transition(update, FlightState::Armed, ReasonCode::None, now);
      }
      break;

    case FlightState::Armed:
      if (confirmed(sample.imuValid &&
                        sample.accelerationG >= FlightConfig::kLaunchThresholdG,
                    launchCount_, FlightConfig::kLaunchSamples)) {
        transition(update, FlightState::Ride, ReasonCode::LaunchDetected, now);
        maxAltitudeM_ = sample.altitudeM;
      }
      break;

    case FlightState::Ride:
      // 탑승 상승 중에 1단 모터 연소 종료를 감지한다.
      if (sample.imuValid &&
          elapsed(now, launchMs_, FlightConfig::kBurnoutEarliestMs)) {
        confirmed(sample.accelerationG <= FlightConfig::kBurnoutThresholdG,
                  burnoutCount_, FlightConfig::kBurnoutSamples);
      }
      if (burnoutCount_ >= FlightConfig::kBurnoutSamples) {
        transition(update, FlightState::Coast, ReasonCode::BurnoutDetected, now);
      } else if (elapsed(now, launchMs_, FlightConfig::kBurnoutTimeoutMs)) {
        transition(update, FlightState::Coast, ReasonCode::BurnoutTimeout, now);
      }
      break;

    case FlightState::Coast:
      trackPeakAltitude(sample);
      if (elapsed(now, launchMs_, kSustainerApogeeTimeoutFromLaunchMs)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeTimeout, now);
        break;
      }
      if (!sample.barometerValid) {
        apogeeCount_ = 0;
        // 기압이 무효일 때 단간 분리 신호를 보조 정점 신호로 쓴다.
        if (separationSeen_) {
          transition(update, FlightState::Apogee, ReasonCode::SeparationDetected, now);
        }
        break;
      }
      if (!elapsed(now, launchMs_, kSustainerApogeeEarliestFromLaunchMs) ||
          maxAltitudeM_ < FlightConfig::kMinApogeeAltitudeM) {
        apogeeCount_ = 0;
        break;
      }
      if (lastApogeeBarometerMs_ == sample.barometerTimestampMs) break;
      lastApogeeBarometerMs_ = sample.barometerTimestampMs;
      if (confirmed(sample.altitudeM < maxAltitudeM_ - FlightConfig::kApogeeDropM &&
                        sample.verticalVelocityMps <= 0.0f,
                    apogeeCount_, FlightConfig::kApogeeSamples)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeDetected, now);
      }
      break;

    case FlightState::Apogee:
      if (deployStep_ != DeployStep::Complete) {
        runDeploySequence(update, now, ActuatorChannel::Heater2,
                          ActuatorChannel::None, kSustainerDeployDelayMs);
      } else if (elapsed(now, apogeeMs_, kSustainerApogeeDurationMs)) {
        transition(update, FlightState::Deploy, reason_, now);
      }
      break;

    case FlightState::Deploy:
      if (sample.barometerValid &&
          sample.verticalVelocityMps < -kSustainerFastDescentMps) {
        if (!fastDescentStartMs_) fastDescentStartMs_ = sample.barometerTimestampMs;
        fastDescent_ = elapsed(sample.barometerTimestampMs, *fastDescentStartMs_,
                               kSustainerFastDescentConfirmMs);
      } else {
        fastDescentStartMs_.reset();
        fastDescent_ = false;
      }
      updateLanding(update, sample,
                    elapsed(now, primaryDeployMs_, kSustainerLandingTimeoutMs));
      break;

    case FlightState::Ground:
    case FlightState::Fault:
      break;

    // 이 구성에서 서스테이너가 진입하지 않는 상태.
    case FlightState::Launch:
    case FlightState::Separating:
    case FlightState::Separated:
    case FlightState::Igniting:
    case FlightState::Boost:
    case FlightState::Recovery:
      break;
  }
}
