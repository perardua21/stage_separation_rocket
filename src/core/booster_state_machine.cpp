#include "core/flight_state_machine.h"

#include "flight_config.h"

namespace {
// 정점 강제전이 시각은 분리 후 부스터를 가정한 설계서 기준값이다.
constexpr uint32_t kBoosterApogeeEarliestFromLaunchMs = 3500;
constexpr uint32_t kBoosterApogeeTimeoutFromLaunchMs = 6200;
constexpr uint32_t kBoosterApogeeMinDurationMs = 2000;
constexpr uint32_t kBoosterLandingTimeoutMs = 40000;
constexpr float kBoosterFastDescentMps = 15.0f;
constexpr uint32_t kBoosterFastDescentConfirmMs = 1000;
constexpr bool kBoosterBackupChargeFitted = false;
}  // namespace

void FlightStateMachine::stepBooster(StateMachineUpdate& update,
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
        transition(update, FlightState::Launch, ReasonCode::LaunchDetected, now);
        maxAltitudeM_ = sample.altitudeM;
      }
      break;

    case FlightState::Launch:
      if (confirmed(sample.imuValid &&
                        elapsed(now, launchMs_, FlightConfig::kBurnoutEarliestMs) &&
                        sample.accelerationG <= FlightConfig::kBurnoutThresholdG,
                    burnoutCount_, FlightConfig::kBurnoutSamples)) {
        transition(update, FlightState::Coast, ReasonCode::BurnoutDetected, now);
      } else if (elapsed(now, launchMs_, FlightConfig::kBurnoutTimeoutMs)) {
        transition(update, FlightState::Coast, ReasonCode::BurnoutTimeout, now);
      }
      break;

    case FlightState::Coast:
      trackPeakAltitude(sample);
      if (elapsed(now, launchMs_, kBoosterApogeeTimeoutFromLaunchMs)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeTimeout, now);
        break;
      }
      if (!sample.barometerValid ||
          !elapsed(now, launchMs_, kBoosterApogeeEarliestFromLaunchMs) ||
          maxAltitudeM_ < FlightConfig::kMinApogeeAltitudeM) {
        apogeeCount_ = 0;
        break;
      }
      // IMU 주기마다 같은 기압 샘플을 중복 집계하지 않는다.
      if (lastApogeeBarometerMs_ == sample.barometerTimestampMs) break;
      lastApogeeBarometerMs_ = sample.barometerTimestampMs;
      if (confirmed(sample.altitudeM < maxAltitudeM_ - FlightConfig::kApogeeDropM &&
                        sample.verticalVelocityMps <= 0.0f,
                    apogeeCount_, FlightConfig::kApogeeSamples)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeDetected, now);
      }
      break;

    case FlightState::Apogee:
      // CH1 한 발로 분리와 1단 낙하산을 함께 구동한다.
      if (deployStep_ != DeployStep::Complete) {
        constexpr auto backup = kBoosterBackupChargeFitted
            ? ActuatorChannel::Heater2 : ActuatorChannel::None;
        runDeploySequence(update, now, ActuatorChannel::Heater1, backup, 0);
      } else if (elapsed(now, apogeeMs_, kBoosterApogeeMinDurationMs)) {
        transition(update, FlightState::Deploy, reason_, now);
      }
      break;

    case FlightState::Deploy:
      if (sample.barometerValid &&
          sample.verticalVelocityMps < -kBoosterFastDescentMps) {
        if (!fastDescentStartMs_) fastDescentStartMs_ = sample.barometerTimestampMs;
        fastDescent_ = elapsed(sample.barometerTimestampMs, *fastDescentStartMs_,
                               kBoosterFastDescentConfirmMs);
      } else {
        fastDescentStartMs_.reset();
        fastDescent_ = false;
      }
      updateLanding(update, sample,
                    elapsed(now, primaryDeployMs_, kBoosterLandingTimeoutMs));
      break;

    case FlightState::Ground:
    case FlightState::Fault:
      break;

    // 이 구성에서 부스터가 진입하지 않는 상태.
    case FlightState::Separating:
    case FlightState::Ride:
    case FlightState::Separated:
    case FlightState::Igniting:
    case FlightState::Boost:
    case FlightState::Recovery:
      break;
  }
}
