#include "core/flight_state_machine.h"

#include <cmath>

#include "flight_config.h"

namespace {
constexpr uint32_t kBoosterSeparationTimeoutFromLaunchMs = 2500;
constexpr uint32_t kBoosterSeparationBarometerLockoutMs = 500;
// 정점 강제전이 시각은 분리 후 부스터를 가정한 설계서 기준값이다.
constexpr uint32_t kBoosterApogeeEarliestFromLaunchMs = 3500;
constexpr uint32_t kBoosterApogeeTimeoutFromLaunchMs = 6200;
// 미분리 스택 시뮬레이션으로 회수 시각을 확정하기 전까지 기존 임시값을 유지한다.
constexpr uint32_t kBoosterRecoveryApogeeTimeoutFromLaunchMs = 6200;
constexpr uint32_t kBoosterApogeeMinDurationMs = 2000;
constexpr uint32_t kBoosterLandingTimeoutMs = 40000;
constexpr float kBoosterFastDescentMps = 15.0f;
constexpr uint32_t kBoosterFastDescentConfirmMs = 1000;
}  // namespace

bool FlightStateMachine::boosterBarometerLocked(uint32_t barometerMs) const {
  return boosterSeparationMs_ &&
      barometerMs - (*boosterSeparationMs_ + kBoosterSeparationBarometerLockoutMs) >= 0x80000000u;
}

void FlightStateMachine::stepBooster(StateMachineUpdate& update,
                                     const SensorSample& sample,
                                     ControlCommand command) {
  const uint32_t now = sample.timestampMs;
  switch (state_) {
    case FlightState::Init:
      if (sample.barometerValid && std::isfinite(sample.altitudeM) &&
          (sample.boosterBootCheck == BoosterBootCheck::Recovery ||
           sample.boosterBootCheck == BoosterBootCheck::RecoveryChuteRequested)) {
        boosterChuteAlreadyRequested_ =
            sample.boosterBootCheck == BoosterBootCheck::RecoveryChuteRequested;
        // T0는 재부팅으로 사라졌으므로 회수 타이머는 다시 시작한다.
        launchMs_ = now;
        maxAltitudeM_ = sample.altitudeM;
        transition(update, FlightState::Recovery, ReasonCode::RebootRecovery, now);
      } else if (sample.initializationFailed) {
        transition(update, FlightState::Fault, ReasonCode::InitFailed, now);
      } else if (sample.imuValid && sample.barometerValid && sample.peripheralsReady) {
        transition(update, FlightState::Safe, ReasonCode::None, now);
      }
      break;

    case FlightState::Safe:
      if (command == ControlCommand::Arm && sample.imuValid && sample.barometerValid) {
        transition(update, FlightState::Armed, ReasonCode::None, now);
      }
      break;

    case FlightState::Armed:
      if (!sample.imuValid || !sample.barometerValid) {
        transition(update, FlightState::Safe,
                   sample.imuValid ? ReasonCode::BarometerInvalid : ReasonCode::ImuInvalid,
                   now);
      } else if (confirmed(sample.accelerationG >= FlightConfig::kLaunchThresholdG,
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
        transition(update, FlightState::Separating, ReasonCode::BurnoutDetected, now);
      } else if (elapsed(now, launchMs_, FlightConfig::kBurnoutTimeoutMs)) {
        transition(update, FlightState::Separating, ReasonCode::BurnoutTimeout, now);
      }
      break;

    case FlightState::Separating: {
      const uint32_t separationMs = sample.separationTimestampMs;
      const bool separationConfirmed = sample.separationDetected &&
          separationMs - launchMs_ <= kBoosterSeparationTimeoutFromLaunchMs &&
          now - separationMs < 0x80000000u;
      if (separationConfirmed && !boosterSeparationMs_) {
        boosterSeparationMs_ = separationMs;
        if (boosterBarometerLocked(sample.barometerTimestampMs)) lastSample_.barometerValid = false;
      }

      // J7이 먼저 확인되어도 CH1 및 공통 전원 OFF까지 이 상태에서 완료한다.
      if (deployStep_ != DeployStep::Complete) {
        runDeploySequence(update, now, ActuatorChannel::Heater1, 0);
        break;
      }
      if (boosterSeparationMs_) {
        transition(update, FlightState::Coast, ReasonCode::SeparationDetected, now);
      } else if (elapsed(now, launchMs_, kBoosterSeparationTimeoutFromLaunchMs)) {
        transition(update, FlightState::Recovery, ReasonCode::NoSeparation, now);
      }
      break;
    }

    case FlightState::Coast: {
      if (elapsed(now, launchMs_, kBoosterApogeeTimeoutFromLaunchMs)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeTimeout, now);
        break;
      }
      const bool firstCoastSample = !lastApogeeBarometerMs_;
      if (!acceptApogeeBarometerSample(sample)) break;
      if (firstCoastSample) maxAltitudeM_ = sample.altitudeM;
      else trackPeakAltitude(sample);

      const bool detectionEnabled = elapsed(sample.barometerTimestampMs, launchMs_,
                                            kBoosterApogeeEarliestFromLaunchMs);
      if (confirmApogeeDrop(sample, detectionEnabled)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeDetected, now);
      } else {
        update.predictedApogeeM = predictApogeeAltitude(sample);
      }
      break;
    }

    case FlightState::Recovery:
      trackPeakAltitude(sample);
      if (elapsed(now, launchMs_, kBoosterRecoveryApogeeTimeoutFromLaunchMs)) {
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
      if (deployStep_ != DeployStep::Complete) {
        runDeploySequence(update, now, ActuatorChannel::Heater2, 0);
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
    case FlightState::Ride:
    case FlightState::Separated:
    case FlightState::Igniting:
    case FlightState::Boost:
      break;
  }
}
