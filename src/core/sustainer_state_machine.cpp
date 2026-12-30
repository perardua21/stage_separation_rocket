#include "core/flight_state_machine.h"

#include <algorithm>
#include <cmath>

#include "flight_config.h"

namespace {
constexpr uint32_t kSustainerApogeeEarliestFromLaunchMs = 2000;
constexpr uint32_t kSustainerApogeeTimeoutFromLaunchMs = 9000;  // 무동력 경로 임시값
constexpr uint32_t kSustainerDeployDelayMs = 500;
constexpr uint32_t kSustainerApogeeDurationMs = 2000;
constexpr uint32_t kSustainerLandingTimeoutMs = 140000;
constexpr float kSustainerFastDescentMps = 15.0f;
constexpr uint32_t kSustainerFastDescentConfirmMs = 1000;
constexpr uint32_t kSeparationDiagnosticMinMs = 500;
constexpr uint32_t kSeparationDiagnosticMaxMs = 1500;
constexpr uint32_t kSustainerBarometerMaxAgeMs = 250;
constexpr float kSeparationDiagnosticTiltDeg = 20.0f;
constexpr float kSeparationDiagnosticVelocityMps = 30.0f;
constexpr float kSeparationDiagnosticAltitudeM = 45.0f;
constexpr uint32_t kSustainerIgnitionObserveMs = 1500;
constexpr float kSustainerIgnitionAccelerationG = 3.0f;
constexpr uint32_t kSustainerIgnitionHoldMs = 50;
constexpr uint32_t kSustainerIgnitionBarometerLockoutMs = 500;
constexpr uint32_t kSustainerImuMaxGapMs = 25;  // IMU 태스크 주기 10 ms

constexpr float kSustainerBoostBurnoutG = 2.0f;
constexpr uint32_t kSustainerBoostBurnoutHoldMs = 50;
constexpr uint32_t kSustainerBoostEarliestMs = 1000;
constexpr uint32_t kSustainerBoostTimeoutMs = 2200;
constexpr uint32_t kSustainerApogeeEarliestFromIgnitionMs = 6000;
constexpr uint32_t kSustainerApogeeTimeoutFromIgnitionMs = 12000;
constexpr float kGravityMps2 = 9.80665f;

bool hasSustainerIgnitionAcceleration(const SensorSample& sample) {
  return sample.imuValid && std::isfinite(sample.accelerationG) &&
      sample.accelerationG >= kSustainerIgnitionAccelerationG;
}
}  // namespace

bool FlightStateMachine::sustainerIgnitionBarometerLocked(uint32_t barometerMs) const {
  // 검사 시각이 아닌 기압 샘플의 측정 시각으로 재개 여부를 판단한다.
  const uint32_t resumeMs = sustainerIgnitionMs_ + kSustainerIgnitionBarometerLockoutMs;
  return sustainerIgnitionDetected_ && barometerMs - resumeMs >= 0x80000000u;
}

void FlightStateMachine::recordSustainerSeparation(StateMachineUpdate& update,
                                                   const SensorSample& sample) {
  auto& diagnostic = *sustainerSeparation_;
  const uint32_t sinceSeparationMs = sample.timestampMs - diagnostic.separationMs;
  const bool afterMinDelay = sinceSeparationMs >= kSeparationDiagnosticMinMs;
  const bool withinWindow = sinceSeparationMs <= kSeparationDiagnosticMaxMs;
  const bool tiltOk = sample.imuValid && sample.tiltDeg >= 0.0f &&
      sample.tiltDeg < kSeparationDiagnosticTiltDeg;
  const bool velocityOk = sample.imuValid && std::isfinite(sample.integratedVelocityMps) &&
      sample.integratedVelocityMps > kSeparationDiagnosticVelocityMps;
  update.reportSeparationDiagnostic = update.stateChanged ||
      diagnostic.afterMinDelay != afterMinDelay || diagnostic.withinWindow != withinWindow ||
      diagnostic.tiltOk != tiltOk || diagnostic.velocityOk != velocityOk;
  diagnostic.afterMinDelay = afterMinDelay;
  diagnostic.withinWindow = withinWindow;
  diagnostic.tiltOk = tiltOk;
  diagnostic.velocityOk = velocityOk;
}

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

    case FlightState::Ride: {
      const uint32_t separationMs = sample.separationTimestampMs;
      const bool separated = sample.separationDetected &&
          separationMs - launchMs_ < 0x80000000u && now - separationMs < 0x80000000u;
      const uint32_t altitudeCutoffMs = separated ? separationMs : now;
      const bool recentAltitude = sample.barometerValid && std::isfinite(sample.altitudeM) &&
          altitudeCutoffMs - sample.barometerTimestampMs <= kSustainerBarometerMaxAgeMs;
      if (!separated || recentAltitude) trackPeakAltitude(sample);
      if (elapsed(now, launchMs_, kSustainerApogeeTimeoutFromLaunchMs)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeTimeout, now);
        break;
      }
      if (recentAltitude) {
        sustainerRideAltitude_ = BarometerAltitude{sample.barometerTimestampMs, sample.altitudeM};
      }
      if (!separated) break;

      auto& diagnostic = sustainerSeparation_.emplace();
      diagnostic.separationMs = separationMs;
      if (sustainerRideAltitude_ &&
          separationMs - sustainerRideAltitude_->timestampMs <= kSustainerBarometerMaxAgeMs) {
        diagnostic.altitudeValid = true;
        diagnostic.preSeparationAltitudeM = sustainerRideAltitude_->altitudeM;
        diagnostic.altitudeOk = diagnostic.preSeparationAltitudeM >= kSeparationDiagnosticAltitudeM;
      }
      transition(update, FlightState::Separated, ReasonCode::SeparationDetected, now);
      recordSustainerSeparation(update, sample);
      break;
    }

    case FlightState::Separated: {
      recordSustainerSeparation(update, sample);
      const auto& diagnostic = *sustainerSeparation_;
      const bool canObserveIgnition = !sustainerIgnitionPermanentlyInhibited_ &&
          diagnostic.withinWindow && diagnostic.afterMinDelay && diagnostic.tiltOk &&
          diagnostic.velocityOk && diagnostic.altitudeOk;
      if (sample.imuValid && std::isfinite(sample.tiltDeg) &&
          sample.tiltDeg >= kSeparationDiagnosticTiltDeg) {
        transition(update, FlightState::Recovery, ReasonCode::Tilt, now);
      } else if (!canObserveIgnition &&
                 elapsed(now, diagnostic.separationMs, kSeparationDiagnosticMaxMs)) {
        ReasonCode reason = ReasonCode::SeparationWindowExpired;
        if (!diagnostic.tiltOk) {
          reason = ReasonCode::ImuInvalid;
        } else if (!diagnostic.velocityOk) {
          reason = ReasonCode::LowVelocity;
        } else if (!diagnostic.altitudeValid) {
          reason = ReasonCode::BarometerInvalid;
        } else if (!diagnostic.altitudeOk) {
          reason = ReasonCode::LowAltitude;
        }
        transition(update, FlightState::Recovery, reason, now);
      } else if (elapsed(now, launchMs_, kSustainerApogeeTimeoutFromLaunchMs)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeTimeout, now);
      } else if (canObserveIgnition) {
        // if (sample.imuTimestampMs == now && hasSustainerIgnitionAcceleration(sample)) {
        //   sustainerAccelStartMs_ = now;
        //   sustainerLastAccelMs_ = now;
        // }
        sustainerIgnitingStartMs_ = now;
        sustainerAccelStartMs_.reset();
        sustainerLastAccelMs_.reset();

        transition(update, FlightState::Igniting, ReasonCode::None, now);
      }
      break;
    }

    case FlightState::Igniting: {
      if (elapsed(now, launchMs_, kSustainerApogeeTimeoutFromLaunchMs)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeTimeout, now);
        break;
      }

      if (deployStep_ != DeployStep::Complete) {
        runDeploySequence(update, now, ActuatorChannel::Heater1, 0);
      }

      const uint32_t observeMs = now - sustainerIgnitingStartMs_;
      const uint32_t imuMs = sample.imuTimestampMs;
      if (!hasSustainerIgnitionAcceleration(sample) || now - imuMs > kSustainerImuMaxGapMs) {
        sustainerAccelStartMs_.reset();
        sustainerLastAccelMs_.reset();
      } else if (observeMs <= kSustainerIgnitionObserveMs &&
                 imuMs - sustainerIgnitingStartMs_ <= observeMs &&
                 sustainerLastAccelMs_ != imuMs) {
        if (!sustainerLastAccelMs_ || imuMs - *sustainerLastAccelMs_ > kSustainerImuMaxGapMs) {
          sustainerAccelStartMs_ = imuMs;
        }
        sustainerLastAccelMs_ = imuMs;
        if (!sustainerIgnitionDetected_ && elapsed(imuMs, *sustainerAccelStartMs_, kSustainerIgnitionHoldMs)) {
            sustainerIgnitionMs_ = now;
            sustainerIgnitionDetected_ = true;
        }
      }
      if (sample.barometerValid && std::isfinite(sample.altitudeM) &&
          !sustainerIgnitionBarometerLocked(sample.barometerTimestampMs)) {
        if (!sustainerIgnitionDetected_) {
          sustainerPreIgnitionAltitude_ = {sample.barometerTimestampMs, sample.altitudeM};
        }
        trackPeakAltitude(sample);
      }
      if (sustainerIgnitionDetected_ && deployStep_ == DeployStep::Complete) {
        transition(update, FlightState::Boost, ReasonCode::IgnitionDetected, now);
      } else if (!sustainerIgnitionDetected_ && observeMs >= kSustainerIgnitionObserveMs &&
                 deployStep_ == DeployStep::Complete) {
        transition(update, FlightState::Recovery, ReasonCode::NoIgnition, now);
      }
      break;
    }

    case FlightState::Boost: {
      trackPeakAltitude(sample);
      if (elapsed(now, sustainerIgnitionMs_, kSustainerBoostTimeoutMs)) {
        transition(update, FlightState::Coast, ReasonCode::BoostTimeout, now);
        break;
      }

      const uint32_t imuMs = sample.imuTimestampMs;
      if (!sample.imuValid || !std::isfinite(sample.accelerationG) ||
          sample.accelerationG > kSustainerBoostBurnoutG ||
          now - imuMs > kSustainerImuMaxGapMs) {
        sustainerBurnoutStartMs_.reset();
        sustainerLastBurnoutImuMs_.reset();
        break;
      }

      if (sustainerLastBurnoutImuMs_) {
        const uint32_t gapMs = imuMs - *sustainerLastBurnoutImuMs_;
        if (gapMs == 0 || gapMs >= 0x80000000u) break;
        if (gapMs > kSustainerImuMaxGapMs) sustainerBurnoutStartMs_.reset();
      }
      if (!sustainerBurnoutStartMs_) sustainerBurnoutStartMs_ = imuMs;
      sustainerLastBurnoutImuMs_ = imuMs;

      if (elapsed(now, sustainerIgnitionMs_, kSustainerBoostEarliestMs) &&
          elapsed(imuMs, *sustainerBurnoutStartMs_, kSustainerBoostBurnoutHoldMs)) {
        transition(update, FlightState::Coast, ReasonCode::BoostBurnout, now);
      }
      break;
    }
    case FlightState::Coast: {
      if (elapsed(now, sustainerIgnitionMs_, kSustainerApogeeTimeoutFromIgnitionMs)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeTimeout, now);
        break;
      }

      if (!sample.barometerValid || !std::isfinite(sample.altitudeM)) {
        apogeeCount_ = 0;
        break;
      }
      const uint32_t barometerMs = sample.barometerTimestampMs;
      const uint32_t ageMs = now - barometerMs;
      // 기압 메시지의 시각이 현재 IMU 갱신 시각보다 앞서면 다음 갱신에서 평가한다.
      if (ageMs >= 0x80000000u) break;
      if (ageMs > kSustainerBarometerMaxAgeMs) {
        apogeeCount_ = 0;
        break;
      }
      if (lastApogeeBarometerMs_) {
        const uint32_t gapMs = barometerMs - *lastApogeeBarometerMs_;
        if (gapMs == 0 || gapMs >= 0x80000000u) break;
        if (gapMs > kSustainerBarometerMaxAgeMs) apogeeCount_ = 0;
      }
      lastApogeeBarometerMs_ = barometerMs;
      trackPeakAltitude(sample);

      const bool velocityValid = std::isfinite(sample.verticalVelocityMps);
      if (confirmed(elapsed(barometerMs, sustainerIgnitionMs_,
                            kSustainerApogeeEarliestFromIgnitionMs) &&
                        sample.altitudeM < maxAltitudeM_ - FlightConfig::kApogeeDropM &&
                        velocityValid &&
                        sample.verticalVelocityMps <= 0.0f,
                    apogeeCount_, FlightConfig::kApogeeSamples)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeDetected, now);
        break;
      }

      if (velocityValid) {
        // 공기저항을 제외한 관성 상승 거리. 하강 중에는 추가 상승 거리가 0이다.
        const float ascentMps = std::max(0.0f, sample.verticalVelocityMps);
        const float predictedApogeeM =
            sample.altitudeM + ascentMps * ascentMps / (2.0f * kGravityMps2);
        if (std::isfinite(predictedApogeeM)) update.predictedApogeeM = predictedApogeeM;
      }
      break;
    }

    case FlightState::Recovery:
      trackPeakAltitude(sample);
      if (elapsed(now, launchMs_, kSustainerApogeeTimeoutFromLaunchMs)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeTimeout, now);
        break;
      }
      if (!sample.barometerValid) {
        apogeeCount_ = 0;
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
        runDeploySequence(update, now, ActuatorChannel::Heater2, kSustainerDeployDelayMs);
      } else if (elapsed(now, apogeeMs_, kSustainerApogeeDurationMs)) {
        transition(update, FlightState::Deploy, reason_, now);
      }
      break;

    case FlightState::Deploy: {
      if (elapsed(now, apogeeMs_, kSustainerLandingTimeoutMs)) {
        transition(update, FlightState::Ground, ReasonCode::LandingTimeout, now);
        break;
      }

      const uint32_t barometerMs = sample.barometerTimestampMs;
      const uint32_t ageMs = now - barometerMs;
      if (!sample.barometerValid || !std::isfinite(sample.altitudeM) ||
          (ageMs > kSustainerBarometerMaxAgeMs && ageMs < 0x80000000u)) {
        sustainerLastDescentBarometerMs_.reset();
        fastDescentStartMs_.reset();
        fastDescent_ = false;
        break;
      }
      if (ageMs >= 0x80000000u) break;

      const uint32_t gapMs =
          barometerMs - sustainerLastDescentBarometerMs_.value_or(barometerMs);
      if (sustainerLastDescentBarometerMs_ && (gapMs == 0 || gapMs >= 0x80000000u)) break;
      if (!sustainerLastDescentBarometerMs_ || gapMs > kSustainerBarometerMaxAgeMs) {
        landingWindowStartMs_ = barometerMs;
        landingMinAltitudeM_ = landingMaxAltitudeM_ = sample.altitudeM;
        fastDescentStartMs_.reset();
        fastDescent_ = false;
      }
      sustainerLastDescentBarometerMs_ = barometerMs;

      if (std::isfinite(sample.verticalVelocityMps) &&
          sample.verticalVelocityMps < -kSustainerFastDescentMps) {
        if (!fastDescentStartMs_) fastDescentStartMs_ = barometerMs;
        fastDescent_ = elapsed(barometerMs, *fastDescentStartMs_, kSustainerFastDescentConfirmMs);
      } else {
        fastDescentStartMs_.reset();
        fastDescent_ = false;
      }
      SensorSample landingSample = sample;
      landingSample.timestampMs = barometerMs;
      updateLanding(update, landingSample, false);
      break;
    }

    case FlightState::Ground:
      // 로깅 종료, LoRa 비콘과 부저는 각 태스크에서 처리한다.
      break;

    case FlightState::Fault:
      break;

    // 이 구성에서 서스테이너가 진입하지 않는 상태.
    case FlightState::Launch:
    case FlightState::Separating:
      break;
  }
}
