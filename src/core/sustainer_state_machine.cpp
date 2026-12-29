#include "core/flight_state_machine.h"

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
constexpr uint32_t kPreSeparationBarometerMaxAgeMs = 250;
constexpr float kSeparationDiagnosticTiltDeg = 20.0f;
constexpr float kSeparationDiagnosticVelocityMps = 30.0f;
constexpr float kSeparationDiagnosticAltitudeM = 45.0f;
constexpr uint32_t kSustainerIgnitionObserveMs = 1000;
constexpr float kSustainerIgnitionAccelerationG = 3.0f;
constexpr uint32_t kSustainerIgnitionHoldMs = 50;
constexpr uint32_t kSustainerImuMaxGapMs = 25;  // IMU 태스크 주기 10 ms

bool hasSustainerIgnitionAcceleration(const SensorSample& sample) {
  return sample.imuValid && std::isfinite(sample.accelerationG) &&
      sample.accelerationG >= kSustainerIgnitionAccelerationG;
}
}  // namespace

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
          altitudeCutoffMs - sample.barometerTimestampMs <= kPreSeparationBarometerMaxAgeMs;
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
          separationMs - sustainerRideAltitude_->timestampMs <= kPreSeparationBarometerMaxAgeMs) {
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
      const bool canObserveIgnition = diagnostic.withinWindow && diagnostic.afterMinDelay &&
          diagnostic.tiltOk && diagnostic.velocityOk && diagnostic.altitudeOk;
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
        sustainerIgnitingStartMs_ = now;
        if (sample.imuTimestampMs == now && hasSustainerIgnitionAcceleration(sample)) {
          sustainerAccelStartMs_ = now;
          sustainerLastAccelMs_ = now;
        }
        transition(update, FlightState::Igniting, ReasonCode::None, now);
      }
      break;
    }

    case FlightState::Igniting: {
      trackPeakAltitude(sample);
      if (elapsed(now, launchMs_, kSustainerApogeeTimeoutFromLaunchMs)) {
        transition(update, FlightState::Apogee, ReasonCode::ApogeeTimeout, now);
        break;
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
        if (elapsed(imuMs, *sustainerAccelStartMs_, kSustainerIgnitionHoldMs)) {
          sustainerIgnitionMs_ = now;
          transition(update, FlightState::Boost, ReasonCode::IgnitionDetected, now);
          break;
        }
      }
      if (observeMs >= kSustainerIgnitionObserveMs) {
        transition(update, FlightState::Recovery, ReasonCode::NoIgnition, now);
      }
      break;
    }

    case FlightState::Boost:
    case FlightState::Coast:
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
      break;
  }
}
