#include "core/flight_state_machine.h"

#include <algorithm>

#include "flight_config.h"

FlightStateMachine::FlightStateMachine(VehicleRole role) : role_(role) {}

bool FlightStateMachine::elapsed(uint32_t now, uint32_t start,
                                 uint32_t duration) {
  return now - start >= duration;
}

bool FlightStateMachine::confirmed(bool condition, uint8_t& count,
                                   uint8_t required) {
  count = condition ? static_cast<uint8_t>(count + 1) : 0;
  return count >= required;
}

StateMachineUpdate FlightStateMachine::step(const SensorSample& sample,
                                            ControlCommand command) {
  lastSample_ = sample;
  StateMachineUpdate update;
  const bool separationBarometerLocked = state_ == FlightState::Separated ||
      (sustainerBarometerResumeMs_ &&
       sample.barometerTimestampMs - *sustainerBarometerResumeMs_ >= 0x80000000u);
  if (separationBarometerLocked || sustainerIgnitionBarometerLocked(sample.barometerTimestampMs)) {
    lastSample_.barometerValid = false;
  }

  // 분리는 한 번 감지하면 연결 상태와 관계없이 유지한다.
  if (sample.separationDetected ||
      command == ControlCommand::BenchSeparationDetected) {
    separationSeen_ = true;
    lastSample_.separationDetected = true;
  }

  if (command == ControlCommand::Disarm && state_ == FlightState::Armed) {
    transition(update, FlightState::Safe, ReasonCode::None, sample.timestampMs);
  } else if (role_ == VehicleRole::Booster) {
    stepBooster(update, sample, command);
  } else {
    stepSustainer(update, lastSample_, command);
  }

  if (separationBarometerLocked || state_ == FlightState::Separated) {
    // Report the frozen altitude separately from the validity of a live sample.
    const bool altitudeValid = sustainerSeparation_->altitudeValid;
    lastSample_.altitudeM = sustainerSeparation_->preSeparationAltitudeM;
    lastSample_.verticalVelocityMps = 0.0f;
    lastSample_.barometerTimestampMs = altitudeValid ? sustainerRideAltitude_->timestampMs : 0;
    lastSample_.barometerValid = false;
  } else if (sustainerIgnitionBarometerLocked(sample.barometerTimestampMs)) {
    const auto& frozenAltitude = sustainerPreIgnitionAltitude_
        ? sustainerPreIgnitionAltitude_ : sustainerRideAltitude_;
    lastSample_.altitudeM = frozenAltitude ? frozenAltitude->altitudeM : 0.0f;
    lastSample_.barometerTimestampMs = frozenAltitude ? frozenAltitude->timestampMs : 0;
    lastSample_.verticalVelocityMps = 0.0f;
    lastSample_.barometerValid = false;
  }

  update.snapshot = snapshot();
  update.snapshot.separationDiagnosticValid = update.reportSeparationDiagnostic;
  if (update.predictedApogeeM) {
    update.snapshot.apogeePredictionValid = true;
    update.snapshot.predictedApogeeM = *update.predictedApogeeM;
  }
  return update;
}

void FlightStateMachine::transition(StateMachineUpdate& update,
                                    FlightState next, ReasonCode reason,
                                    uint32_t nowMs) {
  if (state_ == next) return;
  // A sample stamped on the exit tick may have been acquired before the transition.
  if (state_ == FlightState::Separated) sustainerBarometerResumeMs_ = nowMs + 1;
  state_ = next;
  reason_ = reason;
  launchCount_ = 0;
  burnoutCount_ = 0;
  apogeeCount_ = 0;
  lastApogeeBarometerMs_.reset();
  fastDescentStartMs_.reset();
  fastDescent_ = false;
  update.stateChanged = true;

  if (next == FlightState::Launch || next == FlightState::Ride) {
    launchMs_ = nowMs;
  }
  if (next == FlightState::Coast && role_ == VehicleRole::Booster) {
    coastMs_ = nowMs;
    coastReason_ = reason;
    advanceDeployStep(DeployStep::BeforeArm, nowMs);
  }

  if (next == FlightState::Igniting) {
    sustainerIgnitionDetected_ = false;
    sustainerPreIgnitionAltitude_.reset();
    advanceDeployStep(DeployStep::BeforeArm, nowMs);
  }
  if (role_ == VehicleRole::Sustainer &&
      (next == FlightState::Boost || next == FlightState::Recovery)) {
    sustainerIgnitionPermanentlyInhibited_ = true;
  }
  if (next == FlightState::Apogee) {
    apogeeMs_ = nowMs;
    // 1단은 COAST에서 시작한 시퀀스를 이어 간다.
    if (role_ == VehicleRole::Sustainer) {
      advanceDeployStep(DeployStep::BeforeArm, nowMs);
    }
  }
  if (next == FlightState::Deploy) {
    landingWindowStartMs_ = nowMs;
    landingMinAltitudeM_ = lastSample_.altitudeM;
    landingMaxAltitudeM_ = lastSample_.altitudeM;
  }
}

void FlightStateMachine::trackPeakAltitude(const SensorSample& sample) {
  if (sample.barometerValid) {
    maxAltitudeM_ = std::max(maxAltitudeM_, sample.altitudeM);
  }
}

void FlightStateMachine::updateLanding(StateMachineUpdate& update,
                                       const SensorSample& sample,
                                       bool timedOut) {
  const uint32_t now = sample.timestampMs;
  if (!sample.barometerValid) {
    // 기압을 잃으면 고도 변화량으로 착지를 판정할 수 없다.
    landingWindowStartMs_ = now;
    landingMinAltitudeM_ = sample.altitudeM;
    landingMaxAltitudeM_ = sample.altitudeM;
  } else {
    landingMinAltitudeM_ = std::min(landingMinAltitudeM_, sample.altitudeM);
    landingMaxAltitudeM_ = std::max(landingMaxAltitudeM_, sample.altitudeM);
    if (elapsed(now, landingWindowStartMs_, FlightConfig::kLandingWindowMs)) {
      if (landingMaxAltitudeM_ - landingMinAltitudeM_ <
          FlightConfig::kLandingRangeM) {
        transition(update, FlightState::Ground, ReasonCode::Landed, now);
        return;
      }
      landingWindowStartMs_ = now;
      landingMinAltitudeM_ = sample.altitudeM;
      landingMaxAltitudeM_ = sample.altitudeM;
    }
  }
  if (timedOut) {
    transition(update, FlightState::Ground, ReasonCode::LandingTimeout, now);
  }
}

void FlightStateMachine::commandActuator(StateMachineUpdate& update,
                                         ActuatorChannel channel, bool enabled,
                                         uint32_t nowMs) {
  if (sustainerIgnitionPermanentlyInhibited_ && channel == ActuatorChannel::Heater1 && enabled) {
    return;
  }
  update.actuatorCommandValid = true;
  update.actuator = {nowMs, channel, enabled};
}

void FlightStateMachine::advanceDeployStep(DeployStep step, uint32_t nowMs) {
  deployStep_ = step;
  deployStepMs_ = nowMs;
}

// 한 번의 step()에서 액추에이터 명령을 최대 하나만 보낸다.
void FlightStateMachine::runDeploySequence(StateMachineUpdate& update,
                                           uint32_t now,
                                           ActuatorChannel primary,
                                           uint32_t delayBeforeArmMs) {
  const uint32_t sinceStep = now - deployStepMs_;
  switch (deployStep_) {
    case DeployStep::BeforeArm:
      if (sinceStep < delayBeforeArmMs) return;
      advanceDeployStep(DeployStep::ArmSettling, now);
      heaterArmed_ = true;
      commandActuator(update, ActuatorChannel::CommonArm, true, now);
      return;

    case DeployStep::ArmSettling:
      if (sinceStep < FlightConfig::kHeaterArmSettleMs) return;
      advanceDeployStep(DeployStep::PrimaryOn, now);
      primaryDeployMs_ = now;
      commandActuator(update, primary, true, now);
      return;

    case DeployStep::PrimaryOn:
      if (sinceStep < FlightConfig::kPyroPulseMs) return;
      advanceDeployStep(DeployStep::PrimaryOff, now);
      commandActuator(update, primary, false, now);
      return;

    case DeployStep::PrimaryOff:
      // 주 채널 OFF와 공통 전원 OFF 사이의 한 번의 갱신 간격을 유지한다.
      advanceDeployStep(DeployStep::Disarm, now);
      return;

    case DeployStep::Disarm:
      heaterArmed_ = false;
      commandActuator(update, ActuatorChannel::CommonArm, false, now);
      advanceDeployStep(DeployStep::Complete, now);
      return;

    case DeployStep::Complete:
      return;
  }
}

FlightSnapshot FlightStateMachine::snapshot() const {
  FlightSnapshot result;
  result.timestampMs = lastSample_.timestampMs;
  result.role = role_;
  result.state = state_;
  result.reason = reason_;
  result.sensor = lastSample_;
  result.maxAltitudeM = maxAltitudeM_;
  result.ignitionPermanentlyInhibited = role_ == VehicleRole::Booster ||
      sustainerIgnitionPermanentlyInhibited_;
  result.separationSeen = separationSeen_;
  result.heaterArmed = heaterArmed_;
  result.fastDescent = fastDescent_;
  result.sustainerIgnitionMs = sustainerIgnitionMs_;
  if (sustainerSeparation_) result.separationDiagnostic = *sustainerSeparation_;
  return result;
}
