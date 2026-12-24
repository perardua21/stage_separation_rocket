#pragma once

#include <optional>

#include "flight_types.h"

// 1단 화약 한 발로 단 분리와 1단 낙하산을 동시에 처리하는 구성의 상태머신.
// 2단 자체 점화는 없다.
//
//   1단: Init -> Safe -> Armed -> Launch -> Coast -> Apogee -> Deploy -> Ground
//   2단: Init -> Safe -> Armed -> Ride   -> Coast -> Apogee -> Deploy -> Ground
//
// 두 단이 붙은 채 정점까지 올라가므로 정점 판정 기준 시각은 양쪽 모두 이륙
// 시각(T0)이다.
class FlightStateMachine {
 public:
  explicit FlightStateMachine(VehicleRole role);

  StateMachineUpdate step(const SensorSample& sample,
                          ControlCommand command = ControlCommand::None);
  FlightSnapshot snapshot() const;

 private:
  void stepBooster(StateMachineUpdate& update, const SensorSample& sample,
                   ControlCommand command);
  void stepSustainer(StateMachineUpdate& update, const SensorSample& sample,
                     ControlCommand command);
  static bool elapsed(uint32_t now, uint32_t start, uint32_t duration);
  static bool confirmed(bool condition, uint8_t& count, uint8_t required);
  void transition(StateMachineUpdate& update, FlightState next,
                  ReasonCode reason, uint32_t nowMs);
  void commandActuator(StateMachineUpdate& update, ActuatorChannel channel,
                       bool enabled, uint32_t nowMs);
  void trackPeakAltitude(const SensorSample& sample);
  void updateLanding(StateMachineUpdate& update, const SensorSample& sample,
                     bool timedOut);

  enum class DeployStep : uint8_t {
    BeforeArm,
    ArmSettling,
    PrimaryOn,
    BackupGap,
    BackupOn,
    BackupOff,
    Disarm,
    Complete,
  };
  void runDeploySequence(StateMachineUpdate& update, uint32_t now,
                         ActuatorChannel primary, ActuatorChannel backup,
                         uint32_t delayBeforeArmMs);
  void advanceDeployStep(DeployStep step, uint32_t nowMs);

  VehicleRole role_;
  FlightState state_ = FlightState::Init;
  ReasonCode reason_ = ReasonCode::None;
  SensorSample lastSample_{};
  uint32_t launchMs_ = 0;
  uint32_t apogeeMs_ = 0;
  uint32_t primaryDeployMs_ = 0;
  float maxAltitudeM_ = 0.0f;
  uint8_t launchCount_ = 0;
  uint8_t burnoutCount_ = 0;
  uint8_t apogeeCount_ = 0;
  std::optional<uint32_t> lastApogeeBarometerMs_;
  std::optional<uint32_t> fastDescentStartMs_;
  bool fastDescent_ = false;
  bool separationSeen_ = false;
  bool heaterArmed_ = false;

  // 사출 시퀀스 진행 단계. transition(Apogee) 에서 0 으로 초기화된다.
  DeployStep deployStep_ = DeployStep::BeforeArm;
  uint32_t deployStepMs_ = 0;

  uint32_t landingWindowStartMs_ = 0;
  float landingMinAltitudeM_ = 0.0f;
  float landingMaxAltitudeM_ = 0.0f;
};
