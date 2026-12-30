#pragma once

#include <optional>

#include "flight_types.h"

// 1단 화약 한 발로 단 분리와 1단 낙하산을 동시에 처리하는 구성의 상태머신.
//
//
//   1단: Init -> Safe -> Armed -> Launch -> Coast -> Apogee -> Deploy -> Ground
//   2단: Init -> Safe -> Armed -> Ride -> Separated -> Igniting -> Boost -> Apogee -> Deploy -> Ground
//
// 1단은 연소 종료 후 분리·사출을 진행하며 이후 정점을 별도로 판정한다.
// 2단은 가속도를 관측하며 기존 정점 판정과 회수 경로를 사용한다.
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
  void runBoosterDeploySequence(StateMachineUpdate& update, uint32_t now);
  void recordSustainerSeparation(StateMachineUpdate& update, const SensorSample& sample);
  bool sustainerIgnitionBarometerLocked(uint32_t barometerMs) const;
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
    PrimaryOff,
    Disarm,
    Complete,
  };
  void runDeploySequence(StateMachineUpdate& update, uint32_t now,
                         ActuatorChannel primary, uint32_t delayBeforeArmMs);
  void advanceDeployStep(DeployStep step, uint32_t nowMs);

  VehicleRole role_;
  FlightState state_ = FlightState::Init;
  ReasonCode reason_ = ReasonCode::None;
  SensorSample lastSample_{};
  uint32_t launchMs_ = 0;
  uint32_t coastMs_ = 0;
  ReasonCode coastReason_ = ReasonCode::None;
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
  struct BarometerAltitude {
    uint32_t timestampMs;
    float altitudeM;
  };
  std::optional<BarometerAltitude> sustainerRideAltitude_;
  std::optional<BarometerAltitude> sustainerPreIgnitionAltitude_;
  std::optional<SustainerSeparationDiagnostic> sustainerSeparation_;
  std::optional<uint32_t> sustainerBarometerResumeMs_;
  uint32_t sustainerIgnitingStartMs_ = 0;
  uint32_t sustainerIgnitionMs_ = 0;
  std::optional<uint32_t> sustainerAccelStartMs_;
  std::optional<uint32_t> sustainerLastAccelMs_;

  // 사출 시퀀스 진행 단계와 마지막 단계 전이 시각.
  DeployStep deployStep_ = DeployStep::BeforeArm;
  uint32_t deployStepMs_ = 0;

  uint32_t landingWindowStartMs_ = 0;
  float landingMinAltitudeM_ = 0.0f;
  float landingMaxAltitudeM_ = 0.0f;


  bool sustainerIgnitionDetected_ = false;
  bool sustainerIgnitionPermanentlyInhibited_ = false;


  std::optional<uint32_t> sustainerBurnoutStartMs_;
  std::optional<uint32_t> sustainerLastBurnoutImuMs_;
  std::optional<uint32_t> sustainerLastDescentBarometerMs_;
};
