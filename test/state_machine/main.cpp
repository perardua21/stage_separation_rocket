#include <cassert>
#include <cstdio>
#include <vector>

#include "core/flight_state_machine.h"
#include "flight_config.h"

namespace {

struct Fired {
  uint32_t ms;
  ActuatorChannel channel;
  bool enabled;
};

// 테스트용 구동기. FSM 이 낸 명령을 순서대로 기록하고, 실제 하드웨어
// 인터락과 같은 규칙을 어기면 그 자리에서 터진다.
class Recorder {
 public:
  void apply(const ActuatorCommand& c) {
    if (c.channel == ActuatorChannel::CommonArm) {
      if (c.enabled) {
        assert(!armed_ && "ARM twice");
        armed_ = true;
      } else {
        assert(active_ == ActuatorChannel::None && "ARM off while ch active");
        armed_ = false;
      }
    } else if (c.enabled) {
      assert(armed_ && "channel fired without ARM");
      assert(active_ == ActuatorChannel::None && "two channels at once");
      active_ = c.channel;
    } else {
      active_ = ActuatorChannel::None;
    }
    log.push_back({c.timestampMs, c.channel, c.enabled});
  }

  bool armed() const { return armed_; }
  std::vector<Fired> log;

 private:
  bool armed_ = false;
  ActuatorChannel active_ = ActuatorChannel::None;
};

constexpr uint32_t kDtMs = 10;
constexpr uint32_t kBoosterApogeeEarliestMs = 3500;
constexpr uint32_t kBoosterApogeeTimeoutMs = 6200;
constexpr uint32_t kBoosterApogeeDurationMs = 2000;
constexpr uint32_t kSustainerApogeeEarliestMs = 2000;
constexpr uint32_t kSustainerApogeeTimeoutMs = 9000;
constexpr uint32_t kSustainerDeployDelayMs = 500;
constexpr uint32_t kSustainerApogeeDurationMs = 2000;

struct Rig {
  FlightStateMachine machine;
  Recorder recorder;
  SensorSample sample{};
  uint32_t nowMs = 0;
  bool imuFresh = true;
  bool barometerFresh = true;
  bool separationDiagnosticReported = false;

  explicit Rig(VehicleRole role) : machine(role) {
    sample.imuValid = true;
    sample.barometerValid = true;
    sample.accelerationG = 1.0f;
  }

  FlightState tick(ControlCommand command = ControlCommand::None) {
    nowMs += kDtMs;
    sample.timestampMs = nowMs;
    if (imuFresh) sample.imuTimestampMs = nowMs;
    if (barometerFresh && nowMs % 50 == 0) sample.barometerTimestampMs = nowMs;
    StateMachineUpdate update = machine.step(sample, command);
    separationDiagnosticReported = update.snapshot.separationDiagnosticValid;
    if (update.actuatorCommandValid) recorder.apply(update.actuator);
    return update.snapshot.state;
  }

  void run(uint32_t durationMs) {
    const uint32_t until = nowMs + durationMs;
    while (nowMs < until) tick();
  }

  FlightState state() { return machine.snapshot().state; }

  void finishBoosterApogee() {
    run(kBoosterApogeeDurationMs + kDtMs);
  }
};

void expectFired(const Recorder& r, ActuatorChannel primary) {
  // ARM on -> primary on -> primary off -> ARM off
  assert(r.log.size() == 4);
  assert(r.log[0].channel == ActuatorChannel::CommonArm && r.log[0].enabled);
  assert(r.log[1].channel == primary && r.log[1].enabled);
  assert(r.log[2].channel == primary && !r.log[2].enabled);
  assert(r.log[3].channel == ActuatorChannel::CommonArm && !r.log[3].enabled);
  assert(r.log[1].ms - r.log[0].ms == FlightConfig::kHeaterArmSettleMs);
  assert(r.log[2].ms - r.log[1].ms == FlightConfig::kPyroPulseMs);
  assert(r.log[3].ms - r.log[2].ms == 2 * kDtMs);
  assert(!r.armed());
}

// 이륙 -> 연소 종료 -> 정점까지 올려 보낸 뒤 하강시킨다.
void flyToApogee(Rig& rig) {
  // Init -> Safe -> Armed
  rig.tick();
  assert(rig.state() == FlightState::Safe);
  rig.tick(ControlCommand::Arm);
  assert(rig.state() == FlightState::Armed);

  // 이륙
  rig.sample.accelerationG = 8.0f;
  for (int i = 0; i < FlightConfig::kLaunchSamples + 1; ++i) rig.tick();
  const FlightState boosting = rig.state();
  assert(boosting == FlightState::Launch || boosting == FlightState::Ride);

  // 연소 종료
  rig.run(FlightConfig::kBurnoutEarliestMs + 50);
  rig.sample.accelerationG = 0.2f;
  for (int i = 0; i < FlightConfig::kBurnoutSamples + 1; ++i) rig.tick();
  if (boosting == FlightState::Ride) {
    assert(rig.state() == FlightState::Ride);
    rig.sample.altitudeM = 45.0f;
    rig.sample.separationDetected = true;
    rig.sample.separationTimestampMs = rig.nowMs + kDtMs;
    assert(rig.tick() == FlightState::Separated);
    rig.run(1510);
  }
  const FlightState beforeApogee = boosting == FlightState::Launch
      ? FlightState::Coast : FlightState::Recovery;
  assert(rig.state() == beforeApogee);

  // 상승. 최소 비행시간 가드를 지날 때까지 고도를 올린다.
  float altitude = rig.sample.altitudeM;
  const uint32_t earliestMs = boosting == FlightState::Launch
      ? kBoosterApogeeEarliestMs
      : kSustainerApogeeEarliestMs;
  while (rig.nowMs < earliestMs + 500) {
    altitude += 0.5f;
    rig.sample.altitudeM = altitude;
    rig.sample.verticalVelocityMps = 20.0f;
    rig.tick();
    assert(rig.state() == beforeApogee && "상승 중 조기 사출");
  }

  // 하강 시작
  rig.sample.verticalVelocityMps = -5.0f;
  for (int i = 0; i < (FlightConfig::kApogeeSamples + 1) * 5; ++i) {
    altitude -= 1.0f;
    rig.sample.altitudeM = altitude;
    rig.tick();
    if (rig.state() == FlightState::Apogee) {
      assert(i >= 20 && "reused barometer samples advanced apogee");
      break;
    }
  }
  assert(rig.state() == FlightState::Apogee);
}

void testBoosterSingleCharge() {
  Rig rig(VehicleRole::Booster);
  flyToApogee(rig);

  // 화약 시퀀스가 끝나면 Deploy 로 넘어간다.
  rig.run(kBoosterApogeeDurationMs - kDtMs);
  assert(rig.state() == FlightState::Apogee);
  assert(!rig.recorder.armed());
  rig.tick();
  assert(rig.state() == FlightState::Deploy);
  // 1단은 CH1 한 발로 분리와 낙하산을 같이 한다.
  expectFired(rig.recorder, ActuatorChannel::Heater1);

  // 착지
  rig.sample.verticalVelocityMps = 0.0f;
  rig.run(FlightConfig::kLandingWindowMs + 200);
  assert(rig.state() == FlightState::Ground);
}

void testSustainerChute() {
  Rig rig(VehicleRole::Sustainer);
  flyToApogee(rig);

  // 2단은 분리가 끝날 시간을 준 뒤 CH2 로 자기 낙하산만 쏜다.
  const uint32_t apogeeMs = rig.nowMs;
  rig.run(kSustainerApogeeDurationMs - kDtMs);
  assert(rig.state() == FlightState::Apogee);
  rig.tick();
  assert(rig.state() == FlightState::Deploy);
  expectFired(rig.recorder, ActuatorChannel::Heater2);
  // 분리가 끝날 시간을 실제로 기다렸는지 확인한다. ARM 이 정점 직후가
  // 아니라 지연 뒤에 올라가야 한다.
  assert(rig.recorder.log[0].ms - apogeeMs >=
         kSustainerDeployDelayMs);

  rig.sample.barometerValid = false;
  const uint32_t deadline = rig.recorder.log[1].ms + 140000;
  rig.run(deadline - rig.nowMs - kDtMs);
  assert(rig.state() == FlightState::Deploy);
  rig.tick();
  assert(rig.state() == FlightState::Ground);
  assert(rig.machine.snapshot().reason == ReasonCode::LandingTimeout);
}

// 기압계가 죽으면 고도 변화량이 0 으로 보인다. 그걸 "착지"로 오판해서는
// 안 된다.
void testNoFalseLandingWithoutBarometer() {
  Rig rig(VehicleRole::Booster);
  flyToApogee(rig);
  rig.finishBoosterApogee();
  assert(rig.state() == FlightState::Deploy);

  rig.sample.barometerValid = false;
  rig.run(FlightConfig::kLandingWindowMs * 3);
  assert(rig.state() == FlightState::Deploy && "기압 없이 착지 오판");

  // 주 사출 명령의 정확히 40초 뒤에만 착지 타임아웃이 발생한다.
  const uint32_t deadline = rig.recorder.log[1].ms + 40000;
  rig.run(deadline - rig.nowMs - kDtMs);
  assert(rig.state() == FlightState::Deploy);
  rig.tick();
  assert(rig.state() == FlightState::Ground);
  assert(rig.machine.snapshot().reason == ReasonCode::LandingTimeout);
}

// IMU 가 비행 중 멈춰도(imuValid=false) 기압만으로 정점을 잡고 사출한다.
void testApogeeWithDeadImuMidFlight() {
  Rig rig(VehicleRole::Booster);
  rig.tick();
  rig.tick(ControlCommand::Arm);
  rig.sample.accelerationG = 8.0f;
  for (int i = 0; i < FlightConfig::kLaunchSamples + 1; ++i) rig.tick();
  rig.run(FlightConfig::kBurnoutEarliestMs + 50);
  rig.sample.accelerationG = 0.2f;
  for (int i = 0; i < FlightConfig::kBurnoutSamples + 1; ++i) rig.tick();
  assert(rig.state() == FlightState::Coast);

  // 여기서 IMU 가 죽는다. 기압은 계속 살아 있다.
  rig.sample.imuValid = false;
  float altitude = 0.0f;
  while (rig.nowMs < kBoosterApogeeEarliestMs + 500) {
    altitude += 0.5f;
    rig.sample.altitudeM = altitude;
    rig.sample.verticalVelocityMps = 20.0f;
    rig.tick();
    assert(rig.state() == FlightState::Coast);
  }
  rig.sample.verticalVelocityMps = -5.0f;
  for (int i = 0; i < (FlightConfig::kApogeeSamples + 1) * 5; ++i) {
    altitude -= 1.0f;
    rig.sample.altitudeM = altitude;
    rig.tick();
  }
  assert(rig.state() == FlightState::Apogee);
  rig.finishBoosterApogee();
  expectFired(rig.recorder, ActuatorChannel::Heater1);
}

// 기압계가 죽어도 이륙 후 타임아웃으로 반드시 사출한다.
void testApogeeTimeoutFiresWithoutBarometer() {
  Rig rig(VehicleRole::Booster);
  rig.tick();
  rig.tick(ControlCommand::Arm);
  rig.sample.accelerationG = 8.0f;
  for (int i = 0; i < FlightConfig::kLaunchSamples; ++i) rig.tick();
  const uint32_t launchMs = rig.nowMs;
  rig.run(FlightConfig::kBurnoutEarliestMs + 50);
  rig.sample.accelerationG = 0.2f;
  for (int i = 0; i < FlightConfig::kBurnoutSamples + 1; ++i) rig.tick();
  assert(rig.state() == FlightState::Coast);

  rig.sample.barometerValid = false;
  rig.run(launchMs + kBoosterApogeeTimeoutMs - rig.nowMs - kDtMs);
  assert(rig.state() == FlightState::Coast);
  rig.tick();
  assert(rig.state() == FlightState::Apogee);
  assert(rig.machine.snapshot().reason == ReasonCode::ApogeeTimeout);
  rig.finishBoosterApogee();
  expectFired(rig.recorder, ActuatorChannel::Heater1);
}

void testSustainerRecoveryTimeout(bool hardwareSeparation) {
  Rig rig(VehicleRole::Sustainer);
  rig.tick();
  rig.tick(ControlCommand::Arm);
  rig.sample.accelerationG = 8.0f;
  for (int i = 0; i < FlightConfig::kLaunchSamples; ++i) rig.tick();
  assert(rig.state() == FlightState::Ride);
  const uint32_t launchMs = rig.nowMs;
  rig.run(FlightConfig::kBurnoutEarliestMs + 50);
  rig.sample.accelerationG = 0.2f;
  for (int i = 0; i < FlightConfig::kBurnoutSamples + 1; ++i) rig.tick();
  assert(rig.state() == FlightState::Ride);

  rig.sample.barometerValid = false;
  rig.run(500);
  assert(rig.tick(ControlCommand::BenchSeparationDetected) == FlightState::Ride);
  assert(rig.machine.snapshot().separationSeen);
  assert(!rig.separationDiagnosticReported);
  if (hardwareSeparation) {
    rig.sample.separationDetected = true;
    rig.sample.separationTimestampMs = rig.nowMs + kDtMs;
    assert(rig.tick() == FlightState::Separated);
    assert(rig.separationDiagnosticReported);
    assert(!rig.machine.snapshot().separationDiagnostic.altitudeValid);
  }
  rig.run(launchMs + kSustainerApogeeTimeoutMs - rig.nowMs - kDtMs);
  assert(rig.state() == (hardwareSeparation ? FlightState::Recovery : FlightState::Ride));
  assert(rig.recorder.log.empty());

  rig.tick();
  assert(rig.state() == FlightState::Apogee);
  assert(rig.machine.snapshot().reason == ReasonCode::ApogeeTimeout);
}

void testSustainerSeparationTransition() {
  struct Case {
    uint32_t sinceSeparationMs;
    float tiltDeg;
    float velocityMps;
    float altitudeM;
    FlightState expected;
    ReasonCode reason;
    bool barometerValid = true;
  };
  const Case cases[] = {
      {490, 19.0f, 31.0f, 45.0f, FlightState::Separated, ReasonCode::SeparationDetected},
      {500, 19.0f, 31.0f, 45.0f, FlightState::Igniting, ReasonCode::None},
      {1500, 19.0f, 31.0f, 45.0f, FlightState::Igniting, ReasonCode::None},
      {10, 20.0f, 31.0f, 45.0f, FlightState::Recovery, ReasonCode::Tilt},
      {1490, 19.0f, 30.0f, 45.0f, FlightState::Separated, ReasonCode::SeparationDetected},
      {1500, 19.0f, 30.0f, 45.0f, FlightState::Recovery, ReasonCode::LowVelocity},
      {1500, 19.0f, 31.0f, 44.0f, FlightState::Recovery, ReasonCode::LowAltitude},
      {1500, 19.0f, 31.0f, 45.0f, FlightState::Recovery, ReasonCode::BarometerInvalid, false},
      {1500, kTiltUnavailableDeg, 31.0f, 45.0f, FlightState::Recovery, ReasonCode::ImuInvalid},
      {1510, 19.0f, 31.0f, 45.0f, FlightState::Recovery, ReasonCode::SeparationWindowExpired},
  };

  for (const Case& test : cases) {
    Rig rig(VehicleRole::Sustainer);
    rig.tick();
    rig.tick(ControlCommand::Arm);
    rig.sample.accelerationG = 8.0f;
    rig.run(FlightConfig::kLaunchSamples * kDtMs);
    assert(rig.state() == FlightState::Ride);
    rig.sample.altitudeM = test.altitudeM;
    rig.sample.barometerValid = test.barometerValid;
    rig.run(500);

    rig.sample.separationDetected = true;
    rig.sample.separationTimestampMs = rig.nowMs + kDtMs;
    rig.sample.tiltDeg = 19.0f;
    assert(rig.tick() == FlightState::Separated);
    const uint32_t beforeTestMs = test.sinceSeparationMs - kDtMs;
    rig.run(beforeTestMs > 1490 ? 1490 : beforeTestMs);
    assert(rig.state() == FlightState::Separated);

    // Model a missed deadline sample in the 1510 ms case.
    rig.nowMs = rig.sample.separationTimestampMs + beforeTestMs;
    rig.sample.tiltDeg = test.tiltDeg;
    rig.sample.integratedVelocityMps = test.velocityMps;
    assert(rig.tick() == test.expected);
    assert(rig.machine.snapshot().reason == test.reason);
    if (test.expected == FlightState::Recovery) {
      rig.sample.tiltDeg = 19.0f;
      rig.sample.integratedVelocityMps = 31.0f;
      assert(rig.tick() == FlightState::Recovery);
      assert(rig.machine.snapshot().reason == test.reason);
    }
    assert(rig.recorder.log.empty());
  }
}

void testSustainerBarometerLockout() {
  struct Case {
    bool preSeparationAltitudeValid;
    float preSeparationAltitudeM;
    uint32_t decisionMs;
    FlightState expected;
    ReasonCode reason;
  };
  const Case cases[] = {
      {true, 45.0f, 500, FlightState::Igniting, ReasonCode::None},
      {true, 44.0f, 1500, FlightState::Recovery, ReasonCode::LowAltitude},
      {false, 45.0f, 1500, FlightState::Recovery, ReasonCode::BarometerInvalid},
  };

  for (const Case& test : cases) {
    Rig rig(VehicleRole::Sustainer);
    rig.tick();
    rig.tick(ControlCommand::Arm);
    rig.sample.accelerationG = 8.0f;
    rig.run(FlightConfig::kLaunchSamples * kDtMs);
    assert(rig.state() == FlightState::Ride);
    rig.sample.barometerValid = test.preSeparationAltitudeValid;
    rig.sample.altitudeM = test.preSeparationAltitudeM;
    rig.sample.accelerationG = 0.2f;
    rig.run(500);

    rig.sample.separationDetected = true;
    rig.sample.separationTimestampMs = rig.nowMs + kDtMs;
    rig.sample.tiltDeg = 19.0f;
    rig.sample.integratedVelocityMps = 31.0f;
    assert(rig.tick() == FlightState::Separated);
    assert(rig.machine.snapshot().separationDiagnostic.altitudeValid ==
           test.preSeparationAltitudeValid);

    const float peakBeforeLockout = rig.machine.snapshot().maxAltitudeM;
    const float frozenAltitude = test.preSeparationAltitudeValid ? test.preSeparationAltitudeM : 0.0f;
    rig.sample.barometerValid = true;
    rig.sample.altitudeM = 65.0f;
    rig.run(test.decisionMs - kDtMs);
    assert(rig.state() == FlightState::Separated);
    const auto locked = rig.machine.snapshot();
    assert(!locked.sensor.barometerValid);
    assert(locked.sensor.altitudeM == frozenAltitude);
    assert(locked.maxAltitudeM == peakBeforeLockout);

    assert(rig.tick() == test.expected);
    const auto exit = rig.machine.snapshot();
    assert(exit.reason == test.reason);
    assert(!exit.sensor.barometerValid);

    rig.barometerFresh = false;
    assert(rig.tick() == test.expected);
    assert(!rig.machine.snapshot().sensor.barometerValid);
    assert(rig.machine.snapshot().maxAltitudeM == peakBeforeLockout);

    rig.barometerFresh = true;
    rig.sample.altitudeM = 50.0f;
    rig.run(50);
    const auto resumed = rig.machine.snapshot();
    assert(resumed.state == test.expected);
    assert(resumed.sensor.barometerValid && resumed.sensor.altitudeM == 50.0f);
    assert(resumed.maxAltitudeM == 50.0f);
    assert(rig.recorder.log.empty());
  }
}

void testSustainerSeparationDiagnostics(bool confirmAtDeadline) {
  Rig rig(VehicleRole::Sustainer);
  rig.tick();
  rig.tick(ControlCommand::Arm);
  rig.sample.accelerationG = 8.0f;
  rig.run(FlightConfig::kLaunchSamples * kDtMs);
  const uint32_t launchMs = rig.nowMs;
  rig.sample.altitudeM = 45.0f;
  rig.run(500);

  const uint32_t separationMs = rig.nowMs + kDtMs;
  rig.sample.separationDetected = true;
  rig.sample.separationTimestampMs = separationMs;
  rig.sample.tiltDeg = 20.0f;
  rig.sample.integratedVelocityMps = 30.0f;
  assert(rig.tick() == FlightState::Separated);
  assert(rig.separationDiagnosticReported);
  auto diagnostic = rig.machine.snapshot().separationDiagnostic;
  assert(diagnostic.separationMs == separationMs);
  assert(diagnostic.altitudeValid && diagnostic.altitudeOk);
  assert(diagnostic.preSeparationAltitudeM == 45.0f);
  assert(!diagnostic.afterMinDelay && diagnostic.withinWindow);
  assert(!diagnostic.tiltOk && !diagnostic.velocityOk);

  rig.sample.barometerValid = false;
  rig.sample.altitudeM = 65.0f;
  rig.sample.tiltDeg = 19.0f;
  rig.sample.integratedVelocityMps = 31.0f;
  rig.sample.accelerationG = 2.99f;
  rig.run(490);
  assert(!rig.machine.snapshot().separationDiagnostic.afterMinDelay);
  assert(rig.tick() == FlightState::Igniting);
  assert(rig.separationDiagnosticReported);
  diagnostic = rig.machine.snapshot().separationDiagnostic;
  assert(diagnostic.afterMinDelay && diagnostic.withinWindow);
  assert(diagnostic.tiltOk && diagnostic.velocityOk && diagnostic.altitudeOk);
  assert(diagnostic.preSeparationAltitudeM == 45.0f);
  const uint32_t observeStartMs = rig.nowMs;

  rig.sample.accelerationG = 3.0f;
  rig.run(40);
  rig.imuFresh = false;
  rig.run(50);
  assert(rig.state() == FlightState::Igniting);  // 중복 샘플 및 공백은 연속 시간에 포함하지 않는다.
  rig.imuFresh = true;
  rig.run(40);
  assert(rig.state() == FlightState::Igniting);
  rig.sample.accelerationG = 2.99f;
  rig.run(observeStartMs + 940 - rig.nowMs);
  if (confirmAtDeadline) rig.sample.accelerationG = 3.0f;
  rig.run(50);
  assert(rig.state() == FlightState::Igniting);
  assert(rig.machine.snapshot().sustainerIgnitionMs == 0);
  rig.tick();
  const auto snapshot = rig.machine.snapshot();
  if (confirmAtDeadline) {
    assert(snapshot.state == FlightState::Boost);
    assert(snapshot.reason == ReasonCode::IgnitionDetected);
    assert(snapshot.sustainerIgnitionMs == observeStartMs + 1000);
  } else {
    assert(snapshot.state == FlightState::Recovery);
    assert(snapshot.reason == ReasonCode::NoIgnition);
    rig.sample.accelerationG = 3.0f;
    rig.run(100);
    assert(rig.state() == FlightState::Recovery);
    assert(rig.machine.snapshot().reason == ReasonCode::NoIgnition);
    assert(rig.machine.snapshot().sustainerIgnitionMs == 0);
  }
  assert(rig.recorder.log.empty());
  if (confirmAtDeadline) {
    rig.run(launchMs + kSustainerApogeeTimeoutMs - rig.nowMs - kDtMs);
    assert(rig.state() == FlightState::Boost);
    assert(rig.recorder.log.empty());
    rig.tick();
    assert(rig.state() == FlightState::Apogee);
    assert(rig.machine.snapshot().reason == ReasonCode::ApogeeTimeout);
    rig.run(kSustainerApogeeDurationMs);
    expectFired(rig.recorder, ActuatorChannel::Heater2);
  }
}

// 낮은 고도에서 하강해도 기압 기반 정점 상태로 조기 전이하지 않는다.
void testApogeeAltitudeGate() {
  Rig rig(VehicleRole::Booster);
  rig.tick();
  rig.tick(ControlCommand::Arm);
  rig.sample.accelerationG = 8.0f;
  for (int i = 0; i < FlightConfig::kLaunchSamples + 1; ++i) rig.tick();
  rig.run(FlightConfig::kBurnoutEarliestMs + 50);
  rig.sample.accelerationG = 0.2f;
  for (int i = 0; i < FlightConfig::kBurnoutSamples + 1; ++i) rig.tick();
  assert(rig.state() == FlightState::Coast);

  // 5 m 까지만 올라갔다가 주저앉는다.
  float altitude = 0.0f;
  for (int i = 0; i < 100; ++i) {
    altitude += 0.05f;
    rig.sample.altitudeM = altitude;
    rig.sample.verticalVelocityMps = 5.0f;
    rig.tick();
  }
  rig.sample.verticalVelocityMps = -3.0f;
  for (int i = 0; i < 200; ++i) {
    altitude -= 0.1f;
    rig.sample.altitudeM = altitude;
    rig.tick();
  }
  assert(rig.state() == FlightState::Coast);
  expectFired(rig.recorder, ActuatorChannel::Heater1);

  // 정점 타임아웃은 이미 완료된 출력을 반복하지 않는다.
  rig.run(kBoosterApogeeTimeoutMs);
  rig.finishBoosterApogee();
  expectFired(rig.recorder, ActuatorChannel::Heater1);
}

// ARM 하지 않으면 어떤 가속도에도 이륙으로 넘어가지 않는다.
void testNoLaunchWhileSafe() {
  Rig rig(VehicleRole::Booster);
  rig.tick();
  assert(rig.state() == FlightState::Safe);
  rig.sample.accelerationG = 12.0f;
  rig.run(2000);
  assert(rig.state() == FlightState::Safe);
  assert(rig.recorder.log.empty());
}

// Disarm 으로 Safe 로 되돌아간다.
void testDisarm() {
  Rig rig(VehicleRole::Booster);
  rig.tick();
  rig.tick(ControlCommand::Arm);
  assert(rig.state() == FlightState::Armed);
  rig.tick(ControlCommand::Disarm);
  assert(rig.state() == FlightState::Safe);
}

void testBoosterDisarmsOnSensorFailure(bool imuFails) {
  Rig rig(VehicleRole::Booster);
  assert(rig.tick() == FlightState::Safe);
  assert(rig.tick(ControlCommand::Arm) == FlightState::Armed);
  rig.sample.accelerationG = 8.0f;
  for (int i = 0; i < FlightConfig::kLaunchSamples - 1; ++i) rig.tick();

  rig.sample.imuValid = !imuFails;
  rig.sample.barometerValid = imuFails;
  assert(rig.tick() == FlightState::Safe);
  assert(rig.machine.snapshot().reason ==
         (imuFails ? ReasonCode::ImuInvalid : ReasonCode::BarometerInvalid));
  assert(rig.recorder.log.empty());
  assert(rig.tick(ControlCommand::Arm) == FlightState::Safe);

  rig.sample.imuValid = true;
  rig.sample.barometerValid = true;
  assert(rig.tick() == FlightState::Safe);
  assert(rig.tick(ControlCommand::Arm) == FlightState::Armed);
}

void testBoosterRecoveryTimeoutsWithoutSensors() {
  Rig rig(VehicleRole::Booster);
  rig.tick();
  rig.tick(ControlCommand::Arm);
  rig.sample.accelerationG = 8.0f;
  rig.run(FlightConfig::kLaunchSamples * kDtMs);
  assert(rig.state() == FlightState::Launch);
  const uint32_t launchMs = rig.nowMs;

  rig.sample.imuValid = false;
  rig.sample.barometerValid = false;
  rig.run(FlightConfig::kBurnoutTimeoutMs);
  assert(rig.state() == FlightState::Coast);
  assert(rig.machine.snapshot().reason == ReasonCode::BurnoutTimeout);
  rig.run(3500);
  assert(rig.recorder.log.size() == 2);
  assert(rig.recorder.log[1].channel == ActuatorChannel::Heater1);

  rig.run(launchMs + kBoosterApogeeTimeoutMs - rig.nowMs);
  assert(rig.state() == FlightState::Apogee);
  assert(rig.machine.snapshot().reason == ReasonCode::ApogeeTimeout);
  rig.finishBoosterApogee();
  assert(rig.state() == FlightState::Deploy);
  expectFired(rig.recorder, ActuatorChannel::Heater1);
  rig.run(rig.recorder.log[1].ms + 40000 - rig.nowMs);
  assert(rig.state() == FlightState::Ground);
  assert(rig.machine.snapshot().reason == ReasonCode::LandingTimeout);
}

void testInitWaitsForPeripheralsAndReportsFailure(VehicleRole role) {
  Rig rig(role);
  rig.sample.peripheralsReady = false;
  assert(rig.tick() == FlightState::Init);
  rig.sample.initializationFailed = true;
  assert(rig.tick() == FlightState::Fault);
  assert(rig.machine.snapshot().reason == ReasonCode::InitFailed);
  assert(rig.tick(ControlCommand::Arm) == FlightState::Fault);

  Rig ready(role);
  ready.sample.peripheralsReady = false;
  assert(ready.tick() == FlightState::Init);
  ready.sample.peripheralsReady = true;
  assert(ready.tick() == FlightState::Safe);
}

void testFastDescentWarning(VehicleRole role) {
  Rig rig(role);
  flyToApogee(rig);
  rig.run(role == VehicleRole::Booster ? kBoosterApogeeDurationMs
                                       : kSustainerApogeeDurationMs);
  assert(rig.state() == FlightState::Deploy);
  rig.sample.verticalVelocityMps = -16.0f;
  rig.run(900);
  assert(!rig.machine.snapshot().fastDescent);
  rig.run(200);
  assert(rig.machine.snapshot().fastDescent);
  rig.sample.barometerValid = false;
  rig.tick();
  assert(!rig.machine.snapshot().fastDescent);
}

void testBoosterCoastDeploymentTiming(bool detectBurnout) {
  Rig rig(VehicleRole::Booster);
  rig.tick();
  rig.tick(ControlCommand::Arm);
  rig.sample.accelerationG = 8.0f;
  rig.run(50);
  if (detectBurnout) rig.sample.accelerationG = 1.0f;
  while (rig.state() != FlightState::Coast && rig.nowMs < 1500) rig.tick();
  assert(rig.state() == FlightState::Coast);
  assert(rig.machine.snapshot().reason == (detectBurnout
      ? ReasonCode::BurnoutDetected : ReasonCode::BurnoutTimeout));
  const uint32_t coastMs = rig.nowMs;
  const uint32_t requestMs = coastMs + (detectBurnout ? 1000 : 3500);
  rig.run(requestMs - coastMs - FlightConfig::kHeaterArmSettleMs - kDtMs);
  assert(rig.recorder.log.empty());
  rig.run(FlightConfig::kHeaterArmSettleMs);
  assert(rig.recorder.log.size() == 1);  // COMMON_ARM만 허용
  rig.tick();
  rig.run(100);
  assert(rig.state() == FlightState::Coast);
  assert(rig.recorder.log.size() == 2);
  const Fired& primaryOn = rig.recorder.log[1];
  assert(primaryOn.channel == ActuatorChannel::Heater1 && primaryOn.enabled);
  assert(primaryOn.ms == requestMs);
  assert(primaryOn.ms - coastMs <= 4000);

  rig.sample.altitudeM = 100.0f;
  rig.tick();
  rig.sample.altitudeM = 90.0f;
  rig.sample.verticalVelocityMps = -5.0f;
  while (rig.state() == FlightState::Coast && rig.nowMs < requestMs + 3000) rig.tick();
  assert(rig.state() == FlightState::Apogee);
  if (!detectBurnout) assert(rig.recorder.armed());  // 정점까지 시퀀스가 이어진다.
  rig.finishBoosterApogee();
  assert(rig.state() == FlightState::Deploy);
  expectFired(rig.recorder, ActuatorChannel::Heater1);
}

}  // namespace

int main() {
  testNoLaunchWhileSafe();
  for (auto role : {VehicleRole::Booster, VehicleRole::Sustainer}) {
    testInitWaitsForPeripheralsAndReportsFailure(role);
    testFastDescentWarning(role);
  }
  testBoosterCoastDeploymentTiming(true);
  testBoosterCoastDeploymentTiming(false);
  testDisarm();
  testBoosterDisarmsOnSensorFailure(true);
  testBoosterDisarmsOnSensorFailure(false);
  testBoosterRecoveryTimeoutsWithoutSensors();
  testBoosterSingleCharge();
  testSustainerChute();
  testApogeeTimeoutFiresWithoutBarometer();
  testSustainerRecoveryTimeout(false);
  testSustainerRecoveryTimeout(true);
  testSustainerSeparationTransition();
  testSustainerBarometerLockout();
  testSustainerSeparationDiagnostics(false);
  testSustainerSeparationDiagnostics(true);
  testNoFalseLandingWithoutBarometer();
  testApogeeWithDeadImuMidFlight();
  testApogeeAltitudeGate();
  std::printf("state-machine tests passed\n");
  return 0;
}
