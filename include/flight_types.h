#pragma once

#include <stdint.h>

#include <optional>

enum class VehicleRole : uint8_t { Booster = 0, Sustainer = 1 };

// 현재 구성에서 실제로 사용하는 흐름
//   1단: Init -> Safe -> Armed -> Launch -> Separating -> Coast -> Apogee -> Deploy -> Ground
//   2단: Init -> Safe -> Armed -> Ride -> Separated -> Igniting -> Boost -> Apogee -> Deploy -> Ground
//        가속도가 확인되지 않으면 Coast를 거쳐 회수한다.
//        분리 미감지 시 Ride에서 Apogee 타임아웃으로 회수한다.
//
// Apogee 는 "정점 판정 + 화약 발사 시퀀스 실행" 구간이고, Deploy 는 "사출
// 이후 하강 감시" 구간이다. 이름이 직관과 어긋나지만 지상 로그 파서와
// 기존 문서가 이미 이 이름을 쓰고 있어 유지한다.
//
enum class FlightState : uint8_t {
  Init,
  Safe,
  Armed,
  Launch,      // 1단: 추진 구간 (스택 전체가 올라감)
  Separating,  // 1단: 단 분리 출력 및 확인
  Ride,        // 2단: 1단에 실려 올라가는 구간
  Separated,   // 2단: J7 분리 확인 후 센서 조건 기록
  Igniting,    // 2단: 가속도 확인 대기
  Boost,       // 2단: 가속도 확인 완료
  Coast,       // 추진 종료 후 정점까지
  Recovery,    // 1단: 분리 미확인 / 2단: 점화 조건 미충족으로 회수
  Apogee,      // 정점 판정 + 화약 발사 시퀀스
  Deploy,      // 사출 후 하강 감시
  Ground,
  Fault,
};

enum class ReasonCode : uint8_t {
  None,
  InitFailed,
  LaunchDetected,
  BurnoutDetected,
  BurnoutTimeout,
  SeparationDetected,
  NoSeparation,
  Tilt,
  LowVelocity,
  LowAltitude,
  IgnitionCommanded,
  IgnitionDetected,
  NoIgnition,
  BoostBurnout,
  BoostTimeout,
  ApogeeDetected,
  ApogeeTimeout,
  Landed,
  LandingTimeout,
  ImuInvalid,
  BarometerInvalid,
  SeparationWindowExpired,
  RebootRecovery,
};

enum class ControlCommand : uint8_t {
  None,
  Arm,
  Disarm,
  BenchSeparationDetected,
};

enum class ActuatorChannel : uint8_t {
  None,
  Heater1,   // 1단: 단 분리 / 2단: 점화
  Heater2,   // 각 단 낙하산 사출
  CommonArm, // HEAT_ARM. 두 채널 공통 전원 스위치
};

enum class PyroPermission : uint8_t { Locked, Flight, RecoveryOnly };

constexpr bool canEnablePyro(PyroPermission permission, ActuatorChannel channel) {
  return channel != ActuatorChannel::None &&
      (permission == PyroPermission::Flight ||
       (permission == PyroPermission::RecoveryOnly &&
        (channel == ActuatorChannel::CommonArm || channel == ActuatorChannel::Heater2)));
}

enum class BoosterBootCheck : uint8_t { Pending, Normal, Recovery, RecoveryChuteRequested };

// Valid tilt is the angle in degrees between BNO085 -Y and upward vertical.
inline constexpr float kTiltUnavailableDeg = -1.0f;

struct SensorSample {
  uint32_t timestampMs = 0;
  uint32_t imuTimestampMs = 0;
  uint32_t barometerTimestampMs = 0;
  uint32_t separationTimestampMs = 0;
  float accelerationG = 1.0f;
  float altitudeM = 0.0f;
  float verticalVelocityMps = 0.0f;
  float tiltDeg = kTiltUnavailableDeg;
  float integratedVelocityMps = 0.0f;
  float batteryV = 0.0f;
  bool imuValid = false;
  bool barometerValid = false;
  bool separationDetected = false;
  bool peripheralsReady = true;
  bool initializationFailed = false;
  BoosterBootCheck boosterBootCheck = BoosterBootCheck::Pending;
};

enum class SensorSource : uint8_t { Imu, Barometer, Power, StageLink };

// Queue message produced by one sensor task. The FSM task merges messages into
// its private SensorSample; producers never share mutable sensor state.
struct SensorMessage {
  SensorSource source = SensorSource::Imu;
  uint32_t timestampMs = 0;
  float accelerationG = 1.0f;
  float tiltDeg = kTiltUnavailableDeg;
  float integratedVelocityMps = 0.0f;
  float altitudeM = 0.0f;
  float verticalVelocityMps = 0.0f;
  float batteryV = 0.0f;
  bool valid = false;
  bool separationDetected = false;
  BoosterBootCheck boosterBootCheck = BoosterBootCheck::Pending;
  float groundReferenceAltitudeM = 0.0f;
};

struct ActuatorCommand {
  uint32_t timestampMs = 0;
  ActuatorChannel channel = ActuatorChannel::None;
  bool enabled = false;
};

struct SustainerSeparationDiagnostic {
  uint32_t separationMs = 0;
  float preSeparationAltitudeM = 0.0f;
  bool altitudeValid = false;
  bool afterMinDelay = false;
  bool withinWindow = false;
  bool tiltOk = false;
  bool velocityOk = false;
  bool altitudeOk = false;
};

struct FlightSnapshot {
  uint32_t timestampMs = 0;
  VehicleRole role = VehicleRole::Booster;
  FlightState state = FlightState::Init;
  ReasonCode reason = ReasonCode::None;
  SensorSample sensor{};
  float maxAltitudeM = 0.0f;
  PyroPermission pyroPermission = PyroPermission::Locked;
  bool ignitionPermanentlyInhibited = true;
  bool separationSeen = false;
  bool heaterArmed = false;
  bool fastDescent = false;
  uint32_t droppedLogFrames = 0;
  uint32_t droppedTelemetryFrames = 0;
  uint32_t sustainerIgnitionMs = 0;
  bool separationDiagnosticValid = false;
  SustainerSeparationDiagnostic separationDiagnostic{};
  bool apogeePredictionValid = false;
  float predictedApogeeM = 0.0f;
};

struct StateMachineUpdate {
  FlightSnapshot snapshot{};
  bool stateChanged = false;
  bool reportSeparationDiagnostic = false;
  bool actuatorCommandValid = false;
  ActuatorCommand actuator{};
  std::optional<float> predictedApogeeM;
};

const char* flightStateName(FlightState state);
const char* reasonCodeName(ReasonCode reason);
