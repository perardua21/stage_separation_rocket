#pragma once

#include <stdint.h>

// 1단 화약 한 발이 단 분리와 1단 낙하산 사출을 동시에 수행하는 구성.
// 2단 모터는 없으며, 2단은 분리 후 관성 비행하다 자기 기압계로 정점을 잡아
// 낙하산만 사출한다.
namespace FlightConfig {

// ── 공통 판정 ────────────────────────────────────────────────
// 샘플 수는 IMU 100 Hz 기준이다. 5 샘플 = 50 ms.
constexpr float kLaunchThresholdG = 2.0f;
constexpr uint8_t kLaunchSamples = 5;
constexpr float kBurnoutThresholdG = 2.0f;
constexpr uint8_t kBurnoutSamples = 5;
constexpr float kApogeeDropM = 3.0f;
constexpr uint8_t kApogeeSamples = 5;
constexpr float kLandingRangeM = 2.0f;
constexpr uint32_t kLandingWindowMs = 5000;

// ── 연소 구간 ────────────────────────────────────────────────
// TODO: 1단 모터 데이터시트로 확정. 연소시간 + 0.3 s.
// 너무 짧게 잡혀 Coast로 일찍 들어가도 정점 판정에 별도 최소 시간
// 가드가 있어 조기 사출로는 이어지지 않는다.
constexpr uint32_t kBurnoutEarliestMs = 500;
constexpr uint32_t kBurnoutTimeoutMs = 1300;

// 정점 타임아웃과 판정 허용 시각은 각 단의 상태머신 파일에서 지정한다.
// 최소 최고고도는 기압 기반 정점 판정에만 적용된다.
constexpr float kMinApogeeAltitudeM = 30.0f;

// ── 사출 시퀀스 ──────────────────────────────────────────────
// HEAT_ARM(공통 전원)을 올리고 안정될 때까지 기다린 뒤 채널을 켠다.
// 두 채널은 절대 동시에 켜지 않는다(15 A 퓨즈).
//
// 전자팀 G 항목: 설계 한도는 채널당 12 A, 2 초 ON / 3 초 OFF.
// 따라서 펄스는 2000 ms 를 넘기지 않고, 채널 간 간격은 3000 ms 이상.
constexpr uint32_t kHeaterArmSettleMs = 100;
constexpr uint32_t kPyroPulseMs = 1000;
constexpr uint32_t kHeaterGapMs = 3000;
static_assert(kPyroPulseMs <= 2000, "G: channel ON limit is 2 s");
static_assert(kHeaterGapMs >= 3000, "G: channel OFF limit is 3 s");

// ── 착지·하강 로그 ──────────────────────────────────────────
constexpr uint32_t kGroundLogMs = 10000;
constexpr uint32_t kDescentLogPeriodMs = 50;

// ── 단 분리 감지 (J7, GPIO2) ─────────────────────────────────
// 두 보드의 J7 을 엇갈려 연결한다(1단 1번 ↔ 2단 2번, 1단 2번 ↔ 2단 1번).
// 붙어 있는 동안 두 보드 모두 LOW, 끊기면 두 보드 모두 HIGH.
// 두 보드가 같은 코드로 분리를 감지한다. 단 구분에는 쓸 수 없다
// (vehicle_role_config.h 참조).
//
// 부팅 때 이 시간 동안 LOW 를 확인해야 감지기가 활성화된다. 점퍼를 꽂지
// 않은 벤치 보드는 처음부터 HIGH 라서, 확인 없이 돌리면 부팅 직후
// "분리됨"으로 래치된다.
constexpr uint32_t kStageLinkBootCheckMs = 300;

// 분리는 영구적인 단선이므로 디바운스를 길게 잡아도 잃는 것이 없다. 짧게
// 잡으면 비행 중 진동으로 커넥터가 순간 떨어질 때 가짜 분리로 래치된다.
constexpr uint32_t kSeparationDebounceMs = 100;

// ── 무선 ─────────────────────────────────────────────────────
// E22 투명 전송 모드. 세 노드가 같은 주파수를 공유하므로 1단과 2단이
// 송신 시각을 엇갈리게 쓴다.
//
// 공중 전송률 확인 필요. E22 기본값 2.4 kbps 라면 32 바이트 프레임 하나가
// 약 107 ms 를 쓴다. 두 노드가 각 2 Hz 면 초당 428 ms 를 쓰는 셈이라
// 여유가 거의 없다. 2.4 kbps 를 그대로 쓸 경우 kTelemetryPeriodMs 를
// 1000 으로 올리거나, 모듈을 9.6 kbps 이상으로 설정할 것.
constexpr uint32_t kTelemetryPeriodMs = 500;
constexpr uint32_t kStage1SlotOffsetMs = 0;
constexpr uint32_t kStage2SlotOffsetMs = 250;

// 무선 ARM/DISARM 은 지상 상태에서만 받는다. 비행 중에는 무시한다.
// 무선으로 화약을 터뜨리는 명령은 프로토콜에 존재하지 않는다.
constexpr bool kAcceptRemoteArm = true;

}  // namespace FlightConfig
