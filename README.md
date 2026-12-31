# 2단 로켓 에비오닉스 FreeRTOS 펌웨어

ESP32-S3 PCB용 펌웨어로, 센서 수집, 1단 및 2단 상태머신, microSD 로그,
E22 텔레메트리와 액추에이터 출력을 처리한다. 현재 `flight_s1`과
`flight_s2`는 실내 기능 시험용으로 히터 출력 핀을 OFF로 유지하고 요청을
`[PYRO BLOCKED]`로 출력한다. 주변장치만 점검할 때는 `pcb_bringup`을 사용한다.
부팅 배너에 `OUTPUTS : BLOCKED (INDOOR TEST)`가 표시된다. 이 설정에서
로그의 `heat_arm`은 상태머신의 출력 요청을 나타낸다.
실내와 비행에서 같은 상태머신을 사용한다. 현재 기본 빌드는 히터 출력을
차단하며, SD 초기화와 부저는 일반 설정으로 동작한다.

## 현재 구현 범위

- ESP32-S3의 FreeRTOS 태스크와 큐를 직접 사용한다.
- BNO085를 100 Hz로, BMP388을 20 Hz로 읽는다.
- 1단 부스터와 2단 서스테이너 역할은 빌드 환경으로 선택한다.
- 상태머신이 만든 동일한 스냅샷을 별도 로그 큐와 텔레메트리 큐에 복사한다.
- microSD에 `flight.csv`를 기록하고 E22 UART와 USB 시리얼로 5 Hz 전송한다.
- `COAST`의 정점 예측은 새 유효 기압 샘플마다 microSD의 `s1_coast_apogee.csv` 또는
  `s2_coast_apogee.csv`에 기록한다. 예측값은 필터 고도에 `max(수직속도, 0)² / (2g)`를 더한
  값이며 공기저항을 제외한다.
- 두 비행 보드는 LoRa와 USB 시리얼에서 아밍 명령을 받는다.
- 상태머신 코어는 Arduino와 독립적으로 호스트에서 테스트할 수 있다.

## 큐 구조

```text
IMU / barometer / power tasks
        |
        v
   sensor-message queue --> state-machine task --> actuator-command queue --> safe actuator task
                            |
                            +--> log queue ----------> microSD logger task
                            |
                            +--> latest-frame queue -> E22/USB telemetry task

USB console task --> command queue --> state-machine task
```

상태머신의 현재 상태는 상태머신 태스크 하나만 쓴다. 큐는 태스크 사이의
메시지를 운반한다. 로그와 텔레메트리가 `state` 구조체를 차례로 읽는 기존
방식과 달리, 각 소비자는 생성 시점이 고정된 스냅샷을 자기 큐에서 받는다.
텔레메트리는 길이 1 큐를 사용해 항상 최신 프레임만 유지하고, 로그는 길이
64 큐로 짧은 SD 지연을 흡수한다.

## 코드 구조

다시 제공된 기존 NURA 코드와 같은 조립 방식을 유지한다. `src/main.cpp`는
`FlightControllerApp`의 `setup()`과 `loop()`만 호출한다. 앱 클래스는 핀과
큐를 초기화하고 태스크 의존성을 연결하는 composition root이며, 센서 처리,
상태전이, 로그, 텔레메트리, 액추에이터 안전 정책은 각각의 모듈에 들어 있다.

```text
src/main.cpp
  -> app/flight_controller_app
       -> hal/{bno085,bmp388,battery_voltage}_hal
       -> sensors/{imu,barometer,power_sense,stage_link}_task
       -> missions/flight/fsm_task -> core/{booster,sustainer}_state_machine
       -> missions/logging/flight_log_task
       -> missions/telemetry/telemetry_task
       -> missions/system/{actuator,command}_task
       -> hal/flight_actuator_output
```

1단 전이 조건과 시간은 [booster_state_machine.cpp](src/core/booster_state_machine.cpp),
2단은 [sustainer_state_machine.cpp](src/core/sustainer_state_machine.cpp)에서 수정한다.
상태 갱신, 착지 판정과 액추에이터 시퀀스는
[flight_state_machine.cpp](src/core/flight_state_machine.cpp)를 공유한다.
두 단에 같이 적용하는 임계값은 [flight_config.h](include/flight_config.h)에 있다.

## PCB 연결

주요 핀은 제공된 HTML의 PCB net에서 복원했다.

| 기능 | ESP32-S3 GPIO | PCB net |
|---|---:|---|
| BMP388 SDA / SCL | 8 / 9 | CPU_BMP_SDA / CPU_BMP_SCL |
| BNO085 CS / MOSI / SCK / MISO | 10 / 11 / 12 / 13 | CPU_BNO_* |
| BNO085 INT / RESET | 14 / 15 | CPU_BNO_INT / BNO_RESET_ASSERT |
| microSD CS / MISO / MOSI / SCK | 42 / 41 / 40 / 39 | CPU_SD_* |
| E22 M0 / M1 / AUX | 4 / 5 / 6 | CPU_E22_* |
| E22 TX / RX | 17 / 18 | CPU_E22_UART_TX / RX |
| 히터 채널 1 / 2 / 공통 허가 | 3 / 7 / 48 | HEAT_IN1 / HEAT_IN2 / HEAT_ARM |
| 배터리 ADC | 1 | CPU_BAT_ADC |
| 분리 감지 J7 | 2 | STAGE_ID |

J7은 두 보드의 연결 상태를 감지한다. 상태머신, CSV 로그, E22 텔레메트리는
BNO085의 `−Y`축이 위쪽 수직과 이루는 각도를 공유한다. 종축 가속도 적분의
기준은 BNO085의 초기 `+X` 방향이다. 두 축을 실제 기구 조립 방향과 대조해 확인해야 한다.

## 빌드와 업로드

보드에 맞춰 빌드 환경을 지정한다. 기본 환경은 호스트용 `native`다.

```bash
pio run -e flight_s1
pio run -e flight_s2
```

업로드 전 점검 항목은 [platformio.ini](platformio.ini)에 있다. 대상 환경에
`-t upload -t monitor`를 붙여 업로드하고, PCB 표기와 부팅 배너의 `ROLE`을
대조한다. 부저를 켠 빌드에서는 1단은 길게 한 번, 2단은 짧게 두 번 울린다.

부팅 후 `SAFE`에 들어갈 때까지 PCB를 움직이지 않고 기준고도와 초기 자세를
잡는다. 아밍은 지상국에서 LoRa `ARM`을 보내거나, 실내 기능 시험 중 비행
보드의 USB 시리얼에서 `arm`을 입력한다. USB 시리얼 명령은 다음과 같다.

```text
arm      SAFE -> ARMED
disarm   ARMED -> SAFE
sep      시험용 분리 감지 입력
```

### 실내 USB 상태전이 시험

ESP32-S3의 네이티브 USB 포트로 연결하고, 해당 단의 실내 전용 펌웨어를 올린다.
비행·실내 빌드 모두 SD 카드가 마운트되어야 `INIT`에서 `SAFE`로 전이한다. 비행 빌드는
J7 입력이 부팅 점검 동안 300 ms 연속 LOW인지도 확인한다. 실내 빌드의 분리 입력은
`sep` 명령으로 모의하며 J7을 연결할 필요가 없다. 실내 시험에서 SD 마운트에 실패해
`FAULT (INIT_FAILED)`가 뜨면 SD 카드를 확인한 뒤 `reset`으로 다시 검사한다.

```bash
pio run -e indoor_s1 -t upload -t monitor
pio run -e indoor_s2 -t upload -t monitor
```

모니터 속도는 115200이다. `run`을 입력하면 합성 센서 입력으로 `SAFE`부터 `GROUND`까지
한 번에 실행한다. 각 입력을 확인하려면 아래 명령을 하나씩 보낸다.

| 보드 | 명령 순서 |
|---|---|
| 1단 | `arm`, `launch`, `burnout`, `sep`, `apogee`, `land` |
| 2단 | `arm`, `launch`, `sep`, `ignite`, `burnout`, `apogee`, `land` |

`status`는 현재 상태와 원인 코드를 표시하고, `reset`은 모의 비행을 처음부터 시작한다.
화면의 시간은 모의 센서 시각이며 명령 사이에서 흐르지 않는다. 1단 `burnout`은 `SEPARATING`으로,
`sep`는 분리를 확인해 `COAST`로 넘어가게 한다. 상태 전이는 `[FSM]`, 구동 요청은 `[PYRO BLOCKED]`로
확인할 수 있다. 두 실내 빌드는 파이로 출력과 부저를 OFF로 유지한다.

`indoor_s1`의 재부팅 시험에서는 시리얼 명령 `baseline 100`으로 지상 기준고도 100 m를
시험 전용 NVS에 저장한다. `reboot 119.9` 또는 `reboot 120`은 다음 부팅에 사용할 모의
절대고도를 저장하고 ESP32를 재시작한다. 재연결 후 `status`에서 전자는 `SAFE (NONE)`,
후자는 `RECOVERY (REBOOT_RECOVERY)`인지 확인한다. `SAFE`에 들어가려면 SD 카드가 필요하다.
기준고도는 재부팅 뒤에도 남고, 모의 부팅 고도는 한 번만 사용된다.

1단은 연소 종료 감지 또는 타임아웃에서 `SEPARATING`으로 진입해 CH1 단 분리를
한 번 요청한다. CH1과 공통 전원의 OFF까지 완료한 후 J7 분리 확인을 바탕으로
`COAST`로 넘어간다. 이륙 후 2.5초까지 분리가 확인되지 않으면 시퀀스 종료 후
`RECOVERY(NO_SEP)`로 진입한다. `APOGEE`에서 CH2 낙하산 사출을 요청한다.
`COAST`는 분리 후 0.5초 기압 락아웃 이후의 최고고도를 사용한다. 이륙 후 3.5초부터
유효 기압 샘플 5개 연속으로 최고고도 대비 3 m 초과 하락과 수직속도 0 이하를 확인한다.
강제 정점 시각은 이륙 후 6.2초이며,
미분리 회수 경로에서도 스택 전용 시뮬레이션 값이 확정되기 전까지 같은 시각을 쓴다.

1단은 이륙을 감지할 때 사용 중인 지상 기압 기준고도를 ESP32 NVS에 저장한다. 비행 기록이
있는 상태로 재부팅되면 BMP388 안정화 이후 첫 3개 표본의 중앙값을 기준고도와 비교한다.
저장한 지상 기준보다 20 m 이상 높으면 지상 영점 보정 및 IMU 초기화를 기다리지 않고 `RECOVERY`로
진입하며 `REBOOT_RECOVERY`를 기록한다. 이전 전원 주기의 CH2 사출 요청이 저장돼 있으면
재요청하지 않는다. 정상 착지 또는 20 m 미만으로 판정된 재부팅에서는 비행 기록을 지운다.

2단은 현재 무동력 경로에서 정점에 CH2로 낙하산을 사출한다. 정점 판정은 새
기압 샘플 5개를 사용하며 무동력 경로에서는 이륙 후 9초에 정점 타임아웃이 발생한다.
2단 착지 타임아웃은 `APOGEE` 진입 후 140초다. 분리 시점과 2단 점화 경로는 팀 결정이 필요하다.
분리 후 점화 조건이 계속 충족되면 `T_sep + 0.4초`부터 공통 전원을 안정화하고
`T_sep + 0.5초`부터 CH1 ON을 요청한다. CH1 요청 직전에도 점화 조건을 다시 검사한다.

2단은 `DEPLOY`부터 `GROUND` 진입 후 10초까지 최대 20 Hz로 SD와 내부 플래시에
기록한다. 플래시 로그는 LittleFS 볼륨의 `/s2_recovery.csv`에 저장된다.
플래시 기록에는 초기화된 LittleFS 볼륨이 필요하다. `GROUND`의 LoRa 비콘과
반복 부저는 로깅 종료 후에도 동작한다. 현재 보드에는 GPS 입력이 정의되어 있지 않다.

1단은 `ARMED`에서 IMU나 기압계가 무효가 되면 `SAFE`로 복귀하며,
센서가 유효해진 뒤 새 `arm` 명령을 받아야 아밍된다. 이륙 후에는
`IMU_INVALID`와 `BAROMETER_INVALID`를 USB와 SD 로그에 기록하고,
기존 비행·회수 타임아웃을 계속 평가한다.

호스트 상태머신 및 텔레메트리 테스트는 다음과 같이 실행한다.

```bash
pio test -e native
```

PCB 납땜과 주변장치만 점검하는 별도 안전 진단 빌드는 다음과 같다.

```bash
pio run -e pcb_bringup
pio run -e pcb_bringup -t upload
pio device monitor -b 115200
```

사용 절차와 결과 해석은
[`documents/pcb_bringup.md`](documents/pcb_bringup.md)에 정리되어 있다.

## 비행 전에 반드시 해결할 항목

- 물리 아밍 스위치 입력이 없다.
- 점화기 및 사출기 연속성 측정 입력이 없다.
- 출력이 2개뿐이라 서스테이너의 점화, 주 사출, 백업 사출 3개를 분리할 수 없다.
- 문서에서 추가 시뮬레이션이 필요하다고 한 RECOVERY 강제 정점 시각이 없다.
- PCB 종축과 BNO085 좌표축 대응이 확정되지 않았다.
- BNO085의 ±8 G 범위가 시뮬레이션 최대 약 9.4 G보다 작다.
- 기압 기준고도, 배터리 ADC 보정, E22 설정과 국내 주파수 규정 검증이 필요하다.

상세한 안전 제약과 검증 계획은
[`documents/flight_logic.md`](documents/flight_logic.md)와
[`documents/pcb_gap_analysis.md`](documents/pcb_gap_analysis.md)에 있다.

2026-11-16까지의 구현 변경, PCB bring-up 결과, BNO085 장애 원인과 해결 과정,
남은 작업은
[`documents/work_summary_2026-11-16.md`](documents/work_summary_2026-11-16.md)에
통합 정리되어 있다.

## 참고 구현

다시 제공된 NURA 코드의 얇은 `main.cpp`, `FlightControllerApp` 조립 계층,
`HAL -> sensor task -> state -> FSM/log/telemetry` 분리와 상태 및 원인 코드
표현을 참고했다. 이번 프로토타입은 협력형 스케줄러 대신 FreeRTOS 태스크를
쓰며, 태스크 경계의 공유 상태를 큐 메시지와 불변 스냅샷으로 바꿨다.
