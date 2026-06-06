# Smart Logistics Robot 개발 작업 요약

이 문서는 현재까지 진행한 개발 작업을 단계별로 정리한 개발 기록이다.

## 1. 전체 개발 기획 문서 작성

작성 위치:

- `docs/codexfile/01_project_overview.md`
- `docs/codexfile/02_hardware_analysis.md`
- `docs/codexfile/03_system_architecture.md`
- `docs/codexfile/04_protocol_design.md`
- `docs/codexfile/05_development_plan.md`

주요 내용:

- Raspberry Pi 5를 상위 제어 두뇌로 사용하고 PRIZM은 하드웨어 실행 보드로 분리하는 구조를 정리했다.
- SLAM은 사용하지 않고, 고정 경기장 맵과 RPLIDAR 거리 보정 기반으로 주행하는 방향을 확정했다.
- Raspberry Pi, PRIZM, 노트북의 역할을 분리했다.
- PRIZM은 전체 경기 시나리오를 직접 실행하지 않고, Pi 명령에 따라 모터/리프트/센서/QR/부저만 실행하도록 설계했다.
- PRIZM Serial baudrate는 9600으로 고정했다.
- RPLIDAR 통신은 라이다 기본값을 유지하고, PRIZM Serial 9600과 혼동하지 않도록 정리했다.
- `CMD:DRIVE`는 1회성 장시간 명령이 아니라 Pi가 약 100ms 주기로 반복 송신하는 구조로 설계했다.
- PRIZM drive command TTL 만료 시 자동 정지하는 안전 구조를 문서화했다.
- HuskyLens 초기화 실패 시 `WARN:HUSKYLENS_FAIL`을 출력하고 `READY:PRIZM`까지 진행하는 구조를 설계했다.
- QR ID와 목적 구역 매핑은 PRIZM이 아니라 Raspberry Pi `config.json`에서 처리하도록 정리했다.
- `/dev/ttyUSB0`, `/dev/ttyUSB1` 순서 변경 가능성을 고려해 config에서 포트를 수정할 수 있게 설계했다.
- 대시보드 config 저장 시 값 검증이 필요하다는 내용을 추가했다.
- 대시보드 수동 테스트 버튼과 비상정지 버튼 요구사항을 설계에 포함했다.

## 2. PRIZM 명령 실행 펌웨어 MVP 구현

구현 파일:

- `src/prizm/prizm_controller/prizm_controller.ino`

주요 구현:

- `setup()`에는 초기화만 남기고 기존 경기 주행 시나리오를 제거했다.
- PRIZM 시작 직후 자동 전진, 자동 회전, QR 순회, 팔레트 이동이 실행되지 않도록 했다.
- `loop()`에서 Serial 명령을 수신하고 명령별 하드웨어 실행만 처리하도록 구성했다.
- PRIZM Serial은 `Serial.begin(9600)`으로 고정했다.
- PRIZM 통신에 115200은 사용하지 않는다.
- `#include <PRIZM.h>`, `#include <HUSKYLENS.h>`, `#include <Wire.h>` 구조와 `PRIZM`, `EXPANSION`, `HUSKYLENS` 객체를 유지했다.
- 기존 하드웨어 상수값을 반영했다.
  - 초음파 포트
  - TCRT 포트
  - 부저 핀
  - 리프트 EXPANSION 주소
  - 리프트 출력값
  - 회전 tick 보정값
  - drive power limit
- 지원 명령:
  - `CMD:STOP`
  - `CMD:DRIVE,L:<left>,R:<right>`
  - `CMD:TURN,L,<degree>`
  - `CMD:TURN,R,<degree>`
  - `CMD:LIFT,UP`
  - `CMD:LIFT,DOWN`
  - `CMD:QR`
  - `REQ:SENSOR`
  - `CMD:BUZZER`
- 지원 응답:
  - `READY:PRIZM`
  - `WARN:HUSKYLENS_FAIL`
  - `OK:STOP`
  - `OK:DRIVE`
  - `OK:TURN_LEFT`
  - `OK:TURN_RIGHT`
  - `OK:LIFT_UP`
  - `OK:LIFT_DOWN`
  - `OK:BUZZER`
  - `QR:<id>`
  - `SENSOR,TCRT:<l><c><r>,F:<front>,B:<back>,L:<left>,R:<right>`
  - `ERR:<message>`
- `CMD:DRIVE,L:20,R:20`이 논리 전진이 되도록 오른쪽 모터 부호 반전을 적용했다.
- `DRIVE_COMMAND_TTL_MS`를 두고 마지막 drive 명령이 끊기면 PRIZM이 자동 정지하도록 구현했다.
- `CMD:STOP`은 drive, lift를 모두 정지하고 driving 상태를 해제하도록 구현했다.
- 회전/리프트/부저/QR 대기 중에도 Serial을 폴링해 `CMD:STOP`을 처리할 수 있게 했다.
- HuskyLens 초기화 실패 시 무한 대기하지 않고 `WARN:HUSKYLENS_FAIL` 출력 후 `READY:PRIZM`을 출력하도록 했다.
- HuskyLens 실패 상태에서 `CMD:QR` 요청 시 `QR:-1`을 반환하도록 했다.

## 3. Raspberry Pi MVP 코드 구현

구현 파일:

- `src/pi/main.py`
- `src/pi/lidar_reader.py`
- `src/pi/prizm_serial.py`
- `src/pi/robot_state.py`
- `src/pi/dashboard_server.py`
- `src/pi/config.json`
- `src/pi/requirements.txt`
- `src/pi/static/index.html`
- `src/pi/static/app.js`
- `src/pi/static/style.css`

주요 구현:

- Raspberry Pi에서 PRIZM Serial, RPLIDAR, dashboard server를 함께 실행하는 MVP를 만들었다.
- PRIZM이 없어도 대시보드는 실행되도록 했다.
- RPLIDAR가 없어도 대시보드는 실행되도록 했다.
- PRIZM Serial은 반드시 9600 baud로 연결하도록 구현했다.
- `pyserial`과 `rplidar` import는 연결 함수 안에서 처리해 패키지가 없어도 서버 시작이 죽지 않게 했다.
- PRIZM 응답 로그를 Pi에서 수집해 대시보드에 표시하도록 했다.
- RPLIDAR 값을 방향별 요약값으로 계산하도록 구현했다.
  - `F`
  - `FL`
  - `FR`
  - `L`
  - `R`
  - `B`
  - `MIN`
  - `C`
  - `OK`
- 유효 라이다 값이 없으면 999를 사용하도록 했다.
- `MIN < min_front_clearance_cm`이면 Pi가 `CMD:STOP`을 전송하도록 했다.
- 충돌 위험 상태에서 STOP이 반복 송신되지 않도록 `collision_stop_sent` 플래그를 사용했다.
- `RobotState`를 thread-safe 형태로 만들어 `/api/state`에서 바로 JSON으로 반환할 수 있게 했다.
- 최근 PRIZM 로그와 Pi 로그는 최대 100개 정도로 제한했다.
- config 기본 구조를 작성했다.
  - field
  - areas
  - robot
  - lidar
  - safety
  - ports
  - prizm
  - qr_map
- dashboard API를 구현했다.
  - `GET /`
  - `GET /api/state`
  - `GET /api/config`
  - `POST /api/config`
  - `POST /api/command`
- dashboard 수동 테스트 버튼을 구현했다.
  - `STOP`
  - `REQ SENSOR`
  - `QR SCAN`
  - `DRIVE TEST`
  - `TURN LEFT`
  - `TURN RIGHT`
  - `LIFT UP`
  - `LIFT DOWN`
  - `BUZZER`
- `DRIVE_TEST`는 짧은 시간 동안 `CMD:DRIVE`를 반복 송신하고 마지막에 `CMD:STOP`을 보내도록 구현했다.
- 대시보드에 필드 맵, 로봇 위치, 라이다 위치, 라이다 값, 센서 값, 로그, config editor를 표시했다.

## 4. Pi MVP 코드 리뷰 문서 작성

작성 파일:

- `docs/codexfile/06_pi_mvp_code_review.md`

주요 리뷰 내용:

- PRIZM Serial 9600 유지 여부 확인.
- `src/pi` 내부 115200 미사용 여부 확인.
- RPLIDAR와 PRIZM 포트 분리 여부 확인.
- `WARN:HUSKYLENS_FAIL` 후 `READY:PRIZM` 처리 여부 확인.
- pyserial/rplidar 패키지 미설치 시 대시보드 유지 여부 확인.
- PRIZM/RPLIDAR 미연결 상태에서 dashboard 유지 여부 확인.
- `DRIVE_TEST` 중 STOP 처리 위험 검토.
- TEST/BUSY 상태에서 위험 명령 동시 실행 가능성을 P0 문제로 식별.
- READY 수신 전 위험 명령 전송 가능성을 P1 문제로 식별.
- 긴 명령 중 mode가 IDLE로 남는 문제를 P1 문제로 식별.
- API 예외가 JSON으로 반환되지 않을 수 있는 문제를 P1 문제로 식별.
- config 검증 범위 부족 문제를 P1 문제로 식별.
- 포트 변경이 실행 중 객체에 반영되지 않는 문제를 P1 문제로 식별.

## 5. P0/P1 안전 문제 수정

수정 파일:

- `src/pi/main.py`
- `src/pi/prizm_serial.py`
- `src/pi/robot_state.py`
- `src/pi/dashboard_server.py`
- `src/pi/static/app.js`
- `src/pi/static/index.html`
- `src/pi/static/style.css`

주요 수정:

- `PrizmSerial`에 DRIVE_TEST 취소용 `threading.Event`를 추가했다.
- `STOP` 명령이 들어오면 cancel event를 즉시 set 하도록 했다.
- `drive_for_test()`는 매 반복마다 cancel event를 확인하고 set 되어 있으면 종료하도록 했다.
- DRIVE_TEST 종료 시 항상 `CMD:STOP`을 한 번 더 보내도록 했다.
- `CMD:DRIVE` 송신 직전에도 cancel event를 확인해 STOP 후 drive 재송신을 차단했다.
- 위험 명령은 `mode == IDLE`이고 `prizm.ready == True`일 때만 허용하도록 했다.
- `DRIVE_TEST` 중 mode를 `TEST`로 유지하도록 했다.
- `TURN`, `LIFT`, `QR`, `BUZZER` 실행 중 mode를 `BUSY`로 유지하도록 했다.
- BUSY/TEST/DANGER/ERROR 상태에서는 위험 명령과 config 저장을 차단하도록 했다.
- `STOP`은 모든 상태에서 허용하도록 했다.
- `/api/command`, `/api/config` 예외를 JSON으로 반환하도록 wrapper를 추가했다.
- config 검증을 강화했다.
  - `drive_test_duration_sec`
  - `turn_test_degree`
  - `lidar.min_distance_cm`
  - `lidar.max_distance_cm`
  - `lidar.sector_deg`
  - `areas.zones`
  - `qr_map`
- 포트 변경 시 main.py 재시작이 필요하다는 메시지를 대시보드와 API 응답에 추가했다.
- main loop의 주기 `REQ:SENSOR`는 `prizm.ready == True`이고 mode가 IDLE일 때만 보내도록 수정했다.

## 6. 실제 테스트 보완 작업

수정 파일:

- `src/pi/main.py`
- `src/pi/prizm_serial.py`
- `src/pi/lidar_reader.py`
- `src/pi/robot_state.py`
- `src/pi/dashboard_server.py`
- `src/pi/static/index.html`
- `src/pi/static/app.js`
- `src/pi/static/style.css`
- `src/prizm/prizm_controller/prizm_controller.ino`

주요 수정:

- 대시보드 상단에 항상 보이는 `EMERGENCY STOP` 버튼을 추가했다.
- STOP 버튼은 serial port가 열려 있으면 ready 여부와 관계없이 활성화되도록 했다.
- DRIVE_TEST를 HTTP handler에서 직접 오래 blocking하지 않도록 background thread로 분리했다.
- DRIVE_TEST 중에도 main loop와 라이다 update가 계속 실행될 수 있게 했다.
- Pi Serial 수신 방식을 `readline()` 중심에서 `_rx_buffer` 누적 방식으로 변경했다.
- 개행이 오기 전까지 partial line을 RX로 확정하지 않게 했다.
- `RX:0` 같은 조각 로그가 sensor parser에 들어가지 않도록 했다.
- SENSOR 응답이 깨진 경우 `BAD_SENSOR_FORMAT` 로그를 남기고 sensor state는 갱신하지 않도록 했다.
- PRIZM firmware의 `handleSensorRequest()`에서 센서 값을 먼저 변수에 저장한 뒤 한 줄로 출력하도록 수정했다.
- 초음파 값이 비정상 범위이면 999로 보정하는 `sanitizeDistance()`를 추가했다.
- BUSY/TEST 상태와 active command를 dashboard에 표시하도록 했다.
- BUSY 중에는 STOP만 활성화하고 위험 명령 버튼은 비활성화되도록 했다.
- 버튼 비활성화 이유를 dashboard에 표시하도록 했다.
- RPLIDAR debug 정보를 추가했다.
  - raw point count
  - valid point count
  - quality filter count
  - distance filter count
  - parse error count
  - OK=false reason
- `angle_bins`를 추가했다.
  - 0도부터 330도까지 30도 단위 최소 거리
- 대시보드에 라이다 캘리브레이션 보조 정보를 표시했다.
  - `angle_offset_deg`
  - `sector_deg`
  - `min_quality`
  - `min_distance_cm`
  - `max_distance_cm`
  - angle bins
- `Lidar OK=false`일 때 안내 문구를 dashboard에 표시했다.
- 콘솔 print/log를 강화했다.
  - `[SYSTEM]`
  - `[CONFIG]`
  - `[DASHBOARD]`
  - `[PRIZM]`
  - `[LIDAR]`
  - `[DRIVE_TEST]`
- 라이다 summary 콘솔 출력은 1초 간격으로 제한했다.

## 7. READY:PRIZM 놓침 문제 보완

수정 파일:

- `src/pi/prizm_serial.py`
- `src/pi/main.py`
- `src/pi/robot_state.py`
- `src/pi/static/index.html`
- `src/pi/static/app.js`

문제:

- PRIZM START를 main.py 실행 전에 누르면 PRIZM은 `READY:PRIZM`을 이미 출력한다.
- Pi가 serial port를 늦게 열면 `READY:PRIZM` 로그를 놓친다.
- 이 경우 serial port는 열려 있지만 `prizm.ready == False`로 남는다.

수정 내용:

- serial port open 직후 상태를 `serial_open_but_ready_unknown`으로 표시하도록 했다.
- 연결 직후 `READY:PRIZM`만 오래 기다리지 않고 짧게 확인한 뒤 ready probe를 수행하도록 했다.
- ready probe 방식을 추가했다.
  - `CMD:STOP` 전송
  - `OK:STOP` 수신 시 `prizm.ready = True`
  - `REQ:SENSOR` 전송
  - `SENSOR,...` 응답 수신 시 `prizm.ready = True`
- `WARN:HUSKYLENS_FAIL`은 실패로 보지 않고 로그로만 남기도록 했다.
- `ERR:BUSY`는 ready 성공으로 보지 않지만 serial open 상태는 유지하도록 했다.
- main loop에서 `prizm.connected == True`이고 `prizm.ready == False`이면 1.5초 제한으로 ready probe를 반복하도록 했다.
- `REQ_SENSOR`는 ready가 false여도 serial port가 열려 있고 IDLE이면 허용하도록 했다.
- 위험 명령은 여전히 `prizm.ready == True`이고 `mode == IDLE`일 때만 허용하도록 유지했다.
- dashboard에 ready 관련 상태를 추가했다.
  - serial connected
  - ready
  - ready probe status
  - last ready probe time
  - last PRIZM RX line
- 콘솔 ready probe 로그를 추가했다.
  - `[PRIZM] Serial open, waiting/probing for ready`
  - `[PRIZM] TX CMD:STOP (ready probe)`
  - `[PRIZM] RX OK:STOP`
  - `[PRIZM] Ready: true by OK:STOP`
  - `[PRIZM] TX REQ:SENSOR (ready probe)`
  - `[PRIZM] Ready: true by SENSOR response`

## 8. 현재 주요 실행 구조

Raspberry Pi:

- `src/pi/main.py`
  - config 로드
  - RobotState 생성
  - dashboard server 시작
  - PRIZM serial 연결
  - RPLIDAR 연결
  - main loop에서 PRIZM RX, ready probe, lidar update, 안전 STOP 처리

PRIZM Serial:

- `src/pi/prizm_serial.py`
  - 9600 baud 고정
  - PRIZM 명령 송신
  - RX line buffering
  - READY/probe 상태 판단
  - SENSOR 파싱
  - DRIVE_TEST thread
  - STOP cancel event

RPLIDAR:

- `src/pi/lidar_reader.py`
  - 라이다 연결
  - scan 데이터 수신
  - 방향별 요약값 계산
  - angle bins 계산
  - OK=false reason 기록

Dashboard:

- `src/pi/dashboard_server.py`
  - 표준 라이브러리 `http.server` 기반
  - state/config/command API 제공
  - 위험 명령 권한 검증
  - config 검증

- `src/pi/static/index.html`
- `src/pi/static/app.js`
- `src/pi/static/style.css`
  - field map
  - state 표시
  - PRIZM ready/probe 상태 표시
  - lidar 값 표시
  - lidar calibration 표시
  - angle bins 표시
  - manual command buttons
  - EMERGENCY STOP
  - logs
  - config editor

## 9. 현재 유지 중인 안전 조건

- PRIZM Serial baudrate는 9600으로 고정.
- PRIZM 통신에 115200 사용 없음.
- STOP은 serial port가 열려 있으면 ready 여부와 무관하게 전송 가능.
- 위험 명령은 `mode == IDLE`이고 `prizm.ready == True`일 때만 허용.
- DRIVE_TEST 중 STOP을 누르면 cancel event가 set 되고 이후 `CMD:DRIVE` 재송신을 막음.
- DRIVE_TEST 종료 경로에서는 항상 `CMD:STOP`을 한 번 더 전송.
- BUSY/TEST/DANGER/ERROR 상태에서는 위험 명령 비활성화.
- 라이다 `MIN`이 안전거리 미만이면 Pi가 `CMD:STOP` 전송.
- 충돌 위험 STOP은 반복 송신되지 않도록 제한.
- Ctrl+C 종료 시 PRIZM에 STOP을 보내고 RPLIDAR motor stop/disconnect를 시도.

## 10. 검증 기록

수행한 검증:

- Python 구문 검사:
  - Windows 환경에서 `python3 -m py_compile ...`은 실제 컴파일을 수행하지 못하고 `Python`만 출력하며 실패했다.
  - 같은 파일들에 대해 `py -m py_compile ...`은 통과했다.
- `src/pi` 내부 `115200` 검색:
  - 결과 없음.
- PRIZM firmware:
  - `Serial.begin(9600)` 유지 확인.
- 핵심 코드 검색:
  - `baudrate=9600`
  - `Serial.begin(9600)`
  - `_drive_cancel`
  - `DRIVE_TEST_CANCELLED`
  - `BAD_SENSOR_FORMAT`
  - `angle_bins`
  - `probe_ready`
  - `serial_open_but_ready_unknown`
  - `ready_by_OK:STOP`
  - `ready_by_SENSOR response`

## 11. 다음 실제 테스트 항목

1. PRIZM START를 main.py 실행 전에 누른 뒤 `python3 main.py` 실행.
2. `READY:PRIZM`을 놓쳐도 ready probe로 `OK:STOP` 또는 `SENSOR,...`를 받아 ready가 true가 되는지 확인.
3. PRIZM START를 main.py 실행 후 누른 경우 `READY:PRIZM` 수신으로 ready가 true가 되는지 확인.
4. Dashboard에서 serial connected, ready, ready probe status, last ready probe time, last PRIZM RX line 확인.
5. EMERGENCY STOP 버튼이 항상 상단에 보이고 serial open 상태에서 활성화되는지 확인.
6. REQ SENSOR가 ready false 상태에서도 ready probe 목적으로 동작하는지 확인.
7. SENSOR 응답이 한 줄로 들어오는지 확인.
8. DRIVE_TEST 중 STOP 이후 추가 `CMD:DRIVE`가 송신되지 않는지 확인.
9. DRIVE_TEST 중에도 라이다 summary가 계속 갱신되는지 확인.
10. `Lidar OK=false` 발생 시 angle bins와 debug reason을 보고 USB 전원, 노이즈, 필터 조건을 점검.
