# VicPinky 모드 전환(DRIVE/MANUAL) 변경 요약

이번 목표: 웹 버튼으로 모드 전환을 트리거하고, 실제로 **DRIVE ↔ MANUAL** 이 스위칭되는지 확인.

## 1) 웹 UI: `vicpinky_web_teleop/www/index.html`
- 추가된 UI
  - `주행모드 (DRIVE)` 버튼
  - `수동모드 (MANUAL)` 버튼
  - 현재 모드 표시 라벨: `MODE: ...`

## 2) 웹 → ROS 트리거: `vicpinky_web_teleop/www/app.js`
- 추가된 ROS 토픽 퍼블리셔
  - 토픽: `/drive_mode`
  - 타입: `std_msgs/String`
  - 값: `"DRIVE"` 또는 `"MANUAL"`
- 동작 변경
  - DRIVE 모드일 때만 키보드 입력(`cmd_vel`)을 주기적으로 퍼블리시
  - MANUAL 버튼 누르면
    - 즉시 웹에서 정지(`cmd_vel` 0) 송신
    - `/drive_mode`로 `MANUAL` 전송

## 3) 하드웨어 토크 토글(드라이버 제어): `vic_pinky/vicpinky_bringup/bringup.py`
- 추가된 ROS 구독
  - 토픽: `drive_mode`
  - 타입: `std_msgs/String`
  - 값 처리: `DRIVE`, `MANUAL`
- 동작 변경
  - MANUAL 수신 시
    - `set_double_rpm(0, 0)`로 RPM 0 명령
    - `driver.disable()` 호출로 모터 토크 OFF
    - `twist_callback`에서 `cmd_vel` 입력 무시하도록 처리
  - DRIVE 수신 시
    - `driver.enable()` 호출로 모터 토크 ON
    - `set_vel_mode()` 재설정
    - `set_double_rpm(0, 0)`로 안전 복귀
    - `twist_callback`에서 `cmd_vel` 입력 처리 재개

## 빠른 검증 절차
1. `vicpinky_web_teleop` 웹 접속 후 `Connect`
2. `수동모드 (MANUAL)` 클릭
   - 모터 토크가 OFF되는지(손으로 밀었을 때 움직일 수 있는지) 확인
3. `주행모드 (DRIVE)` 클릭
   - 키보드로 `cmd_vel` 기반 주행이 다시 되는지 확인

