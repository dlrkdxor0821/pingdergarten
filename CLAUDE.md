# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 절대 금지

- **git 관련 작업은 절대 하지 말 것.** 커밋, 푸시, 브랜치 변경, `.gitignore` 수정, 스테이징/언스테이징 등 일체 금지. 사용자가 직접 처리한다.

## 코드 수정 워크플로

1. **수정 전 허락 받기.** 어떤 파일을 어떻게 바꿀지 먼저 설명하고 사용자의 승인을 받은 뒤에 편집한다. 단순 오타 수정도 예외 없이 확인.
4. **애매하면 무조건 질문.** 요청 의도, 범위, 방법 중 조금이라도 불확실한 부분이 있으면 추측하지 말고 먼저 물어본다. 혼자 판단해서 진행하지 않는다.
2. **수정 후 스스로 검증·테스트.** 변경한 패키지는 `colcon build --packages-select <pkg>`로 빌드 통과 확인, Python은 `python -m py_compile` 또는 import 점검, 가능하면 launch/run으로 실제 동작까지 확인.
3. **결과 명확히 보고.** "성공"/"실패"를 분명히 말하고, 실패 시 에러 메시지 원문과 추정 원인을 함께 전달. 검증 자체가 불가능한 경우(예: 하드웨어 필요)에는 "검증 못 함"이라고 솔직히 명시.

## Repository scope

이 repo는 `/home/vic` 루트 — Raspberry Pi(Vic Pinky 로봇)의 **dotfiles/셸 설정** 추적용. 실제 로봇 코드는 `vicpinky_ws/`에 있고 별도 repo라서 여기서는 gitignore됨.

## Environment

- Ubuntu 24.04 / ROS 2 **Jazzy** / zsh
- ROS는 기본 미소스. [.zshrc](.zshrc)의 `jazzy` 함수 실행 시 `/opt/ros/jazzy/setup.zsh` 소스 + `ROS_DOMAIN_ID=119` 설정.

## ROS 패키지 역할 (`vicpinky_ws/src/`)

- **`vic_pinky/vicpinky_bringup`** — 모터 드라이버 노드. `/cmd_vel` 구독 + `/drive_mode`(`DRIVE`/`MANUAL`) 구독으로 모터 토크 on/off 제어.
- **`vic_pinky/vicpinky_description`** — URDF, 메쉬, RViz 설정 (로봇 모델 정의).
- **`vic_pinky/vicpinky_navigation`** — Nav2 + slam_toolbox launch/params/맵 (지도 작성·자율주행).
- **`vicpinky_web_teleop`** — 브라우저 기반 원격조종. rosbridge(`9090`) + 웹 UI(`8080`)에서 `/cmd_vel`·`/drive_mode` 퍼블리시, `/dev/video0` MJPEG 스트림 제공.
- **`sllidar_ros2`** — Slamtec RPLIDAR 드라이버 (벤더 패키지).

## Common commands

```zsh
jazzy                                # ROS 환경 활성화
cd ~/vicpinky_ws && colcon build --symlink-install
ros2 launch vicpinky_bringup bringup.launch.xml
ros2 launch vicpinky_web_teleop web_teleop.launch.xml
```

모드 전환(DRIVE↔MANUAL) 동작 상세는 [vicpinky_ws/mode_switch_changes.md](vicpinky_ws/mode_switch_changes.md) 참고.
