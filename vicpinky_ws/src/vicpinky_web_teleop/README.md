# vicpinky_web_teleop

브라우저에서 **실시간 카메라**를 보고, **키 매핑/선속도/각속도**를 설정해 `cmd_vel`(`geometry_msgs/Twist`)을 퍼블리시하는 웹 UI입니다.

## 실행(한 번에)

```bash
cd ~/vicpinky_ws
source /opt/ros/jazzy/setup.zsh   # bash면 setup.bash
sudo apt update
sudo apt install -y ros-jazzy-rosbridge-server
colcon build --packages-select vicpinky_web_teleop pinkylib --symlink-install
source install/setup.zsh
ros2 launch vicpinky_web_teleop web_teleop.launch.xml
```

기본 포트:
- rosbridge websocket: `9090`
- 웹 UI: `8080`

브라우저에서 `http://ROBOT_IP:8080` 를 열고, WS URL을 `ws://ROBOT_IP:9090`으로 바꾸면 됩니다.

## 카메라/토픽

- 기본 카메라 디바이스: `/dev/video0`
- 브라우저 표시: `http://ROBOT_IP:8080/stream.mjpg` (MJPEG)
- **ROS 토픽 없이** 카메라 스트림을 HTTP로 직접 보냅니다(브라우저가 UDP를 직접 받지 못하므로 HTTP로 제공합니다).

## 안전

- 키를 떼면 0
- 페이지 포커스가 사라지면(blur/tab change) 0
- E-STOP 버튼 또는 Space로 즉시 0을 송신

