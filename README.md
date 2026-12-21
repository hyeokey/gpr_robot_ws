# GPR 터널 검사 로봇 · main

LiDAR 점군에서 터널 벽면을 검출하고 Piper 로봇팔의 검사판을 벽에 맞춰 정렬한 뒤 접근시키는 ROS 2 워크스페이스입니다.

- `tunnel_wall_detector`는 벽면의 위치와 법선 방향을 추정합니다.
- `piper_controller`는 목표 자세에 맞춰 관절 각도를 계산하고 검사판을 전진시킵니다.
- `tunnel_hil_sim`은 Gazebo에서 터널과 가상 LiDAR를 재현합니다.

## 가상 LiDAR 데모

ROS 2 Jazzy와 Gazebo Harmonic 및 패키지 의존성을 설치한 뒤 저장소 루트에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to tunnel_hil_sim
source install/setup.bash
ros2 launch tunnel_hil_sim tunnel_sensor_demo.launch.py
```

실물 로봇팔 없이 가상 센서의 점군을 확인할 수 있습니다. 실제 팔의 움직임을 Gazebo에 반영하는 방법은 [HIL 설정 가이드](src/tunnel_hil_sim/README.md)를 참고하세요.
