# GPR 터널 검사 로봇 · test

터널 아치를 따라 검사 지점을 계산하고 여러 구간을 순서대로 검사하는 기능을 개발하는 브랜치입니다.

- `tunnel_inspection_planner`는 검사판 높이를 기준으로 아치를 나누고 플랫폼 위치와 로봇팔 자세를 계산합니다.
- 구간 제어 노드는 로봇팔의 도착을 확인한 뒤 다음 벽면 검출을 요청합니다. 자동 순회는 기본적으로 꺼져 있습니다(`execute=false`).

## RViz에서 검사 지점 미리 보기

ROS 2 Jazzy와 패키지 의존성을 설치한 뒤 저장소 루트에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to tunnel_inspection_planner
source install/setup.bash
rviz2 -d src/tunnel_inspection_planner/rviz/coverage_planner.rviz &
ros2 run tunnel_inspection_planner coverage_planner_node --ros-args -p target_index:=-1
```

기본 검사판 높이 30 cm 기준으로 아치 위의 검사 지점 43개를 표시합니다.

> **주의** — `target_index=-1`은 시각화 전용입니다. 유효한 지점 번호를 지정하면 목표 자세가 발행되어 연결된 실물 로봇팔이 움직일 수 있습니다.
