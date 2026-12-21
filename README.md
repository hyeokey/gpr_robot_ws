# GPR Robot Workspace

터널 내부의 GPR(Ground Penetrating Radar) 비파괴 검사를 자동화하기 위한 ROS 2 기반 로봇 제어 시스템입니다.

Piper 6축 로봇팔과 3D LiDAR를 활용하여 터널 벽면을 인식하고, 검사 장비가 벽면과 평행한 자세를 유지하며 접근할 수 있도록 제어합니다.

## 개발 환경

- ROS 2 Jazzy
- Gazebo Harmonic
- RViz2
- Python 3
- AgileX Piper Robot Arm
- CygLiDAR D1

## 주요 기능

- 3D LiDAR Point Cloud 기반 터널 벽면 인식
- RANSAC 및 SVD 기반 벽면 평면 추정 및 법선 벡터 계산
- 역기구학(IK) 기반 로봇팔 자세 제어
- 벽면 정렬 및 법선 방향 직선 접근
- Gazebo 기반 가상 터널 환경 구축
- 실물 로봇팔과 시뮬레이션 간 HIL(Hardware-in-the-Loop) 연동

## 패키지 구성

| Package | Description |
|---------|-------------|
| cyglidar_d1 | 3D LiDAR 센서 드라이버 |
| piper_description | 로봇 URDF 모델 및 센서 좌표계 구성 |
| piper_controller | 로봇팔 역기구학 및 관절 제어 |
| contact_planner | 벽면 인식 및 접촉 자세 계획 |
| tunnel_wall_detector | 터널 벽면 검출 및 목표 자세 계산 |
| tunnel_hil_sim | Gazebo 터널 시뮬레이션 및 HIL 환경 |
| piper_platform_gui | 시뮬레이션 내 이동 플랫폼 제어 GUI |

## 시스템 동작 과정

1. LiDAR를 이용한 3D Point Cloud 수집
2. 터널 벽면 평면 검출 및 법선 벡터 계산
3. 검사판과 벽면의 정렬 자세 계산
4. 역기구학을 이용한 로봇팔 관절 제어
5. 벽면 법선 방향으로 검사판 접근

## Build

```bash
git submodule update --init --recursive
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Simulation

### 가상 터널 및 LiDAR 시뮬레이션

```bash
ros2 launch tunnel_hil_sim tunnel_sensor_demo.launch.py
```

### 실물 로봇팔 연동 시뮬레이션

```bash
ros2 launch tunnel_hil_sim tunnel_piper_hil.launch.py
```

자세한 시뮬레이션 환경 및 실행 방법은
[tunnel_hil_sim README](src/tunnel_hil_sim/README.md)를 참고하세요.
