# GPR Robot Workspace - Test Branch

터널 내부의 GPR(Ground Penetrating Radar) 비파괴 검사를 자동화하기 위한 ROS 2 기반 로봇 제어 시스템입니다.

기존 main 브랜치의 벽면 인식 및 로봇팔 제어 기능을 기반으로 터널 아치 전체에 대한 검사 경로 계획과 다구간 자동 검사 기능을 개발하는 브랜치입니다.

## 개발 환경

- ROS 2 Jazzy
- Gazebo Harmonic
- RViz2
- Python 3
- AgileX Piper Robot Arm
- CygLiDAR D1

## 주요 기능

### 기존 기능

- 3D LiDAR Point Cloud 기반 터널 벽면 인식
- RANSAC 및 SVD 기반 벽면 평면 추정
- 역기구학(IK) 기반 로봇팔 제어
- 벽면 정렬 및 법선 방향 직선 접근
- Gazebo 기반 터널 시뮬레이션 및 HIL 연동

### 추가 개발 기능

- 터널 아치 형상 기반 검사 경로 자동 생성
- 검사판 크기를 고려한 검사 지점(Waypoint) 계산
- 이동 플랫폼과 로봇팔의 위치 및 자세 계산
- 로봇팔 도달 가능 영역 및 충돌 검토
- 손목 관절 자세 보정 및 검사판 정렬
- 다구간 순차 검사 및 벽면 재검출 기능
- RViz2 기반 검사 경로 시각화

## 주요 패키지 구성

| Package | Description |
|---------|-------------|
| cyglidar_d1 | 3D LiDAR 센서 드라이버 |
| piper_description | 로봇 URDF 모델 및 센서 좌표계 구성 |
| piper_controller | 역기구학, 관절 제어 및 손목 자세 보정 |
| contact_planner | 벽면 인식 및 접촉 자세 계획 |
| tunnel_wall_detector | 벽면 검출 및 구간별 재검출 |
| tunnel_hil_sim | Gazebo 터널 시뮬레이션 및 HIL 환경 |
| piper_platform_gui | 이동 플랫폼 제어 GUI |
| tunnel_inspection_planner | 터널 검사 경로 생성 및 다구간 순차 제어 |
| tunnel_inspection_interfaces | 검사 구간 제어를 위한 ROS 2 메시지 정의 |

## 자동 검사 프로세스 (개발 중)

1. 터널 형상 및 검사판 크기 설정
2. 터널 아치 전체 검사 지점 생성
3. 플랫폼 위치 및 로봇팔 목표 자세 계산
4. 목표 검사 구간으로 이동
5. LiDAR 기반 벽면 검출 및 정렬
6. 벽면 방향으로 검사판 접근
7. 다음 검사 구간으로 이동 및 반복

## Build

```bash
git submodule update --init --recursive
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Simulation

### 터널 HIL 시뮬레이션

```bash
ros2 launch tunnel_hil_sim tunnel_piper_hil.launch.py
```

### 검사 경로 시각화

```bash
rviz2 -d src/tunnel_inspection_planner/rviz/coverage_planner.rviz &
ros2 run tunnel_inspection_planner coverage_planner_node --ros-args -p target_index:=-1
```

## 검사 경로 설정

| Parameter | Default |
|-----------|---------|
| 터널 아치 반지름 | 4.0 m |
| 터널 직선 측벽 높이 | 3.0 m |
| 검사판 높이 | 0.30 m |
| 아치 검사 지점 수 | 43개 |
| 목표 이격 거리 | 0.06 m |

## Development Status

현재 터널 아치 검사 경로 생성 및 다구간 자동 검사 기능을 개발하고 있습니다.

- [x] 터널 벽면 검출
- [x] 로봇팔 역기구학 제어
- [x] 벽면 정렬 및 접근 기능 구현
- [x] 터널 아치 검사 경로 생성
- [x] RViz2 검사 지점 시각화
- [ ] 실물 로봇팔 다구간 자동 검사 검증
- [ ] 전체 터널 검사 시스템 통합 검증

> 다구간 자동 검사 기능은 개발 단계이며, 실물 로봇팔을 이용한 전체 구간 자동 운전은 추가 검증이 필요합니다.
