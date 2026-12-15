# 실내 Ackermann 차량 SLAM·위치추정·웨이포인트 주행 (HL만도 캡스톤, 2026.03–06)

Jetson Nano에서 ROS2 Humble(Docker)로 실내 맵을 만들고, 그 맵 위에서 위치를 추정하며 웨이포인트를 따라가는 Ackermann(전륜 조향·후륜 구동) 차량입니다. 하위 제어(구동·조향)는 AURIX TC275가 맡고, Jetson과는 CAN으로 연결했습니다.

이 레포는 2026-06-22 최종 발표 시점에 차량에서 돌던 코드와 설정을 백업본에서 정리한 것입니다. 코드는 실차에서 쓰던 그대로 두었고, 알려진 문제는 아래 "한계"에 적었습니다.

**팀**: 2인 (정선우 팀장, 김현동)
- 정선우: SLAM·AMCL·오도메트리(`encoder_odom_node`), Stanley 웨이포인트 주행 노드, Jetson↔TC275 CAN 연동, 시스템 통합
- 김현동: 신호등 카메라 인식(`src/traffic_light/`)
- 공동: TC275 펌웨어(구동 속도 제어, 서보 조향)

![map3](docs/img/map3.png)

## 시스템 구성

| 구분 | 내용 |
|---|---|
| 상위 제어기 | Jetson Nano (Ubuntu 18.04) + Docker Ubuntu 22.04 / ROS2 Humble |
| 하위 제어기 | Infineon AURIX TC275 (구동 모터 속도 제어, 서보 조향) |
| LiDAR | RPLidar A1M8 (최대 12m) |
| IMU | Handsfree A9 (자이로 z축 각속도만 사용) |
| 엔코더 | 좌/우 후륜, TC275가 카운트를 CAN 0x210으로 송신 |
| 통신 | Jetson ↔ TC275 CAN 500kbps (명령 0x200, 엔코더 0x210) |

### tf 트리

```
map ──(AMCL / slam_toolbox)──> odom ──(encoder_odom_node)──> base_footprint ──(URDF)──> base_link ─┬─> laser
                                                                                                  └─> imu_link
```

- `odom → base_footprint`: 엔코더 이동거리 + IMU 자이로 각속도 적분 (중점 적분)
- `map → odom`: 맵 작성 시 slam_toolbox, 주행 시 AMCL이 라이다 스캔으로 누적 오차 보정

## 폴더

```
src/
  encoder_odom/encoder_odom_node.py   엔코더(CAN 0x210) + 자이로 → /wheel/odom, odom→base_footprint tf
  waypoint_follower/
    waypoint_stanley_test.py          map→base_footprint 위치로 Stanley 조향 계산 → CAN 0x200 송신
    set_initial_pose.py               AMCL 초기 위치 자동 지정 (/initialpose 3회 발행)
    cmd_vel_to_can.py                 Nav2 사용 시 /cmd_vel → CAN 변환 (제자리 회전 → 저속 전진 회전)
  tools/                              웨이포인트 기록(RViz 클릭 / 주행 궤적), yaw 소스 비교용 로거
  tests/                              장애물 정지, 주차 테스트 노드
  traffic_light/traffic_light.py      신호등 인식 → /traffic_state (담당: 김현동)
  my_robot_bringup/, my_robot_description/   bringup launch, URDF
config/   slam.yaml, nav2_params.yaml, ekf.yaml(최종 미사용)
maps/     map3 (0.05m/cell), map4 (0.03m/cell)
data/     waypoints.csv, stanley_drive_log.csv (실주행 로그)
scripts/start_car.sh   tmux 창별로 CAN → 라이다 → IMU → URDF → odom → AMCL → 초기위치 → 카메라 → Stanley 순서 실행
```

## 진행하며 바꾼 것

**1. yaw 소스 선택: 자이로 적분**
- IMU orientation(9축 융합값)은 실내 지자기 왜곡으로 yaw가 갑자기 튀어서 버렸습니다.
- 조향각 기반 yaw(ds·tan δ / L)는 서보 명령값과 실제 바퀴각이 달라서(유격, 링크 오차) 정확하지 않았습니다.
- 자이로 z 각속도 적분은 천천히 드리프트하지만 튀지 않아서 이걸 썼고, 남는 드리프트는 AMCL이 보정하게 했습니다.
- 비교에 쓴 로거: `src/tools/` (mag_yaw_logger, yaw_rate_logger, imu_log 등)

| 정지 상태 자이로 yaw (300s) | 선형 드리프트 보정 후 |
|---|---|
| ![](docs/img/imu_yaw_raw.png) | ![](docs/img/imu_yaw_drift_comp.png) |

**2. EKF 제거**
- `robot_localization` EKF로 엔코더 odom과 IMU를 융합하려 했습니다.
- IMU orientation을 못 쓰게 되면서 EKF 입력이 사실상 엔코더 odom 하나가 됐습니다.
- 그 상태에서도 Jetson Nano에서 30Hz를 못 맞추는 경고가 났고, odom 노드와 EKF가 같은 tf(odom→base_footprint)를 내서 충돌했습니다.
- 그래서 EKF를 빼고 odom 노드 안에서 엔코더 거리와 자이로 각속도를 직접 합쳤습니다. 한 바퀴 주행 후 오차는 약 5cm, 3° 수준이었습니다.

**3. 조향 중립 오프셋**
- 조향 0을 줘도 차가 오른쪽으로 휘어서, 직진 테스트로 중립값을 -9°로 찾아 보정했습니다.
- 보정 전에는 직진 명령이 곡선 주행이 되어 SLAM 맵 품질도 떨어졌습니다.

**4. LiDAR: RPLidar A1M8 ↔ YDLIDAR**
- 중간에 RPLidar 스캔 시작 에러로 YDLIDAR(설정 사거리 5m)로 바꿨다가, 최종은 RPLidar A1M8(12m)로 돌아왔습니다.
- slam_toolbox: 해상도 0.03m, 스캔 매칭 + loop closure, Ceres solver (`config/slam.yaml`)

**5. Nav2 대신 Stanley 직접 구현**
- Nav2(SmacPlannerHybrid DUBIN + Regulated Pure Pursuit)를 먼저 썼습니다.
- `cmd_vel`이 0으로 끊기거나 recovery spin(제자리 회전)이 나왔는데, Ackermann 차량은 제자리 회전이 안 됩니다.
- 그래서 AMCL 위치(map→base_footprint)를 직접 읽어 Stanley로 조향을 계산하고 CAN으로 바로 보내는 노드를 작성했습니다.

**6. Jetson ↔ TC275: UART → CAN**
- 6월 초까지는 UART로 목표 속도와 조향각을 보냈고, 이후 CAN(0x200 명령, 0x210 엔코더)으로 바꿨습니다.

![amcl](docs/img/amcl_waypoints_rviz.png)

## 결과 (웨이포인트 주행 횡오차)

| 구간 | 80 rpm | 150 rpm |
|---|---|---|
| 직선 약 5m | RMSE 0.176m / 최대 0.326m | RMSE 0.064m / 최대 0.123m |
| S자 곡선 | RMSE 0.425m / 최대 0.926m | RMSE 0.482m / 최대 0.862m |

| | |
|---|---|
| ![](docs/img/straight_150rpm.png) | ![](docs/img/curve_80rpm.png) |

## 실행 순서

```bash
# Docker 컨테이너 안에서
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
./scripts/start_car.sh      # tmux 세션 "car"로 전체 실행
```

맵을 새로 만들 때:

```bash
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=config/slam.yaml use_sim_time:=false
```

외부 드라이버(레포에 미포함): [rplidar_ros](https://github.com/Slamtec/rplidar_ros), handsfree_ros2_imu, robot_localization, nav2_bringup, slam_toolbox

## 한계

- 신호등 정지, 3초 정지 구간을 웨이포인트 번호(79–81, 231–233)로 하드코딩했습니다.
- `waypoint_stanley_test.py`의 `destroy_node`가 클래스 밖에 정의돼 있어서, 종료 시 로그 파일과 CAN 버스가 정리되지 않습니다.
- AMCL motion model이 `DifferentialMotionModel`로 되어 있습니다(Ackermann 전용 모델 아님).
- 초기 위치는 `set_initial_pose.py`에 좌표를 고정해 두었습니다.
- 곡선 구간 오차가 직선보다 큽니다(최대 약 0.9m).
- TC275 펌웨어(CAN 버전)는 이 레포에 포함하지 않았습니다.
