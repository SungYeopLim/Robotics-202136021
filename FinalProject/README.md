# 최종 프로젝트: 로봇 자율주행 (고수준 판단 및 저수준 제어)

## 최종 프로젝트 개요

Gazebo 시뮬레이션에서 완성한 자율주행 파이프라인(SLAM, AMCL, Nav2, Behavior Tree)을 ESP32 기반 PCB 로봇에 연결했다. 시뮬레이션에서 Gazebo가 대신 만들어 주던 `/scan`, `/odom`, TF를 실제 로봇에서는 LiDAR와 엔코더로 직접 계산해 발행하고, Nav2가 낸 `/cmd_vel`을 ESP32가 받아 모터를 구동한다.

- 고수준 (PC, ROS2 Jazzy): 지도 작성, 위치 추정, 경로 계획, 행동 결정
- 저수준 (ESP32, FreeRTOS): LiDAR 수신, 엔코더 카운트와 Odometry 계산, 모터 PWM
- 연결: micro-ROS (Wi-Fi UDP, Agent 포트 8888)

이 문서는 프로젝트 #1(5장), 탈출 주행(6장), narrow_world 자율주행(7장), Behavior Tree(8장), 하드웨어 자율주행(9~10장) 순서로 정리한다.

---

## 1. 폴더 구조

```text
FinalProject/
├── docs/
│   ├── images/                     # 알고리즘, FSM, BT, 파이프라인, 결과 캡처
│   ├── videos/                     # 시연 영상
│   └── *.pdf                       # 발표 자료
├── robot_navigation/
│   ├── colcon_ws/
│   │   ├── behavior_trees/nav_to.xml
│   │   ├── map/                    # custom_map, narrow_map (.pgm, .yaml)
│   │   ├── rviz/final_config.rviz
│   │   └── src/final_project/      # 최종 ROS2 패키지
│   ├── firmware/esp32/             # ESP-IDF + micro-ROS 펌웨어
│   └── scripts/                    # arduino-ide, groot2, idfsh
└── README.md
```

### 1.1 final_project 패키지

```text
final_project/
├── config/nav2_params.yaml                    # PCB 로봇용 Nav2, AMCL, slam_toolbox 파라미터
├── final_project/odom_dynamic_tf.py           # /odom → TF (odom → base_footprint)
├── launch/
│   ├── full_navigation.launch.py              # 한 번에 전부 실행
│   ├── nav_bringup_final.launch.py            # Nav2 bringup (AMCL 또는 SLAM)
│   └── pcb_robot_state_publisher.launch.py    # URDF 정적 TF
├── urdf/pcb_robot.urdf
├── worlds/                                    # 보관용 (setup.py에 포함하지 않음)
├── resource/, test/
├── package.xml, setup.cfg, setup.py
```

---

## 2. 필수 의존성

| 구분 | 내용 |
| --- | --- |
| 운영체제 | Ubuntu 24.04 |
| ROS2 | Jazzy (`nav2_bringup`, `slam_toolbox`, `robot_state_publisher`, `tf2_ros`, `rviz2`, `teleop_twist_keyboard`) |
| micro-ROS | `micro_ros_agent` (`~/robot_navigation/colcon_ws`에서 빌드, 3.2 참고) |
| MCU 개발 환경 | ESP-IDF v5.5.5, `micro-ros/micro_ros_espidf_component` 24.0.0 |
| 하드웨어 | ESP32 PCB 로봇 (DC 모터 4개, 엔코더, 2D LiDAR 230400 baud) |
| 시뮬레이션 | Gazebo (`turtlebot3_gazebo`), Groot2 |

설치되어 있지 않은 패키지는 다음으로 설치한다.

```bash
sudo apt update
sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
    ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros ros-jazzy-teleop-twist-keyboard
```

---

## 3. 실행 방법

### 3.1 파일 배치

`full_navigation.launch.py`는 BT, 지도, RViz 설정을 아래 고정 경로에서 읽는다. `git clone` 후 그대로 복사한다.

| 파일 | 코드에서 읽는 위치 |
| --- | --- |
| `nav_to.xml` | `~/robot_navigation/colcon_ws/behavior_trees/nav_to.xml` |
| `final_map.yaml` | `~/robot_navigation/colcon_ws/map/final_map.yaml` |
| `final_config.rviz` | `~/robot_navigation/colcon_ws/rviz/final_config.rviz` |

`final_map.yaml`은 레포에 없고, 3.4 맵핑에서 저장한 파일을 읽는다. 다른 지도를 쓰려면 `map:=` 인자로 yaml 경로를 넘긴다.

```bash
cd ~
git clone https://github.com/SungYeopLim/Robotics-202136021.git
FP=~/Robotics-202136021/FinalProject/robot_navigation

mkdir -p ~/robot_navigation/colcon_ws/{src,behavior_trees,map,rviz}
cp -r $FP/colcon_ws/src/final_project ~/robot_navigation/colcon_ws/src/
cp $FP/colcon_ws/behavior_trees/nav_to.xml ~/robot_navigation/colcon_ws/behavior_trees/
cp $FP/colcon_ws/map/* ~/robot_navigation/colcon_ws/map/
cp $FP/colcon_ws/rviz/final_config.rviz ~/robot_navigation/colcon_ws/rviz/
```

### 3.2 ROS2 패키지 빌드

```bash
cd ~/robot_navigation/colcon_ws
colcon build --symlink-install --packages-select final_project
source install/setup.bash
```

micro-ROS Agent가 없으면 처음 한 번 빌드한다.

```bash
cd ~/robot_navigation/colcon_ws
rosdep update
git clone -b jazzy --depth 1 https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --packages-select micro_ros_setup
source install/setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/setup.bash
```

### 3.3 펌웨어 빌드와 업로드

```bash
mkdir -p ~/robot_navigation/firmware
cp -r $FP/firmware/esp32 ~/robot_navigation/firmware/

idfsh
cd ~/robot_navigation/firmware/esp32
idf.py menuconfig      # micro-ROS Settings: Wi-Fi SSID, Password, Agent IP (PC의 hostname -I)
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

`sdkconfig`에는 수업에서 쓴 설정(ESP32, Wi-Fi(WLAN) 연결, Agent 포트 8888)이 들어 있고, Wi-Fi 비밀번호만 지워 두었다. `menuconfig`에서 Wi-Fi SSID, Password, Agent IP를 자기 환경에 맞게 넣는다.

시리얼 모니터에 Wi-Fi 연결 로그(`wifi_station_netif: connected to ap`)가 나오면 정상이다. `Robot MCU Initialized`는 Agent에 연결된 뒤에 나오므로, 3.4나 3.5에서 launch를 실행하고 리셋 버튼을 누르면 확인할 수 있다. 펌웨어의 `ROS_DOMAIN_ID`는 11이므로 PC도 `export ROS_DOMAIN_ID=11`이어야 한다.

### 3.4 맵핑

```bash
ros2 launch final_project full_navigation.launch.py slam:=True
```

실행 후 ESP32의 리셋 버튼을 누르고, 시리얼 모니터에 `Robot MCU Initialized`가 나오는지 확인한다. 다른 터미널에서 키보드로 로봇을 움직여 지도를 만들고 저장한다.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/final_map
```

### 3.5 자율주행

```bash
ros2 launch final_project full_navigation.launch.py
```

실행 후 ESP32 리셋 버튼을 누르고, RViz에서 `2D Pose Estimate`로 초기 위치를 준 뒤 `Nav2 Goal`로 목표를 준다.

`full_navigation.launch.py` 하나가 다음을 모두 실행한다.

| 순서 | 실행 대상 | 역할 |
| --- | --- | --- |
| 1 | `micro_ros_agent udp4 --port 8888` | ESP32와 ROS2 연결 |
| 2 | `pcb_robot_state_publisher.launch.py` | URDF 정적 TF |
| 3 | `odom_dynamic_tf` | `/odom` → 동적 TF |
| 4 | `nav_bringup_final.launch.py` | Nav2 + AMCL (`slam:=True`면 slam_toolbox) |
| 5 | `rviz2 -d ~/robot_navigation/colcon_ws/rviz/final_config.rviz` | 시각화 |

---

## 4. 이론적 배경

### 4.1 High-Level과 Low-Level의 분리

| 구분 | 하드웨어 | 맡는 일 | 필요한 것 |
| --- | --- | --- | --- |
| High-Level | PC (Linux, ROS2) | SLAM, Localization, 경로 계획, BT | 많은 연산량과 메모리 |
| Low-Level | ESP32 (FreeRTOS) | LiDAR 수신, 엔코더, 모터 PWM | 짧고 일정한 제어 주기 |

Linux는 여러 프로세스가 동시에 돌아 제어 주기가 흔들릴 수 있다. 그래서 일정한 주기가 필요한 엔코더 적분은 MCU의 RTOS Task가 20 ms마다 처리하고, 모터는 MCU가 `/cmd_vel`을 받을 때마다 PWM으로 바꿔 구동한다. 계산이 큰 판단은 PC에서 처리한다. 엔코더 속도를 되먹임하는 PID 제어는 넣지 않았다(11장).

### 4.2 차동 구동 Wheel Odometry

로봇은 핸들 없이 좌우 바퀴 속도 차이로 방향을 바꾼다. 일정 주기 `dt`마다 좌우 바퀴가 굴러간 거리로 로봇 위치를 누적한다.

| 식 | 의미 |
| --- | --- |
| `d = Δcount × 2πR / COUNT_PER_REV` | 바퀴 하나가 굴러간 거리 (R = 0.0325 m, COUNT_PER_REV = 2083 × 4) |
| `Δs = (d_R + d_L) / 2` | 로봇 중심의 이동 거리 |
| `Δθ = (d_R − d_L) / L` | 로봇의 회전 각도 (L = 0.145 m) |
| `x += Δs·cos(θ + Δθ/2)`, `y += Δs·sin(θ + Δθ/2)`, `θ += Δθ` | 이동 중 평균 방향으로 위치 누적 |
| `v = Δs / dt`, `ω = Δθ / dt` | 선속도, 각속도 |

엔코더는 A/B상의 상승·하강 edge를 모두 세는 4체배(4x Quadrature Decoding)라서, 1회전 count는 PPR의 4배다. 그래서 강의 식 `d = C / PPR × 2πR`의 `PPR` 자리에 `COUNT_PER_REV`(= PPR × 4)를 쓴다.

강의 자료는 한 구간을 원호로 보고 `R_c = Δs / Δθ`, `x = R_c·sin Δθ`, `y = R_c·(1 − cos Δθ)`로 이동량을 구한다. 이 원호의 출발점에서 도착점을 향하는 방향은 정확히 `θ + Δθ/2`이고, 거리는 `2R_c·sin(Δθ/2)`이다. 코드는 방향은 그대로 쓰고 거리만 호 길이 `Δs`로 근사했다. 20 ms 동안의 `Δθ`는 매우 작아 두 거리의 차이가 `Δθ²/24` 정도(1 rad/s로 회전할 때 약 0.002 %)이고, 직진할 때(`Δθ = 0`) `R_c`를 구하려고 0으로 나누는 문제가 없다.

### 4.3 TF 트리

```text
map ──(AMCL 또는 slam_toolbox)──> odom ──(odom_dynamic_tf)──> base_footprint ──(URDF)──> base_link ──(URDF)──> base_scan
```

| TF | 누가 발행하는가 | 시뮬레이션에서는 |
| --- | --- | --- |
| `map → odom` | AMCL (자율주행), slam_toolbox (맵핑) | 같음 |
| `odom → base_footprint` | `odom_dynamic_tf` (ESP32의 `/odom`을 변환) | Gazebo diff drive 플러그인 |
| `base_footprint → base_link → base_scan` | `robot_state_publisher` (`pcb_robot.urdf`) | turtlebot3 URDF |

### 4.4 LiDAR와 LaserScan

LiDAR는 47바이트 패킷마다 측정점 12개를 보낸다. LiDAR 자체 각도는 뒤가 0°이고 시계 방향(앞 180°, 오른쪽 270°, 왼쪽 90°)이다. ROS의 `LaserScan`은 로봇 앞이 0°이고 반시계 방향이므로, ROS 각도 `i`의 거리는 LiDAR 각도 `(180 − i) mod 360`에서 가져온다.

측정에 실패한 각도는 0으로 보낸다. 0은 `range_min`(0.02 m)보다 작은 값이라 무효값으로 처리된다. 시뮬레이션의 TurtleBot3는 측정 범위 밖을 `inf`로 보낸다.

### 4.5 시간 동기화

ESP32 시계는 부팅 시점부터 시간을 세므로 PC 시각과 다르다. TF, AMCL, Costmap은 메시지의 `stamp`로 데이터를 맞추기 때문에, 펌웨어는 시작할 때 `rmw_uros_sync_session()`으로 Agent(PC)와 시각을 맞추고 `rmw_uros_epoch_nanos()`로 `/scan`, `/odom`의 `stamp`를 찍는다. 동기화는 시작할 때 한 번만 하고, 실패해도 멈추지 않고 진행한다. 이때는 `stamp`가 PC 시각과 어긋나 TF 오류가 나므로, Agent가 실행된 상태에서 ESP32를 다시 리셋한다.

### 4.6 RTOS Task

FreeRTOS는 MCU 하나에서 여러 Task를 번갈아 실행한다. ESP-IDF에서는 `xTaskCreate(실행할 함수, 이름, 스택 크기, 인자, 우선순위, handle)`로 Task를 만든다.

| 개념 | 내용 | 이 펌웨어에서 |
| --- | --- | --- |
| 우선순위 | 숫자가 클수록 높다. 실행할 수 있는 Task 중 가장 높은 Task가 먼저 돌고, 더 높은 Task가 깨어나면 낮은 Task는 멈추고 자리를 내준다 | `odom_task` 6, `lidar_task` 5, `micro_ros_task` 5 |
| 대기 (Block) | 시간이나 UART 데이터를 기다리는 동안 Task는 CPU를 쓰지 않고, 그 사이 다른 Task가 돈다 | `vTaskDelayUntil`, `vTaskDelay`, `uart_read_bytes` |
| `vTaskDelay`와 `vTaskDelayUntil` | `vTaskDelay`는 호출한 때부터 정해진 시간을 쉬어 실행 시간만큼 주기가 밀린다. `vTaskDelayUntil`은 이전 예정 시각을 기준으로 깨어나 주기가 일정하다 | `odom_task`는 `vTaskDelayUntil`, `micro_ros_task`는 `vTaskDelay` |
| Interrupt (ISR) | 핀 신호가 바뀌는 순간 실행 중인 Task를 잠시 멈추고 실행되는 함수. 짧게 끝내야 한다 | `encoder_isr`은 count만 바꾸고 계산은 `odom_task`에 넘긴다 |
| Critical section | `portENTER_CRITICAL`과 `portEXIT_CRITICAL` 사이에는 같은 `portMUX`를 쓰는 다른 Task나 ISR이 끼어들지 못한다 | encoder count, `shared_odom`, `shared_scan` 보호 |

### 4.7 micro-ROS

micro-ROS는 메모리가 작은 MCU에서 ROS2 노드를 실행하게 해 준다. MCU(Client)는 DDS를 직접 돌리지 않고 가벼운 XRCE-DDS로 PC의 micro-ROS Agent와 통신하고, Agent가 이를 ROS2 토픽으로 바꿔 다른 노드와 이어 준다. 그래서 PC에서는 ESP32의 `/scan`, `/odom`이 일반 ROS2 토픽처럼 보인다.

| 구분 | Serial (UART) | Wi-Fi (UDP) |
| --- | --- | --- |
| 연결 | USB 케이블, `/dev/ttyUSB0`, 115200 baud | 같은 네트워크의 Agent IP, 포트 8888 |
| 펌웨어 설정 | custom transport (`esp32_serial_transport.c`) | menuconfig의 WLAN interface, SSID, Password, Agent IP |
| Agent 실행 | `micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200` | `micro_ros_agent udp4 --port 8888` |

로봇이 케이블 없이 움직여야 하므로 최종 펌웨어는 Wi-Fi(UDP)를 쓴다. `ROS_DOMAIN_ID`는 Agent가 아니라 펌웨어(`rcl_init_options_set_domain_id`)에서 정한다.

---

## 5. 프로젝트 #1: 저수준 장애물 회피 주행

![프로젝트 #1 알고리즘](./docs/images/project1.png)

- 상태 두 개(FORWARD, TURN)를 쓰는 State Machine이다.
- 앞(150°~210°), 왼쪽(60°~120°), 오른쪽(240°~300°) 구간의 최솟값으로 거리를 판단한다.
- 앞 거리가 `STOP_DISTANCE`(250 mm)보다 가까우면 멈추고, 좌우 중 넓은 쪽을 회전 방향으로 한 번만 정한다.
- 회전 중에는 방향을 다시 정하지 않고, 앞 거리가 `CLEAR_DISTANCE`(400 mm)보다 멀어지면 다시 직진한다. 두 기준을 다르게 두어 기준 근처에서 멈춤과 직진이 번갈아 일어나지 않게 했다.

시연 영상: [project1.mp4](./docs/videos/project1.mp4)

---

## 6. 탈출 기제를 포함한 장애물 회피 주행 (`3_lidar`)

### 6.1 FSM

![탈출 주행 FSM](./docs/images/fsm_corner_escape.png)

| Transition | 조건 | 동작 |
| --- | --- | --- |
| MOVE → MOVE | 앞 ±30° 최솟값 > 0.25 m | 0.2 m/s 직진, `turn_dir = 0` (방향 고정 해제) |
| MOVE → TURN | 앞 ±30° 최솟값 ≤ 0.25 m | `turn_dir`이 0이면 앞 왼쪽(0~30°)과 앞 오른쪽(330~359°)의 평균 거리 중 넓은 쪽으로 정함. `target_yaw = yaw + turn_dir × 30°` |
| TURN → TURN | `\|target_yaw − yaw\|` > 0.05 rad | `angular.z = 0.5 × 각도 오차` (P 제어) |
| TURN → MOVE | `\|target_yaw − yaw\|` ≤ 0.05 rad | 30° 회전 완료 |

### 6.2 코드 리뷰 ([`corner_escape_oa.py`](../261128/3_lidar/3_lidar/corner_escape_oa.py))

기존 [`simple_yaw_oa.py`](../261128/3_lidar/3_lidar/simple_yaw_oa.py)는 막힐 때마다 앞 왼쪽과 앞 오른쪽의 평균 거리를 다시 비교했다. 90°나 120° 코너에서는 왼쪽으로 30° 돌면 오른쪽이 넓어지고, 오른쪽으로 돌면 다시 왼쪽이 넓어져 제자리에서 좌우를 반복한다(Local minima).

`corner_escape_oa.py`는 `self.turn_dir` 하나를 추가해 이 문제를 막는다.

| 코드 | 역할 |
| --- | --- |
| `self.turn_dir = 0` (생성자) | 0이면 방향 미정, 1 왼쪽, −1 오른쪽 |
| `self.turn_dir = 0` (직진할 때) | 앞이 열려 직진하면 고정 해제 |
| `if self.turn_dir == 0:` | 직진 후 처음 막혔을 때만 넓은 쪽으로 방향을 정함 |

방향이 정해지면 앞이 열릴 때까지 같은 방향으로 30°씩 계속 돌기 때문에, 코너에서도 한쪽으로 돌아 빠져나온다. 회전 각도는 `/odom`의 yaw로 확인하고, `normalize_angle()`로 각도 차이를 −π ~ π로 맞춰 ±180° 경계에서 반대로 도는 문제를 막는다.

### 6.3 `custom_world.world` 맵핑

`corner_escape_oa`로 로봇이 스스로 돌아다니는 동안 slam_toolbox로 지도를 만들고 `custom_map`으로 저장한다. `custom_slam.launch.py` 하나가 custom_world, slam_toolbox, RViz, `corner_escape_oa`를 함께 실행한다.

```bash
ros2 launch 8_custom_config custom_slam.launch.py
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/custom_map
```

![custom_world 맵핑 결과](./docs/images/custom_world.png)

저장한 지도에는 바깥 벽, 가운데 막대, 원형 기둥이 모두 담겼다. 8장 Behavior Tree 실습에서도 이 지도(`custom_map.yaml`)를 쓴다.

시연 영상: [obstacle_avoider_mapping.mp4](./docs/videos/obstacle_avoider_mapping.mp4)

---

## 7. `narrow_world.world` 동서남북 방 자율주행

### 7.1 문제

방향은 `narrow_world.world`의 모델 이름을 따른다(`wall_n`: +x, `wall_s`: −x, `wall_w`: +y, `wall_e`: −y). 지도 그림에서는 +x가 오른쪽이므로 오른쪽 통로가 북쪽이다. `narrow_map`에는 벽만 있고, 통로 안 장애물은 주행 중 LiDAR가 보고 Costmap의 obstacle layer가 채운다.

| 방향 | 통로 폭 (`narrow_map`) | 통로 안 장애물 (지도에는 없음) | 가장 좁은 곳에서 중심부터 양옆까지 |
| --- | --- | --- | --- |
| 북 (+x) | 약 0.65 m | 상자 2개 (`obs_n`), 사이 틈 0.31 m | 약 0.155 m (상자 사이) |
| 남 (−x) | 약 0.90 m | 없음 | 약 0.45 m |
| 서 (+y) | 약 1.45 m | 기둥 1개 (`obs_w`, 반지름 0.15 m) | 약 0.3 m (기둥 옆) |
| 동 (−y) | 약 1.20 m | 기둥 4개 지그재그 (`obs_e`, 반지름 0.28 m) | 약 0.44 m (기둥 옆) |

Costmap은 장애물에서 `robot_radius` 안쪽을 253(내접)으로 채우고, Planner는 이 칸을 지나가지 못한다. 그래서 `robot_radius`가 표의 마지막 칸보다 크면 그 방으로 가는 경로가 나오지 않는다. 기존 Global `robot_radius` 0.5 m로는 지도만으로도 북쪽과 남쪽 방이 막히고, 장애물이 보이면 서쪽과 동쪽도 막힌다. 네 방에 모두 가려면 `robot_radius`가 북쪽 상자 틈의 0.155 m보다 작아야 한다.

### 7.2 Costmap 튜닝

| 파라미터 | 기존 (Global / Local) | 변경 (Global / Local) |
| --- | --- | --- |
| `robot_radius` | 0.5 / 0.22 | 0.13 / 0.13 |
| `inflation_radius` | 0.7 / 0.70 | 0.35 / 0.25 |
| `cost_scaling_factor` | 3.0 / 3.0 | 3.0 / 5.0 |

- `robot_radius`: 같은 로봇이므로 Global과 Local을 같게 둔다. TurtleBot3 burger의 반지름(약 0.105 m)보다 크고 북쪽 상자 틈(0.155 m)보다 작은 0.13 m로 잡았다.
- Global과 Local은 inflation을 다르게 둔다.
  - Global Costmap은 지도 전체에서 경로를 찾는다. `inflation_radius`를 통로 절반보다 크게 두면 통로 전체에 비용이 깔리고, 비용이 가장 낮은 통로 중앙으로 경로가 난다. `cost_scaling_factor`를 3.0으로 작게 두어 벽에서 멀어져도 비용이 천천히 줄게 했다.
  - Local Costmap은 MPPI가 실제로 피할 장애물을 본다. `inflation_radius`를 0.25 m로 줄이고 `cost_scaling_factor`를 5.0으로 키워, 장애물에서 조금만 떨어져도 비용이 빨리 줄게 했다. 그래야 좁은 틈 안의 궤적이 모두 고비용이 되지 않아 MPPI가 지나갈 궤적을 찾는다.

### 7.3 MPPI 튜닝 (Critic 조합)

MPPI는 목표까지 거리에 따라 켜지는 Critic이 바뀐다(`threshold_to_consider`).

| 목표까지 거리 | 켜진 Critic | 주행 성격 |
| --- | --- | --- |
| 1.4 m 초과 | PathAlign, PathFollow, PathAngle, PreferForward, Cost, Constraint | Global Path를 따라 전진 |
| 0.5 ~ 1.4 m | PathFollow 꺼짐, Goal 켜짐 | 경로보다 목표점 쪽으로 접근 |
| 0.5 m 이하 | PathAlign, PathAngle, PreferForward 꺼짐, GoalAngle 켜짐 | 목표 위치에서 방향 맞추기 |

기본 가중치만 보면 Global Path를 따르게 하는 PathAlign(14)이 Costmap 비용을 보는 Cost(3.81)의 약 네 배라서, 장애물에 가까워지더라도 Global Path를 따르는 궤적이 뽑히기 쉽다. 아래는 구간별로 확인할 현상과 관련된 Critic 조합이다.

| 구간 | 확인할 현상 | 관련 Critic 조합 |
| --- | --- | --- |
| 동쪽 지그재그 기둥 | 기둥 가장자리를 스치며 지나감 | PathAlign(14)·PathFollow(5)에 비해 Cost(3.81)가 낮음 |
| 북쪽 상자 틈 | 틈 앞에서 멈칫하거나 후진 | 틈 안 궤적이 모두 높은 Cost를 받아, 경로를 따르게 하는 Critic과 맞섬 |
| 중앙 방 출입구 | 크게 돌거나 좌우로 흔들림 | PathAngle(2)이 낮고 PathAlign이 멀리 봄(`offset_from_furthest` 20) |

Critic 가중치는 기본값 그대로 두었다. 7.2의 Costmap 튜닝만으로 네 방향 통로에 모두 경로가 나왔다.

### 7.4 실행

`narrow_world.world`를 `6_gazebo/worlds/`에 복사하고, `9_navigation/launch/my_nav_world.launch.py`에서 월드 파일 이름을 `narrow_world.world`로 바꿔 다시 빌드한다. 기본 출발 위치(−2.0, −0.5)는 남쪽 통로 벽과 겹치므로 (0, 0)에서 출발한다.

```bash
ros2 launch 9_navigation my_nav_world.launch.py x_pose:=0.0 y_pose:=0.0
ros2 launch 10_costmap nav_bringup_costmap.launch.py use_sim_time:=True map:=$HOME/robot_navigation/colcon_ws/map/narrow_map.yaml
rviz2 -d ~/robot_navigation/colcon_ws/rviz/final_config.rviz
```

Critic 가중치는 실행 중에 바꿔 볼 수 있다.

```bash
ros2 param set /controller_server FollowPath.CostCritic.cost_weight 5.0
```

![좁은 통로 통과](./docs/images/costmap_and_mppi.png)

좁은 통로 안에서도 Global Path가 끊기지 않고, MPPI가 통로 중앙을 따라 지나가는 궤적을 찾는다.

---

## 8. 프로젝트 #2: Behavior Tree

![수정한 Behavior Tree](./docs/images/project2.png)

### 8.1 원본의 문제

원본 `navigate_to_pose_w_replanning_and_recovery.xml`의 Recovery는 `WouldAPlannerRecoveryHelp`, `WouldAControllerRecoveryHelp`가 통과할 때만 실행된다. Initial Pose를 벽 위에 주면 Planner는 시작점이 장애물 안에 있다는 오류 코드(205)를 내는데, 이 코드는 두 조건이 검사하는 목록에 없다. 그래서 Recovery 없이 바로 주행이 실패한다.

### 8.2 수정한 Recovery

```text
ReactiveFallback (RecoveryFallback)
├── GoalUpdated                          새 Goal이 오면 즉시 Recovery 중단
└── Fallback (RecoveryBySituation)
    ├── Sequence (LocalizationRecovery)  위치 추정 실패
    │   ├── AreErrorCodesPresent 203;205
    │   ├── ReinitializeGlobalLocalization
    │   ├── Spin 6.28 rad (한 바퀴)
    │   └── ClearEntireCostmap (Global, Local)
    └── Sequence (ObstacleRecovery)      경로 위 장애물
        ├── WouldAControllerRecoveryHelp 또는 WouldAPlannerRecoveryHelp
        └── RoundRobin
            ├── BackUp 0.30 m
            ├── ClearEntireCostmap (Local, Global)
            ├── Wait 5 s
            └── ReinitializeGlobalLocalization + Spin 6.28 rad
```

- 위치 추정 실패: 파티클을 지도 전체에 다시 뿌리고, 한 바퀴 돌며 LiDAR를 지도와 맞춰 수렴시킨 뒤, 틀린 위치에서 그려진 Costmap을 비운다.
- 장애물: 장애물에 붙어 있으면 MPPI가 돌아 나갈 공간이 없으므로 먼저 물러난다. 세 가지 대응을 해도 안 되면 위치가 틀렸다고 보고 위치를 다시 잡는다.
- `Spin`의 `time_allowance`는 한 바퀴(최대 1.0 rad/s로 6.3초 이상)를 고려해 15초로 늘렸다.

### 8.3 실행

수정한 `nav_to.xml`을 `11_bt/behavior_trees/edit/`에 넣는다. `11_bt/config/nav2_params.yaml`의 BT 경로는 `$HOME` 대신 `$(env HOME)`으로 적는다. 파라미터 파일 안의 `$HOME`은 실제 경로로 바뀌지 않고, launch의 `$(env HOME)` 치환만 적용되기 때문이다.

```bash
ros2 launch 9_navigation my_nav_world.launch.py
rviz2 -d ~/robot_navigation/colcon_ws/rviz/final_config.rviz
ros2 launch 11_bt nav_bringup_bt.launch.py map:=$HOME/robot_navigation/colcon_ws/map/custom_map.yaml use_sim_time:=true autostart:=true
```

- 위치 추정 실패: RViz의 `2D Pose Estimate`로 로봇 위치를 벽 위에 준 뒤 `Nav2 Goal`을 준다.
- 장애물 위 Goal: RViz의 `Nav2 Goal`을 장애물 위에 준다.

### 8.4 결과

- 위치 추정 실패: Initial Pose를 벽 위에 주고 Goal을 주자 LocalizationRecovery가 실행되었다. 파티클이 지도 전체로 퍼진 뒤(공분산 타원이 커짐) 로봇이 제자리에서 회전하며 위치를 다시 잡는다.
- 장애물 위 Goal: Goal을 장애물 위에 주어 도착할 수 없는 상황을 만들었다. Recovery가 실행되어 파티클이 다시 퍼지고 로봇이 제자리에서 회전했지만, Goal이 장애물 안에 있어 도착하지 못했다.

시연 영상: [project2_localization_recovery.mp4](./docs/videos/project2_localization_recovery.mp4), [project2_obstacle_recovery.mp4](./docs/videos/project2_obstacle_recovery.mp4)

---

## 9. 하드웨어 자율주행: ROS2-MCU 파이프라인

![ROS2-MCU 파이프라인](./docs/images/pipeline.png)

### 9.1 데이터별 계산 위치

| 데이터 | 시뮬레이션 | 실제 로봇 | 주기 |
| --- | --- | --- | --- |
| LiDAR `/scan` | Gazebo 센서 | ESP32 `lidar_task`가 UART 패킷을 360° 배열로 만들고 `micro_ros_task`가 발행 | LiDAR 한 바퀴마다 (약 10 Hz) |
| Encoder | Gazebo diff drive 플러그인이 바퀴 회전각으로 계산 | ESP32 GPIO interrupt (`encoder_isr`) | edge마다 |
| Odometry `/odom` | Gazebo 플러그인 | ESP32 `odom_task`가 계산, `micro_ros_task`가 발행 | 계산 50 Hz, 발행 20 Hz |
| TF `odom → base_footprint` | Gazebo 플러그인 | PC `odom_dynamic_tf` | `/odom`과 같음 |
| TF `base_footprint → base_scan` | turtlebot3 URDF | PC `robot_state_publisher` (`pcb_robot.urdf`) | 정적 |
| Localization `map → odom` | AMCL | AMCL (지도는 실제 로봇으로 맵핑) | TF는 `/scan`마다 다시 발행, 위치 보정은 0.25 m 또는 0.2 rad 이동마다 (`update_min_d`, `update_min_a`) |
| 모터 | Gazebo 플러그인 | ESP32가 `/cmd_vel`을 받아 좌우 PWM | `/cmd_vel` 수신마다, 1초 끊기면 정지 |

주기를 정한 이유:
- `/odom` 발행 20 Hz는 Nav2 `controller_frequency`(20 Hz)와 같다. 컨트롤러가 한 번 계산할 때마다 새 위치를 받을 수 있으면 충분하고, 더 자주 보내면 Wi-Fi 부담만 커진다.
- 위치 계산은 50 Hz로 발행보다 자주 한다. 한 번에 누적하는 구간이 짧을수록 4.2의 근사 오차가 작고, 속도도 최근 20 ms의 값이 된다.
- `/scan`은 LiDAR가 한 바퀴를 다 돌아야 360° 거리값이 모이므로 한 바퀴마다 보낸다.

### 9.2 `main.cpp` RTOS Task

| Task | 우선순위 | 주기 | 하는 일 | 공유 데이터 |
| --- | --- | --- | --- | --- |
| `encoder_isr` (interrupt) | - | A/B상 edge마다 | transition table로 count ±1 | `left_encoder`, `right_encoder` (`encoder_mux`) |
| `odom_task` | 6 | 20 ms (`vTaskDelayUntil`) | count 변화량으로 x, y, θ, v, ω 계산 | 쓰기: `shared_odom` (`odom_mux`) |
| `lidar_task` | 5 | 패킷마다 (UART 대기 중 block) | 패킷 해석, 한 바퀴마다 ROS 각도 순서로 저장 | 쓰기: `shared_scan`, `scan_ready` (`scan_mux`) |
| `micro_ros_task` | 5 | 루프 약 20 ms | `/cmd_vel` 구독→PWM, `/odom` 50 ms timer 발행, `/scan` 준비되면 발행, 1초 timeout 정지 | 읽기: `shared_odom`, `shared_scan` |

설계 이유:
- `odom_task`의 우선순위가 가장 높다. 위치는 엔코더 count로 직접 누적하므로 주기와 상관없지만, 속도는 `dt`를 20 ms로 고정해 `v = Δs / dt`로 계산한다. 주기가 밀리면 실제로 흐른 시간과 `dt`가 달라져 `/odom`의 속도가 틀어진다. `vTaskDelayUntil`은 깨어난 시각 기준이 아니라 이전 예정 시각 기준으로 다음 시각을 잡아 주기가 밀리지 않는다.
- `lidar_task`는 따로 둔다. LiDAR는 230400 baud로 쉬지 않고 데이터를 보내므로, ROS 발행을 기다리느라 UART를 늦게 읽으면 버퍼가 넘친다. UART를 기다리는 동안은 block되어 다른 Task가 실행된다.
- ROS 함수(`rcl_publish` 등)는 `micro_ros_task` 하나에서만 부른다. 다른 Task는 계산 결과를 공유 변수에 넣기만 한다.
- 공유 변수는 `portENTER_CRITICAL`로 보호한다. 예를 들어 `micro_ros_task`가 `shared_odom`을 읽는 도중 `odom_task`가 값을 바꾸면 x는 새 값, θ는 이전 값처럼 섞일 수 있다.

### 9.3 그 밖의 파일

| 파일 | 내용 |
| --- | --- |
| `odom_dynamic_tf.py` | `/odom`을 구독해 같은 `stamp`, 위치, 방향으로 `odom → base_footprint` TF를 발행 |
| `pcb_robot_state_publisher.launch.py` | `pcb_robot.urdf`를 읽어 `robot_state_publisher` 실행. 바퀴 joint가 모두 fixed라 `joint_state_publisher`가 필요 없음 |
| `nav_bringup_final.launch.py` | Nav2 bringup. BT 경로를 `~/robot_navigation/colcon_ws/behavior_trees/nav_to.xml` 절대경로로 바꿔 모든 하위 launch에 넘김 |
| `nav2_params.yaml` | 아래 표 참고 |
| `main/CMakeLists.txt` | 빌드할 소스는 `main.cpp` 하나. `REQUIRES`로 `esp_driver_uart`(LiDAR), `esp_driver_gpio`(엔코더), `esp_driver_ledc`(모터 PWM), `esp_timer`(명령 timeout)를 연결 |
| `esp32_serial_transport.c`, `.h` | USB(UART)로 Agent와 통신할 때 쓰는 custom transport. Wi-Fi(UDP)로 바꾼 뒤에는 `main/CMakeLists.txt`에 넣지 않아 빌드되지 않는다 |
| `Kconfig.projbuild` | menuconfig에 micro-ROS Task의 스택 크기(16000 B)와 우선순위(5) 기본값을 추가 |
| `idf_component.yml`, `dependencies.lock` | micro-ROS component(`micro_ros_espidf_component` ^24.0.0) 의존성 선언과, 실제로 받은 버전(ESP-IDF 5.5.5, micro-ROS 24.0.0) 고정 |
| `sdkconfig` | menuconfig 설정 결과 (ESP32, Wi-Fi(WLAN), Agent 포트 8888). Wi-Fi 비밀번호는 지웠다 |

`nav2_params.yaml`에서 실제 로봇에 맞춰 바꾼 값:

| 항목 | 값 | 이유 |
| --- | --- | --- |
| `robot_radius` (Global / Local) | 0.15 / 0.15 | URDF 기준 바퀴까지 포함한 크기 약 0.23 m × 0.17 m, 중심에서 가장 먼 바퀴 모서리까지 약 0.14 m. 같은 로봇이므로 Global과 Local을 같게 둔다 |
| `inflation_radius` (Global / Local) | 0.35 / 0.25 | 작은 로봇, 좁은 실내 |
| `cost_scaling_factor` (Global / Local) | 3.0 / 5.0 | 7.2와 같은 이유. Global은 경로를 통로 중앙으로, Local은 장애물에서 조금만 떨어져도 비용이 빨리 줄게 |
| MPPI `vx_max`, `vx_min`, `wz_max` | 0.25, −0.15, 1.0 | 펌웨어 `MAX_LINEAR` 0.30, `MAX_ANGULAR` 1.00 안쪽 |
| `velocity_smoother` 최대 속도 | [0.25, 0, 1.0] | 위와 같음 |
| `transform_tolerance` (MPPI, behavior, collision monitor) | 0.3 | Wi-Fi 지연 |
| progress checker | 0.2 m / 15 s | 느리고 작은 로봇 |
| `slam_toolbox` | 맵핑 파라미터 추가 | `slam:=True`일 때 Nav2 `slam_launch.py`가 읽음 |

---

## 10. 최종 프로젝트 결과

실제 로봇 맵핑은 완료하지 못했다.

---

## 11. 기타 참고 사항

- 엔코더는 좌우 뒷바퀴(RL, RR) 두 개만 사용한다. 네 바퀴를 모두 쓰면 interrupt가 두 배로 늘어난다.
- 바퀴 네 개가 모두 고정된 skid steer 구조라 제자리 회전 시 바퀴가 미끄러진다. 그래서 실제 회전량과 엔코더 계산값이 다를 수 있다. 제자리에서 한 바퀴(360°) 돌린 뒤 `/odom`의 회전각과 비교해 `WHEEL_SEPARATION`을 보정한다(`0.145 × /odom 회전각 / 실제 회전각`). 현재 펌웨어 값은 보정 전 0.145 m이다.
- LiDAR 한 바퀴가 끝나면 거리 배열을 0으로 비운다. 비우지 않으면 측정에 실패한 각도에 이전 바퀴의 거리가 남아, 로봇이 돌 때 없는 장애물이 생긴다.
- 모터는 PWM이 작으면 돌지 않는 구간이 있어, 아주 느린 속도 명령에는 반응하지 않을 수 있다.
- 모터는 엔코더 속도를 되먹임하는 PID 제어 없이, `/cmd_vel`을 최대 속도(`MAX_LINEAR` 0.30 m/s, `MAX_ANGULAR` 1.00 rad/s)에 대한 비율로 PWM에 바로 바꾼다(개방 루프). 그래서 배터리 전압이나 바닥에 따라 실제 속도가 명령과 다를 수 있다.
- 엔코더 부호(`LEFT_ENCODER_SIGN`, `RIGHT_ENCODER_SIGN`)는 로봇을 앞으로 보냈을 때 `/odom`의 x가 늘어나는지로 확인한다. 현재 펌웨어 설정은 `LEFT_ENCODER_SIGN = 1`, `RIGHT_ENCODER_SIGN = -1`이다.
