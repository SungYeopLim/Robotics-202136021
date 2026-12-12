# 7·8일차 (261205 ~ 261206) Occupancy Grid Map, SLAM 사이클, 센서 융합, 설정 파일 관리, Nav2와 경로 계획, Behavior Tree

7일차에는 Occupancy Grid Map을 베이즈 정리로 계산하는 방법, 지도 파일 형식, SLAM의 Prediction·Update 사이클과 실패 원인, Frontend·Backend 구조, 센서 융합과 EKF를 배웠다. `slam_toolbox`로 지도를 작성해 저장하고, 저장한 지도로 위치를 추정했다. 커스텀 월드(`6_gazebo`)와 EKF 센서 융합(`7_sensor_fusion`)을 실습하고, `/opt`에서 직접 고치던 설정 파일을 패키지(`8_custom_config`) 안으로 옮겨 관리했다.
8일차에는 Nav2의 구조와 Lifecycle, Costmap, Global Planner(다익스트라, A*), Frontier Exploration, Local Planner(DWA/DWB, TEB, MPPI)와 MPPI Critic, Look-ahead, FSM과 Behavior Tree를 배웠다. Nav2로 저장한 지도 위에서 자율주행(`9_navigation`)하고, Costmap 파라미터를 바꿔 보며(`10_costmap`) RViz에서 Costmap과 경로를 확인했다. 다익스트라와 A* 경로 탐색 코드로 두 알고리즘을 비교했다(`dijkstra_astar.py`).

---

## 1. 파일 구조

```
Robotics-202136021/
├── 261205/                                          # 7일차
│   ├── 5_slam/                                      # SLAM 실행 패키지
│   │   ├── setup.py                                 # launch 파일, 실행 명령 random_motion 등록
│   │   ├── 5_slam/random_motion.py                  # 빠른 속도로 무작위 회전하며 주행 (SLAM 실패 재현)
│   │   └── launch/my_slam.launch.py                 # Gazebo + SLAM + RViz + 주행 노드를 한 번에 실행
│   ├── 6_gazebo/                                    # 커스텀 월드 패키지
│   │   ├── setup.py                                 # launch, worlds 폴더 등록
│   │   ├── launch/my_world.launch.py                # custom_world.world로 Gazebo 실행
│   │   └── worlds/custom_world.world                # 장애물을 추가한 시뮬레이션 월드
│   ├── 7_sensor_fusion/                             # EKF 센서 융합 패키지
│   │   ├── setup.py                                 # launch, config 폴더 등록
│   │   ├── config/ekf.yaml                          # EKF 파라미터 (odom + IMU)
│   │   └── launch/sensor_fusion_slam.launch.py      # my_slam.launch.py에 EKF 노드 추가
│   └── 8_custom_config/                             # 설정 파일 관리 패키지
│       ├── setup.py                                 # glob으로 launch, config, models 폴더 등록
│       ├── config/
│       │   ├── mapper_params_online_async.yaml      # slam_toolbox 파라미터 (Scan Matching 주기 수정)
│       │   ├── turtlebot3_burger_bridge.yaml        # Gazebo ↔ ROS 토픽 연결 설정 (복사본)
│       │   └── ekf.yaml                             # EKF 파라미터 (복사본)
│       ├── models/turtlebot3_burger/
│       │   ├── model.sdf                            # 로봇 모델 (센서, 바퀴, 플러그인)
│       │   ├── model-1_4.sdf                        # SDF 1.4 버전 로봇 모델
│       │   └── model.config                         # 모델 설명서 (SDF 버전별 파일 지정)
│       └── launch/
│           ├── custom_slam.launch.py                # 최상위 실행 파일 (월드 + SLAM + RViz + 주행)
│           ├── my_world_edit.launch.py              # 커스텀 월드 실행, 로봇 spawn
│           ├── spawn_my_burger.launch.py            # 패키지 안의 model.sdf로 로봇 생성, bridge 실행
│           └── online_async_custom.launch.py        # 패키지 안의 파라미터로 slam_toolbox 실행
└── 261206/                                          # 8일차
    ├── README.md                                    # 7·8일차 정리 문서 (이 파일)
    ├── dijkstra_astar.py                            # 다익스트라, A* 경로 탐색 비교
    ├── images/
    │   ├── behavior_tree_example.jpg                # Behavior Tree 예시 (로봇청소기)
    │   └── dijkstra_astar.png                       # dijkstra_astar.py 실행 결과 캡처
    ├── map/
    │   ├── world_map.pgm, world_map.yaml            # turtlebot3_world를 SLAM으로 작성한 지도
    │   └── custom_world.pgm, custom_world.yaml      # custom_world 지도
    ├── rviz/
    │   ├── example.rviz                             # 지도, 파티클, LaserScan 표시 설정
    │   └── global_costmap.rviz                      # Costmap, Footprint, Path 표시 설정
    ├── 9_navigation/                                # Nav2 자율주행용 월드 패키지
    │   ├── setup.py                                 # glob으로 launch, config, models 폴더 등록
    │   ├── config/turtlebot3_burger_bridge.yaml     # cmd_vel 타입을 Twist로 수정한 bridge 설정
    │   ├── models/turtlebot3_burger/                # 로봇 모델 (8_custom_config와 같음)
    │   └── launch/
    │       ├── my_nav_world.launch.py               # 커스텀 월드 실행, 로봇 spawn
    │       └── spawn_my_burger_edit.launch.py       # 패키지 안의 model.sdf와 bridge 설정 사용
    └── 10_costmap/                                  # Nav2 실행 패키지
        ├── setup.py                                 # glob으로 launch, config 폴더 등록
        ├── config/nav2_params.yaml                  # Nav2 전체 파라미터 (Costmap, MPPI 등)
        └── launch/nav_bringup_costmap.launch.py     # 패키지 안의 nav2_params.yaml로 Nav2 실행
```

- 각 날짜 폴더의 패키지는 실습 당시 `~/robot_navigation/colcon_ws/src/` 안에 있던 패키지를 그대로 옮긴 것이다. `build/`, `install/`, `log/`는 빌드할 때 생성되는 폴더이므로 저장소에 포함하지 않았다.
- 각 패키지의 `package.xml`, `setup.cfg`, `resource/`, `test/`는 트리에서 생략했다.

---

## 2. 개발 환경 및 의존성

| 구분 | 내용 |
| --- | --- |
| 운영체제 | Ubuntu 24.04 |
| ROS2 | Jazzy |
| 언어 | Python 3 (rclpy, launch) |
| 빌드 도구 | colcon |
| 통신 미들웨어 | CycloneDDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`) |
| ROS_DOMAIN_ID | 11 (수업에서 부여받은 값) |
| 시뮬레이션 | Gazebo (`ros_gz_sim`, `ros_gz_bridge`), TurtleBot3 burger (`TURTLEBOT3_MODEL=burger`) |
| 시각화 | RViz2 |
| ROS 패키지 | `slam_toolbox`, `nav2_map_server`, `navigation2`, `nav2_bringup`, `robot_localization`, `turtlebot3_gazebo`, `turtlebot3_teleop` |
| Python 라이브러리 | `heapq`, `time`, `random`, `os`, `glob` (모두 표준 라이브러리) |

패키지 사이의 의존 관계는 다음과 같다. 함께 빌드해야 실행된다.

| 패키지 | 필요한 다른 패키지 | 이유 |
| --- | --- | --- |
| `5_slam`, `7_sensor_fusion` | `3_lidar` (261128) | launch 파일이 `corner_escape_oa` 주행 노드를 실행한다 |
| `8_custom_config` | `6_gazebo`, `3_lidar` | 월드 파일을 `6_gazebo`에서 읽고, 주행 노드를 `3_lidar`에서 실행한다 |
| `9_navigation` | `6_gazebo` | 월드 파일을 `6_gazebo`에서 읽는다 |
| `10_costmap` | `nav2_bringup` | Localization과 Navigation launch 파일을 `nav2_bringup`에서 불러온다 |

---

## 3. 실행 방법

### 3.1 ROS2 환경 설정

`~/.bashrc`에 ROS2 설정과 TurtleBot3 모델 설정을 등록한다. `>>`는 파일 끝에 한 줄을 추가하므로, 등록 전에 `grep -n -e ros -e TURTLEBOT3 ~/.bashrc`로 이미 있는지 확인한다.

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc
echo "export ROS_DOMAIN_ID=11" >> ~/.bashrc
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
echo "source ~/robot_navigation/colcon_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

SLAM, Nav2, 센서 융합 관련 패키지를 설치한다.

```bash
sudo apt update
sudo apt install ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-description ros-jazzy-turtlebot3-teleop \
                 ros-jazzy-ros-gz ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-rviz2 \
                 ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
                 ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-robot-localization
```

### 3.2 워크스페이스 구성 및 빌드

```bash
git clone https://github.com/SungYeopLim/Robotics-202136021.git
mkdir -p ~/robot_navigation/colcon_ws/src ~/.rviz2

cd Robotics-202136021
cp -r 261128/3_lidar ~/robot_navigation/colcon_ws/src/
cp -r 261205/5_slam 261205/6_gazebo 261205/7_sensor_fusion 261205/8_custom_config ~/robot_navigation/colcon_ws/src/
cp -r 261206/9_navigation 261206/10_costmap ~/robot_navigation/colcon_ws/src/
cp -r 261206/map ~/robot_navigation/colcon_ws/          # 저장한 지도
cp 261206/rviz/*.rviz ~/.rviz2/                          # RViz 설정 파일

cd ~/robot_navigation/colcon_ws
colcon build --packages-select 3_lidar 5_slam 6_gazebo 7_sensor_fusion 8_custom_config 9_navigation 10_costmap
source install/setup.bash
```

- 빌드는 항상 워크스페이스 최상위(`colcon_ws`)에서 한다.
- launch, config, models 파일은 빌드할 때 `install/<패키지>/share/<패키지>/` 아래로 복사된 것을 실행한다. 원본 파일을 수정했다면 다시 빌드해야 반영된다.

### 3.3 [7일차] SLAM 지도 작성과 저장 (`5_slam`)

```bash
# 터미널 1: Gazebo(turtlebot3_world) + slam_toolbox + RViz + 주행 노드(corner_escape_oa) 실행
ros2 launch 5_slam my_slam.launch.py
# 터미널 2: 지도가 충분히 그려지면 저장 (world_map.pgm, world_map.yaml 생성)
ros2 run nav2_map_server map_saver_cli -f $HOME/robot_navigation/colcon_ws/map/world_map
```

- 주행 노드는 새 터미널 창에서 실행된다. 그 창을 닫으면 노드는 종료되지만, Gazebo는 마지막으로 받은 속도 명령을 유지하므로 로봇이 계속 움직인다. `ros2 run turtlebot3_teleop teleop_keyboard`로 정지 명령을 보내 멈춘다.

### 3.4 [7일차] 저장한 지도로 위치 추정

```bash
# 터미널 1
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# 터미널 2: map_server + AMCL + Nav2 실행
ros2 launch nav2_bringup bringup_launch.py map:=$HOME/robot_navigation/colcon_ws/map/world_map.yaml use_sim_time:=true
# 터미널 3
rviz2 -d ~/.rviz2/example.rviz
```

1. RViz의 Map Display에서 Topic `/map`의 Durability Policy를 Transient Local로 지정한다.
2. 상단의 2D Pose Estimate로 로봇의 실제 위치와 방향을 지정한다. 지정하기 전에는 "Please set the initial pose" 메시지가 나온다.

### 3.5 [7일차] SLAM 실패 재현 (`random_motion`, LiDAR 노이즈)

```bash
# 터미널 1
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# 터미널 2
ros2 launch slam_toolbox online_async_launch.py
# 터미널 3
ros2 run 5_slam random_motion
# 터미널 4
rviz2 -d ~/.rviz2/example.rviz
```

LiDAR 노이즈를 키울 때는 원본 로봇 모델을 백업한 뒤 `<stddev>`를 0.01에서 0.3으로 바꾸고 Gazebo를 다시 실행한다.

```bash
sudo cp /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf.backup
sudo nano /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
```

### 3.6 [7일차] 커스텀 월드 (`6_gazebo`)

```bash
ros2 launch 6_gazebo my_world.launch.py
```

### 3.7 [7일차] EKF 센서 융합 (`7_sensor_fusion`)

```bash
ros2 launch 7_sensor_fusion sensor_fusion_slam.launch.py
```

- 실행 전에 `/opt`의 로봇 모델에 IMU 플러그인을 추가해야 `/imu`가 발행된다. 원인 분석은 5.5에 정리했다.

### 3.8 [7일차] Scan Matching 보정 주기 조정

```bash
sudo cp /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml.backup
sudo nano /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
```

`minimum_time_interval`, `minimum_travel_distance`, `minimum_travel_heading`을 바꾼 뒤 3.3과 같이 실행한다. 같은 설정은 `8_custom_config`에도 들어 있다(3.9).

`/opt`의 파일을 수정한 실습이 끝나면 백업 파일로 원상복구한다.

```bash
sudo mv /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf.backup /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
sudo mv /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml.backup /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
```

### 3.9 [7일차] 설정 파일 패키지 (`8_custom_config`)

```bash
ros2 launch 8_custom_config custom_slam.launch.py
```

- 커스텀 월드, 패키지 안의 SLAM 파라미터, RViz(`~/.rviz2/example.rviz`), 주행 노드가 한 번에 실행된다. `/opt`의 파일을 수정하지 않아도 Scan Matching 주기를 바꾼 설정으로 SLAM이 실행된다.

### 3.10 [8일차] Nav2 자율주행 (`9_navigation`)

```bash
# 터미널 1: 커스텀 월드 + 로봇 (cmd_vel 타입 Twist)
ros2 launch 9_navigation my_nav_world.launch.py
# 터미널 2
ros2 launch nav2_bringup bringup_launch.py map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml use_sim_time:=true autostart:=true
# 터미널 3
rviz2 -d ~/.rviz2/global_costmap.rviz
```

1. 2D Pose Estimate로 초기 위치를 지정한다.
2. 2D Goal Pose로 목적지를 지정하면 로봇이 경로를 계획해 이동한다.
3. 메시지 타입은 `ros2 topic info /cmd_vel -v`로 확인한다.

### 3.11 [8일차] Costmap 파라미터 조정 (`10_costmap`)

```bash
# 터미널 1
ros2 launch 9_navigation my_nav_world.launch.py
# 터미널 2: 패키지 안의 nav2_params.yaml로 Nav2 실행
ros2 launch 10_costmap nav_bringup_costmap.launch.py map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml use_sim_time:=true autostart:=true
# 터미널 3
rviz2 -d ~/.rviz2/global_costmap.rviz
```

- `nav_bringup_costmap.launch.py`의 `use_sim_time` 기본값은 `false`이므로 시뮬레이션에서는 반드시 `use_sim_time:=true`를 넘긴다.

실행 중에 파라미터를 바꿔 볼 때는 `ros2 param set`을 사용한다. 이 방법은 노드가 꺼지면 사라지는 일시적인 테스트용이므로, 결정한 값은 `nav2_params.yaml`에 직접 적는다.

```bash
ros2 param set /global_costmap/global_costmap robot_radius 0.5
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.7

ros2 param list /controller_server                                  # MPPI 파라미터 목록
ros2 param get /controller_server FollowPath.PathAlignCritic.cost_weight
```

### 3.12 [8일차] 다익스트라와 A* (`dijkstra_astar.py`)

ROS 없이 실행된다.

```bash
cd Robotics-202136021/261206
python3 dijkstra_astar.py
```

---

## 4. 이론적 배경

### 4.1 7일차 (261205)

#### 4.1.1 SLAM과 파티클 필터의 ESS

SLAM(Simultaneous Localization And Mapping)은 위치 추정과 지도 작성을 동시에 진행하는 기술이다. 로봇은 보이는 대로 지도를 그리는 것이 아니라, 자신이 얼마나 이동했는지로 지도 위의 현재 위치를 추정하고, 그 위치를 기준으로 지금 보이는 것을 기존 지도에 이어 그린다. 위치는 지도의 어느 원점을 기준으로 한 값인지가 함께 있어야 의미가 있다. 예를 들어 (1, 2)는 지도 원점을 기준으로 한 좌표이다.

파티클 필터는 각 파티클의 가중치로 로봇 위치를 추정하며, 모든 가중치의 합은 1이 되도록 정규화한다. 리샘플링을 반복하면 좋은 파티클만 복제되어 한 가설만 남는 문제가 생기므로, ESS(Effective Sample Size, 유효 샘플 수)가 낮을 때만 리샘플링한다(Adaptive Resampling). $w_i$는 정규화된 가중치이다.

$$
\text{ESS} = \frac{1}{\sum_i w_i^2}
$$

파티클이 $N = 10$개일 때의 예는 다음과 같다.

| 가중치 분포 | $\sum w_i^2$ | ESS | 뜻 |
| --- | --- | --- | --- |
| 모두 0.1로 균일 | $10 \times 0.1^2 = 0.1$ | 10 (최대) | 10개 모두 쓸모 있는 샘플이다 |
| 하나만 1, 나머지 0 | $1^2 = 1$ | 1 (최소) | 실제로 쓸모 있는 샘플은 1개뿐이다 |

가중치가 균일할수록 ESS는 커지고, 한 파티클에 몰릴수록 작아진다. ESS는 지금 파티클들이 가진 정보량에 비례한다.

#### 4.1.2 베이즈 정리

$$
P(A \mid B) = \frac{P(B \mid A)\, P(A)}{P(B)}
$$

두 사건이 동시에 일어날 확률은 $P(X \cap Y) = P(X \mid Y)\,P(Y)$이다. 분모 $P(B)$는 B가 일어나는 모든 경우를 중복 없이, 빠짐없이(MECE: Mutually Exclusive & Collectively Exhaustive) 나누어 더해 구한다.

**예: 검사 결과가 양성일 때 실제로 암일 확률**

| 값 | 뜻 |
| --- | --- |
| $P(\text{암}) = 0.02$ | 암에 걸렸을 확률 |
| $P(\text{양성} \mid \text{암}) = 0.99$ | 암일 때 양성이 나올 확률 (True Positive) |
| $P(\text{양성} \mid \text{암 아님}) = 0.05$ | 암이 아닌데 양성이 나올 확률 (False Positive) |

$$
P(\text{양성}) = 0.99 \times 0.02 + 0.05 \times 0.98 = 0.0198 + 0.049 = 0.0688
$$

$$
P(\text{암} \mid \text{양성}) = \frac{0.99 \times 0.02}{0.0688} \approx 0.29
$$

암 환자를 양성으로 찾아내는 비율이 99%여도, 원래 암에 걸릴 확률(사전 확률)이 낮기 때문에 양성 판정을 받은 사람이 실제로 암일 확률은 약 29%에 불과하다. 측정값 하나를 그대로 믿지 않고 사전 확률과 함께 판단해야 하는 이유이다.

#### 4.1.3 Occupancy Grid Map

Occupancy Grid Map은 지도를 격자(grid)로 나누고 각 칸(cell)의 상태를 정의한 지도이다.

| 상태 | 뜻 |
| --- | --- |
| Free | 빈 공간 |
| Occupied | 장애물 |
| Unknown | 아직 관측하지 않았거나 데이터가 부족한 곳 |

현실의 거리(m)는 지도에서 픽셀이 된다. 지도는 숫자로 된 2차원 배열이고, 배열을 렌더링하면 이미지가 된다. 한 칸이 한 픽셀이며, 한 픽셀이 현실에서 몇 m인지가 해상도(resolution)이다.

TF 실습에서 LiDAR 점을 누적한 것은 레이저가 맞은 곳에 점을 찍은 것일 뿐이다. SLAM에서는 모든 것이 확률이므로, 각 칸이 장애물일 확률을 베이즈 정리로 계산한다.

#### 4.1.4 베이지안 필터로 cell의 occupancy 계산

각 칸이 장애물일 확률을 0(free)에서 1(occupied) 사이 값으로 계산한다. 처음에는 정보가 없으므로 모든 칸을 0.5로 시작한다.

레이저가 어떤 칸에서 튕겨 돌아왔을 때(hit), 그 칸이 장애물일 확률은 다음과 같다.

$$
P(\text{occ} \mid \text{hit}) = \frac{P(\text{hit} \mid \text{occ})\; P(\text{occ})}{P(\text{hit} \mid \text{occ})\, P(\text{occ}) + P(\text{hit} \mid \text{free})\, P(\text{free})}
$$

- $P(\text{hit} \mid \text{occ})$: 장애물이 있을 때 레이저가 튕겨 돌아올 확률
- $P(\text{occ})$: 직전에 계산한 장애물일 확률
- 분모: 레이저가 튕길 확률 = 장애물이면서 튕길 확률 + 장애물이 아닌데 튕길 확률(센서 오작동으로 감지했다고 착각하는 경우)

$P(\text{hit} \mid \text{occ}) = 0.8$, $P(\text{hit} \mid \text{free}) = 0.02$일 때 같은 칸에서 계속 hit가 나오면 다음과 같다.

| 시점 | 계산 | 장애물일 확률 | 아닐 확률 |
| --- | --- | --- | --- |
| t = 0 | 초기값 | 0.5 | 0.5 |
| t = 1 | $\frac{0.8 \times 0.5}{0.8 \times 0.5 + 0.02 \times 0.5}$ | 0.976 | 0.024 |
| t = 2 | $\frac{0.8 \times 0.976}{0.8 \times 0.976 + 0.02 \times 0.024}$ | 0.999 | 0.001 |

관측이 쌓일수록 장애물인 칸은 1에, 빈 공간인 칸은 0에 수렴한다. 다만 이것은 확률 데이터이고, 실제로 필요한 것은 사람이 보고 로봇이 사용할 수 있는 지도이다.

#### 4.1.5 Occupancy 데이터 관리 방식

| 방식 | 범위 | 장점 | 단점 |
| --- | --- | --- | --- |
| 확률값 보존 | 0에서 1 | 원본 정보를 직관적으로 보존 | 고정밀도 실수라 데이터 부담이 크고, 작은 확률을 곱하다 보면 Underflow 위험이 있다 |
| Log Space 변환 | $-\infty$에서 0 | Underflow를 막고 작은 확률을 안정적으로 표현하며, 곱셈이 덧셈이 되어 Throughput(처리 속도)이 좋아진다 | – |
| 정수형 Scaling | 0에서 100 | 데이터 관리가 효율적이고 메모리가 절약되며 연산이 단순하다 | 정밀도가 손실된다 |
| Trinary 표현 | 0 / 100 / -1 | 센서 노이즈를 강제로 영역 분리해 제거할 수 있고, 판별이 빠르다 | 정보가 유실되어 분석이나 디버깅이 어렵다 |

Trinary 표현은 빈 공간 0, 장애물 100, Unknown -1의 세 값만 쓴다. 계산한 확률에 임계값 두 개(free, occupied)를 두고, free보다 작으면 빈 공간, occupied보다 크면 장애물, 그 사이면 Unknown으로 분류한다. 값이 노이즈로 조금씩 떨려도 구간으로 나누므로 쉽게 분류되고, `int8` 하나로 저장되어 가볍다. 이미지를 `uint8`로 표현하면 회색 그라데이션이 생기지만, Trinary 지도는 세 가지 색만 있으면 된다.

#### 4.1.6 지도 파일 형식

`map_saver_cli`로 지도를 저장하면 두 파일이 생성된다.

| 파일 | 내용 |
| --- | --- |
| `map.pgm` | 회색조(grayscale) 지도 이미지 |
| `map.yaml` | 이미지를 어떻게 해석할지 적은 맵 설명서 |

| `map.yaml` 항목 | 뜻 | `world_map.yaml` 값 |
| --- | --- | --- |
| `image` | 지도 이미지 파일 이름 | `world_map.pgm` |
| `mode` | 픽셀 해석 방식 | `trinary` |
| `resolution` | 1픽셀이 현실에서 몇 m인지 | 0.050 |
| `origin` | 이미지 왼쪽 아래 픽셀이 `map` 프레임에서 놓일 위치 (x, y, yaw) | [-0.958, -2.077, 0] |
| `negate` | 흑백(색) 반전 여부 | 0 |
| `occupied_thresh` | 이보다 크면 장애물 | 0.65 |
| `free_thresh` | 이보다 작으면 빈 공간 | 0.196 |

예를 들어 `world_map.pgm`은 112 × 103 픽셀이므로, 실제 크기는 $112 \times 0.05 = 5.60$ m, $103 \times 0.05 = 5.15$ m이다. 해상도는 `slam_toolbox`의 `mapper_params_online_async.yaml`에 있는 `resolution`으로 바꿀 수 있다.

#### 4.1.7 SLAM Cycle

수업의 시뮬레이션은 다음을 전제로 한다.

- Kidnapped Robot Problem은 다루지 않는다. 즉, 로봇의 이동은 연속적이다.
- 초기 위치와 방향을 아는 상태에서 시작하므로, Odometry만으로도 위치를 추정할 수 있다.

Odometry로 Prediction만 계속하면 이동할수록 위치의 불확실성(원)과 방향의 불확실성(원뿔)이 점점 커진다. 그래서 센서로 Update해 불확실성을 줄여야 한다.

```
LiDAR / 엔코더 / (IMU) Odometry → Pose Prediction → Scan-to-Map Optimization → Pose Update → (반복)
```

| 단계 | 주기 | 하는 일 |
| --- | --- | --- |
| Pose Prediction | 빠름 (약 30 Hz) | Odometry로 현재 위치를 예측한다 |
| Pose Update | 느림 (5에서 10 Hz) | 현재 스캔을 지도와 맞춰(Scan-to-Map) 예측한 위치를 보정한다 |

SLAM의 "동시에"는 추상적인 표현이고, 정확히는 현재 tick에서 위치 추정과 지도 작성을 둘 다 완료한다는 뜻이다. tick은 루프 한 번, 즉 현재 타임스탬프이다. 동시에 이루어지지 않고 과거 데이터를 보고 지도를 작성하는 것은 재구성(reconstruction)이라고 부른다.

지도는 Pose Update 다음에 그린다. Scan-to-Map Optimization은 예측한 위치에서 본 스캔을 지도와 비교해 위치를 보정하는 과정이므로, 예측만 한 위치에서 지도를 그리면 보정 전의 잘못된 위치를 기준으로 지도를 그리게 된다.

#### 4.1.8 SLAM이 실패하는 원인

| 원인 | 설명 |
| --- | --- |
| 대칭 구조 | 서로 다른 위치에서 비슷한 스캔이 보여 위치를 혼동한다. 랜드마크를 배치하거나 초기 위치를 정확히 설정해 해결한다 |
| 고속 주행 (linear velocity) | 스캔 사이에 이동량이 커져 이전 스캔과 맞추기 어렵다 |
| 고속 회전 (angular velocity) | 회전 중에는 주변 모습이 크게 바뀌고 회전 오차가 쌓인다 |
| 센서 오차 | LiDAR, IMU 등의 측정 노이즈 |
| Odometry 노이즈 | 엔코더 오차, 바퀴 미끄러짐 |

#### 4.1.9 Frontend, Backend, Factor Graph, Loop Closure

SLAM은 Frontend와 Backend로 나뉜다.

| 구분 | 하는 일 |
| --- | --- |
| Frontend | 센서 데이터를 처리하고 그래프를 구축한다. 로봇 위치(LiDAR/GNSS), 자세(IMU), 랜드마크 위치(LiDAR), Odometry(엔코더)를 추정한다. Scan Matching, ICP, NDT(Normal Distributions Transform)가 여기에 속한다 |
| Backend | Frontend가 만든 그래프를 최적화한다. Loop Closure로 왜곡된 지도를 정상 지도로 바로잡는다 |

Robot Factor Graph는 SLAM의 Localization과 Optimization 문제를 그래프로 표현하고 푸는 수학 모델이다.

| 구성 | 종류 |
| --- | --- |
| State (Node) | Robot Pose, Landmark |
| Factor (Edge) | Motion (이동), Observation (관측) |

로봇이 이동하면 Motion으로 연결된 Pose 노드가 하나씩 생기고, 특정 위치에서 랜드마크를 관측하면 그 Pose와 Landmark 사이에 Observation이 연결된다. 이동하며 랜드마크를 관측할 때 위치 보정이 일어나는데, 이 관계를 그래프로 나타낸 것이다.

그래프로 계속 보정해도 오차는 누적된다. Loop Closure는 이 누적 오차를 Backend에서 해소하는 방법이다. 로봇이 회전할 때 회전 오차가 특히 커서, 복도를 한 바퀴 돌고 나면 같은 장소가 다른 위치에 그려진다. 로봇이 예전에 와 본 곳이라고 인식하면 루프를 닫아(현재 Pose와 과거 Pose를 연결해) 그래프 전체를 다시 최적화하고 오차를 바로잡는다.

#### 4.1.10 Sensor Fusion

센서 데이터는 관측값일 뿐 진실(ground truth)이 아니다.

| 센서 | 역할 | 특징 |
| --- | --- | --- |
| LiDAR | 주변 구조 파악 | 거리는 정확하지만, 누적 위치 정보가 없다 |
| Odometry | 이동 추적 | 부드럽게 추적(tracking)하지만, drift가 생긴다 |
| IMU | 순간 변화 감지 | 반응이 빠르지만, bias가 있다 |

센서 융합(Sensor Fusion)은 각 센서의 약점을 서로 보완하고 믿을 수 있는 정보만 가중 평균해 가장 좋은 추정 Pose(Best Estimate Pose)를 얻는 것이다.

```
IMU + Odometry + LiDAR (+ GNSS)  →  Best Estimate Pose
```

예를 들어 로봇이 벽에 막혀 멈췄는데도 바퀴가 헛돌면, 엔코더는 계속 앞으로 간다고 계산하고 LiDAR 기반 지도는 벽과 함께 이동하는 것처럼 왜곡된다. IMU는 충돌의 충격(급격한 감속)을 감지할 수 있으므로, IMU를 함께 쓰면 이 상황을 알아챌 수 있다.

#### 4.1.11 EKF (Extended Kalman Filter)

| 구분 | KF | EKF |
| --- | --- | --- |
| 대상 | 선형 & 가우시안 | 비선형 |
| 모델 예 | $x_t = x_{t-1} + v\,\Delta t$ | $x_t = x_{t-1} + v\,\Delta t \cos\theta_{t-1}, \; y_t = y_{t-1} + v\,\Delta t \sin\theta_{t-1}$ |
| 방법 | 칼만 필터 공식 그대로 적용 | 비선형 모델을 미분해 선형화한 뒤 칼만 필터 공식 적용 |

$\Delta t$는 한 단계의 시간 간격이다. 로봇의 위치는 방향 $\theta$의 cos, sin으로 계산되므로 비선형이고, 그래서 EKF를 사용한다.

EKF와 AMCL은 함께 쓰인다.

| 구분 | EKF | AMCL |
| --- | --- | --- |
| 주기 | 30에서 100 Hz | 1에서 5 Hz |
| 역할 | 엔코더, IMU를 융합해 실시간으로 미세한 변화를 반영 | LiDAR 데이터를 지도와 대조해 위치를 보정 |
| 부담 | 연산이 가볍다 | 대규모 연산이라 CPU 부담이 크다 |

#### 4.1.12 `ekf.yaml` 해석

`robot_localization` 패키지의 `ekf_node`는 `ekf.yaml`을 읽는다. 각 센서의 `_config`는 15개의 true/false로, 그 센서의 어떤 값을 융합에 사용할지(true) 무시할지(false)를 정한다.

| 순서 | 값 |
| --- | --- |
| 1에서 3 | 위치 X, Y, Z |
| 4에서 6 | 자세 Roll, Pitch, Yaw |
| 7에서 9 | 선속도 X, Y, Z |
| 10에서 12 | 각속도 Roll, Pitch, Yaw |
| 13에서 15 | 선가속도 X, Y, Z |

| 항목 | 값 | 이유 |
| --- | --- | --- |
| `frequency` | 30.0 | 30 Hz로 추정값을 계산한다 |
| `two_d_mode` | true | 평면 주행 로봇이므로 Z, Roll, Pitch를 계산하지 않는다 |
| `base_link_frame`, `world_frame` | `base_footprint`, `odom` | EKF가 `odom → base_footprint` 변환을 계산한다 |
| `publish_tf` | true | 계산한 `odom → base_footprint`를 TF로 발행한다 |
| `odom0_config` | X, Y 위치와 X, Y 선속도만 true | 바퀴 엔코더는 이동량에 강하다. Z는 평면이라 무시하고, 방향(Yaw)과 회전은 IMU에 맡긴다 |
| `imu0_config` | Z축 각속도(Yaw 회전 속도), X축 선가속도만 true | IMU는 위치와 속도를 직접 측정하지 못한다. 절대 방향(Yaw) 값 대신 회전 속도를 사용하고, 앞뒤 가속도로 멈춤이나 감속(충돌)을 감지한다 |
| `imu0_remove_gravitational_acceleration` | true | 가속도계는 정지해 있어도 중력 가속도(약 9.8 m/s²)를 측정하므로, 이 성분을 빼고 실제 움직임만 사용한다 |
| `use_control` | false | `/cmd_vel` 명령을 예측에 사용하지 않는다. 명령대로 움직였다고 가정하지 않고 센서 측정값만 믿는다 |

Roll, Pitch를 쓰지 않는 이유는 평면 위를 달리는 로봇은 앞뒤나 옆으로 기울지 않기 때문이다. Yaw를 각도 대신 각속도로 받는 이유는, 절대 방향을 재는 나침반(지자기) 방식은 주변 금속이나 전자기기의 영향을 받기 쉽기 때문이다. EKF는 각속도를 누적해 방향을 계산한다.

#### 4.1.13 설정 파일 관리

수업 실습에서는 `/opt/ros/jazzy/share/` 아래 ROS2 기본 패키지의 파일을 백업한 뒤 직접 수정했다. 이 방법에는 문제가 있다.

- 패키지를 다른 사람에게 배포하면, 그 사람의 `/opt`에는 같은 설정값이 없다.
- `apt` 업그레이드로 패키지가 갱신되면 수정한 파일이 모두 원본으로 덮어써진다.

그래서 원본 파일의 위치를 파악하고, 필요한 파일을 내 패키지 안으로 가져와 관리한다. ROS 개발은 빈 파일에 새로 코딩하는 것보다 이미 있는 파일을 읽고 수정하는 일이 많으므로, 파일을 읽고 연결 구조를 파악하는 능력이 중요하다.

**launch 파일에서 자주 쓰는 함수**

| 함수 | 하는 일 |
| --- | --- |
| `get_package_share_directory('패키지')` | 패키지의 설치 폴더(`share/<패키지>`) 경로를 돌려준다. 파일을 직접 찾아 주는 것은 아니다 |
| `os.path.join(a, b, c)` | 경로 조각을 합쳐 하나의 경로로 만든다 |
| `IncludeLaunchDescription` | 다른 launch 파일을 불러와 함께 실행한다 |
| `LaunchConfiguration` | launch 인자(`x_pose:=` 등)로 받은 값을 사용한다 |

`get_package_share_directory()`는 설치 폴더를 가리키므로, `setup.py`의 `data_files`에 등록해 설치된 파일만 찾을 수 있다.

**원본 launch 파일의 구조**

| 파일 | 하는 일 |
| --- | --- |
| `turtlebot3_gazebo/launch/turtlebot3_world.launch.py` | Gazebo를 켜는 launch 파일이다. `turtlebot3_gazebo` 패키지의 `worlds/turtlebot3_world.world`로 Gazebo 서버(`-r -s`)와 화면(`-g`)을 실행하고, `robot_state_publisher`와 `spawn_turtlebot3.launch.py`를 불러온다. 로봇의 시작 위치는 x = -2.0, y = -0.5이다 |
| `turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py` | `models/turtlebot3_<모델>/model.sdf` 경로를 `ros_gz_sim`의 `create` 노드에 넘겨 Gazebo에 로봇을 생성(spawn)한다. 그리고 `params/turtlebot3_<모델>_bridge.yaml`로 `parameter_bridge`를 실행해 Gazebo와 ROS를 연결한다 |
| `slam_toolbox/launch/online_async_launch.py` | `slam_toolbox/config/mapper_params_online_async.yaml`을 기본 파라미터로 `async_slam_toolbox_node`를 실행한다 |

`model.sdf`는 로봇의 링크, 센서, 플러그인을 SDF 형식(XML 기반)으로 적은 파일이다. `model.config`는 SDF 버전별로 어떤 파일(`model.sdf`, `model-1_4.sdf`)을 쓸지 알려 주는 설명서이다. bridge yaml은 항목마다 ROS 쪽 토픽 이름과 타입, Gazebo 쪽 토픽 이름과 타입, 방향(`GZ_TO_ROS`, `ROS_TO_GZ`)을 정한다.

**`setup.py`와 `glob`**

launch, config 파일을 설치하려면 `setup.py`의 `data_files`에 경로를 적어야 한다. 파일이 늘어날 때마다 한 줄씩 추가하는 대신 `glob`을 쓸 수 있다.

```python
from glob import glob

('share/' + package_name + '/launch', glob('launch/*.launch.py')),
('share/' + package_name + '/config', glob('config/*.yaml')),
```

`glob('launch/*.launch.py')`는 `launch` 폴더에서 이름이 `.launch.py`로 끝나는 파일을 모두 찾아 리스트로 돌려준다. `*`는 아무 문자열이나 대신하는 와일드카드이다. 편리하지만, 패턴을 넓게 쓰면 백업 파일이나 쓰지 않는 파일까지 설치되어 어떤 파일 때문에 오류가 났는지 찾기 어렵다. 파일 이름을 하나씩 적는 방식은 번거롭지만 디버깅이 쉽다.

### 4.2 8일차 (261206)

#### 4.2.1 Navigation2 (Nav2)

Nav2는 지도 위에서 장애물을 피해 목적지까지 이동하는 자율주행 소프트웨어 패키지이다. 벽에 부딪히지도, 아슬아슬하게 지나가지도 않으면서 목적지까지 이동하는 것이 목표이다.

- Localization과 마찬가지로 지도가 필요하다.
- 실시간 Localization이 필요하다.
- 정적·동적 장애물을 인식하고 회피한다.
- 서버들 사이의 Action 통신과 Behavior Tree로 동작한다.

`nav2_bringup`의 bringup은 필요한 것을 전부 가져와 사용자가 원할 때 바로 쓸 수 있게 준비한다는 뜻이다.

| Action Server | 역할 | 패키지 |
| --- | --- | --- |
| Planner Server | 목적지까지의 최적 경로(Global Path) 계획 | `nav2_planner` |
| Controller Server | Global Path를 보며 장애물 회피용 실시간 경로(Local Path)와 속도 명령 계산 | `nav2_controller` |
| Behavior Server | 주행 중 예외 상황(Localization 실패, 고립, 경로 탐색 실패)을 해결하는 회복 행동(위기 탈출) 수행 | `nav2_behaviors` |
| BT Navigator Server | 모든 서버를 제어하는 최상위 컨트롤러. Behavior Tree를 읽어 Planner를 호출하고 Controller를 관리하며, 실패하면 Recovery를 명령한다 | `nav2_bt_navigator` |

#### 4.2.2 Lifecycle Node

Lifecycle Node는 Nav2의 모든 서버가 정해진 순서와 전제 조건에 따라 움직이도록 통제하는 상태 관리 시스템이다. 안전을 위해 설정이 끝나기 전에는 동작하지 않게 한다.

| 상태 | 뜻 |
| --- | --- |
| Unconfigured | 노드가 막 켜진 상태. 메모리에 올라갔지만 대기한다 |
| Inactive | 설정 파일을 읽어 필요한 메모리를 할당받은 상태. 준비는 끝났지만 아직 데이터를 주고받지 않는다 |
| Active | 내비게이션이 동작하는 상태. 토픽을 주고받으며 경로를 계산하고 로봇을 제어한다 |
| Finalized | 안전하게 종료되기 직전의 상태. 사용하던 자원을 모두 반납한다 |

| 전이 (Transition) | 상태 변화 |
| --- | --- |
| Configure (설정) | Unconfigured → Inactive |
| Activate (활성화) | Inactive → Active |
| Deactivate (비활성화) | Active → Inactive |
| Cleanup (정리) | Inactive → Unconfigured |
| Shutdown (종료) | Unconfigured / Inactive / Active → Finalized |
| Destroy (소멸) | Finalized → 노드 소멸 (프로세스 종료) |

`slam_toolbox`도 Lifecycle Node이다. `online_async_custom.launch.py`는 노드를 실행한 뒤 Configure 이벤트를 보내고, Inactive 상태가 되면 Activate 이벤트를 보내 자동으로 Active까지 전이시킨다.

#### 4.2.3 계획 단계와 용어

자율주행은 인지 → 계획 → 행동으로 이루어진다. 계획 단계에서는 다음을 한다.

- 인지 정보를 기반으로 환경 상황을 분석한다.
- 주어진 목표에 따라 행동 계획을 세운다.
- 목적지까지의 최적 경로를 생성한다.
- 환경 변화에 따라 계획을 실시간으로 갱신한다.

| 용어 | 뜻 |
| --- | --- |
| Global Planner | 시작점에서 목표점까지 가는 경로를 계산하는 시스템/모듈 |
| Global Path | Global Planner가 계산한 시작점에서 목표점까지의 전체 이동 경로 |
| Local Planner / Controller | 현재 위치와 주변 환경을 고려해 가까운 구간의 움직임을 계산하고 제어하는 시스템/모듈 |
| Local Path | Local Planner가 현재 움직임을 제어하기 위해 사용하는 가까운 구간의 경로 |

#### 4.2.4 Costmap과 Cost Value

Costmap(비용 지도)은 안전하게 경로를 계획할 수 있도록 주변 환경 정보를 2차원 격자로 수치화한 지도이다.

- Occupancy Grid Map(Trinary)은 장애물인지 아닌지만 알려 준다. 하지만 충돌 여부를 판단하려면 로봇의 크기를 반드시 고려해야 한다.
- Costmap은 기존 Occupancy Grid Map 위에 안전 거리와 장애물 정보를 층층이 쌓아 올린 지도이다.
- 비용(cost)으로 공간의 위험도를 표현하며, 각 칸은 1 byte(`uint8`, 0에서 255)이다.

| Cost Value | 이름 | 뜻 |
| --- | --- | --- |
| 255 | NO_INFORMATION | 관측하지 않았거나 데이터가 부족한 영역. Global Planner는 기본적으로 이 영역을 지나가지 않으려고 한다 |
| 254 | LETHAL_OBSTACLE | 닿으면 무조건 충돌하는 치명적 장애물 영역. 실제 벽이나 장애물의 좌표이다 |
| 253 | INSCRIBED_INFLATED_OBSTACLE | 내접 장애물 영역. 장애물은 아니지만, 로봇 중심이 들어오면 로봇의 몸체가 벽에 무조건 닿는 영역이다. 로봇 반지름만큼은 벽이 아니어도 장애물로 생각해야 한다 |
| 1에서 252 | Traversable / Inflation Area | 장애물에 가까울수록 점수가 높아지는 팽창 구역. Planner는 이 점수로 벽에서 최대한 떨어진 안전한 경로를 계산한다. 팽창 정도는 파라미터로 조절하며, 로봇이 얼마나 안전하게 또는 빠르게 다닐지를 정한다 |
| 0 | FREE_SPACE | 장애물이 전혀 없고 최고 속도로 달릴 수 있는 자유 이동 영역 |

#### 4.2.5 Costmap Layers와 주요 파라미터

| Layer | 내용 |
| --- | --- |
| Static Layer (정적) | SLAM으로 미리 만든 고정 지도(`map.yaml`) 기반. 주행 중 변하지 않는 구조물을 표현한다. 지도 기반이므로 새로운 장애물은 인식하지 못한다 |
| Obstacle Layer / Voxel Layer (장애물) | 센서 측정값을 실시간으로 반영해 지도에 marking/clearing한다. Voxel Layer는 3D로 확장한 것이다 |
| Inflation Layer (팽창) | 장애물 주위로 위험 구역(buffer)을 동심원 형태로 팽창시킨다. 앞선 레이어를 결합한 지도 위에 로봇의 크기(footprint)를 반영한다 |

Obstacle Layer의 `scan` 설정에서 marking과 clearing은 다음 역할을 한다.

- **marking**: 레이저가 맞은 위치를 장애물로 표시해 Costmap에 채운다.
- **clearing**: 레이저가 지나간 경로(raytrace)의 칸은 비어 있다고 보고 지운다. 장애물이 이동하거나 사라지면 그 자리를 지워 준다.

`nav2_params.yaml`의 주요 Costmap 파라미터는 다음과 같다.

| 파라미터 | 뜻 |
| --- | --- |
| `resolution` | 한 칸의 크기(m). 값이 작을수록 칸이 촘촘해져 비용을 정밀하게 계산하지만 연산량이 늘어난다 |
| `robot_radius` | 로봇 반지름(m). 이 거리 안은 253(내접 장애물)으로 처리된다 |
| `inflation_layer.inflation_radius` | 장애물에서 이 거리까지 비용을 팽창시킨다(m). 클수록 경로가 벽에서 멀어진다 |
| `inflation_layer.cost_scaling_factor` | 장애물에서 멀어질 때 비용이 줄어드는 정도. 클수록 비용이 빨리 줄어든다 |
| `update_frequency`, `publish_frequency` | Costmap을 갱신, 발행하는 주기 |

TurtleBot3 burger의 실제 반지름은 약 0.105 m인데 기본값 `robot_radius`는 0.22로 약 2배이다. 안전을 위해 여유를 둔 값이다.

#### 4.2.6 Global Planner: 다익스트라와 A*

Global Planner는 Global Costmap을 기반으로 전체 경로를 계획한다. 연산량이 많기 때문에 처음 한 번, 이벤트가 생겼을 때, 또는 느린 주기(약 1 Hz)로 계산한다.

| 구분 | 다익스트라 (Dijkstra) | A* |
| --- | --- | --- |
| 평가 함수 | $f(n) = g(n)$ | $f(n) = g(n) + h(n)$ |
| 방식 | 출발지부터 모든 격자를 탐색하며 해당 노드까지의 비용 점수를 부여하고 최소 비용 경로를 계산한다 | 다익스트라에 휴리스틱을 더해, 목적지 방향을 우선 탐색한다 |
| 장점 | 최적 경로를 반드시 찾는다 | 탐색 범위가 좁아 속도, 연산량, 메모리 면에서 유리하다 |
| 단점 | 연산량과 메모리가 크다 | 휴리스틱에 따라 상대적으로 덜 최적화된 경로가 나올 수 있다 |

- $g(n)$: 시작 지점에서 현재 노드 n까지 실제로 이동한 비용
- $h(n)$: 현재 노드 n에서 목표 지점까지의 예상 비용(휴리스틱)
- $f(n)$: 시작 지점부터 목표 지점까지의 전체 예상 비용

다익스트라는 너비 우선 탐색(BFS)처럼 가까운 곳부터 넓게 퍼져 나가며 탐색한다. 모든 이동 비용이 같으면 BFS와 같은 결과가 된다.

A*의 휴리스틱으로는 주로 다음 두 거리를 쓴다.

$$
\text{Manhattan: } h(n) = |x_b - x_a| + |y_b - y_a|, \qquad \text{Euclidean: } h(n) = \sqrt{(x_b - x_a)^2 + (y_b - y_a)^2}
$$

$(x_a, y_a)$는 현재 노드 n, $(x_b, y_b)$는 목표 노드의 좌표이다.

휴리스틱이 실제 남은 비용보다 크지 않으면 A*도 최단 경로를 찾는다. 상하좌우로만 한 칸씩 움직이는 격자에서 Manhattan 거리는 실제 남은 이동 칸 수보다 클 수 없으므로, 5.10의 실습에서는 두 알고리즘이 같은 길이의 경로를 찾는다.

Nav2의 `NavfnPlanner`는 `use_astar` 파라미터로 다익스트라(`false`)와 A*(`true`)를 전환한다.

#### 4.2.7 행동 단계와 Frontier Exploration

행동 단계에서는 다음을 한다.

- 계획된 경로에 따라 이동 명령을 생성한다.
- 로봇의 속도와 방향을 제어한다.
- 주행 중 위치와 자세를 실시간으로 보정한다.
- 상황 변화에 따라 로봇의 동작을 제어한다.

지도가 부족한 상황에서 탐험할 때는 Frontier Exploration(국경 탐험)을 사용한다. 이미 아는 영역과 모르는 영역의 경계선(Frontier)까지를 목표로 이동하며 지도를 넓혀 간다.

1. Frontier 후보 생성: Free cell 주변의 Unknown cell을 찾는다.
2. 목표점 선택: 거리, 예상 비용, 새로 탐색할 수 있는 영역의 크기 등 기준을 세워 후보 중 하나를 고른다.
3. 선택한 목표까지 Global Path를 생성한다.
4. Local Planner로 모터를 제어해 이동한다.

#### 4.2.8 Local Planner와 Global/Local Costmap

Controller는 Global Path를 따라가려고 하되, 실제 주행을 위해 Local Path를 따로 짠다. 전체 경로를 짜 두고, 가면서 조금씩 수정하며 움직이는 것이다.

- Local Costmap을 기반으로 실시간 장애물 회피 경로를 계획한다.
- Global Path를 따르기 위해 모터를 제어한다. 단, Global Path를 반드시 그대로 따를 필요는 없다.
- 실시간성을 위해 빠른 주기(약 20 Hz)로 계산한다.
- 알고리즘: DWA/DWB, TEB, MPPI

| 구분 | Global Costmap | Local Costmap |
| --- | --- | --- |
| 범위 | 지도 전체 | 로봇을 중심으로 한 작은 사각형(rolling window) |
| 기준 | `map` 프레임 | 로봇을 따라 움직인다 (`nav2_params.yaml`의 `global_frame`은 `odom`) |
| 용도 | Global Planner의 Global Path | Local Planner의 장애물 회피 경로(Local Path)와 속도 명령 |

Local과 Global Costmap의 `inflation_radius`는 서로 다르게 설정할 수 있다. 예를 들어 경로 계획은 벽에서 멀리 떨어지게 안전하게 하고, 실제 장애물 회피는 민첩하게 하도록 차이를 둘 수 있다.

#### 4.2.9 Path와 Trajectory

Trajectory는 시간에 따른 로봇의 움직임 경로이다. 시작 상태에서 목표 상태까지 도달하기 위한 경로와 움직임을 계획하고 수행한다. RViz에서 볼 수 있는 경로 토픽은 다음과 같다.

| 토픽 | 내용 | 설정 주체 |
| --- | --- | --- |
| `/plan` | Global Path | Global Planner (Planner Server) |
| `/transformed_global_plan` | Global Path 중 로봇 주변(rolling window 안)을 로봇 TF 기준으로 변환한 것 | Controller Server |
| `/optimal_trajectory` | Local Planner가 예상한 최상의 시나리오 | Controller Server |

경로(Path)는 연속적인 선이 아니라 이산적인(discrete) 점(waypoint)들의 리스트이다. 즉, Global Path는 waypoint 리스트이고, 경로는 짧은 선분들의 집합이다. 하지만 로봇은 현실에서 연속적으로 움직이므로, 이산적인 경로를 연속적인 움직임으로 바꾸는 방법이 필요하다.

#### 4.2.10 Look-ahead

Look-ahead는 바로 앞의 점만 보고 움직이는 것이 아니라 경로에서 더 멀리 있는 점을 바라보며 움직이는 방법이다.

1. **로봇 위치 파악**: 지금 어디에 있는지가 아니라 경로상 어디까지 왔는지를 파악한다. 현재 로봇 좌표에서 가장 가까운 waypoint를 Euclidean Distance로 찾는다. 가장 가까운 점 찾기(Nearest Point Search)는 라이브러리를 쓰면 쉽게 해결된다.
2. **Look-ahead Point 설정**: 가장 가까운 waypoint에서 Look-ahead Distance만큼 앞의 점을 목표점으로 정한다. 이 거리는 직선 거리가 아니라 경로를 따라 잰 거리이다.
3. **Look-ahead Point를 로봇 Frame으로 변환**: 로봇 좌표를 원점으로 옮기고, 로봇의 heading이 0°(+x축 방향)가 되도록 회전한다. 변환한 $x_{LA}$는 로봇과의 앞뒤 거리, $y_{LA}$는 좌우 거리이다.
4. **곡률 계산**: 곡률(curvature)은 경로가 휘어진 정도(m⁻¹)이다. 로봇에서 출발해 Look-ahead Point를 지나는 원의 곡률은 다음과 같다. $\kappa > 0$이면 좌회전, $\kappa < 0$이면 우회전, $\kappa = 0$이면 직진이다.

   $$
   \kappa = \frac{2\, y_{LA}}{x_{LA}^2 + y_{LA}^2}
   $$

5. **바퀴 속도 계산 및 전달**: 선속도 $v$를 정하면 각속도는 $\omega = v\kappa$이다. 두 바퀴 사이 거리를 $L$이라 하면 좌우 바퀴 속도는 다음과 같다.

   $$
   v_r = v + \frac{\omega L}{2}, \qquad v_l = v - \frac{\omega L}{2}
   $$

| Look-ahead Distance | 문제 |
| --- | --- |
| 너무 길 때 | 경로에서 크게 벗어날 수 있고, 급커브에서 경로 안쪽을 가로지른다 |
| 너무 짧을 때 | 커브에서 주행이 불안정하고 지그재그로 움직인다 |

Look-ahead Point를 하나만 쓰면 U자 경로에서 문제가 생긴다. 경로상으로는 아직 멀었는데, 반대편 경로가 가까이 보여 방향을 잘못 잡을 수 있다. 해결 방법은 다음과 같다.

- Look-ahead Distance를 줄인다.
- Look-ahead Point의 방향을 검사한다.
- 상황에 따라 거리를 바꾸는 Adaptive Look-ahead를 사용한다.

#### 4.2.11 Local Planner 알고리즘: DWA/DWB, TEB, MPPI

| 알고리즘 | 방식 | 장점 | 단점 |
| --- | --- | --- | --- |
| DWA (Dynamic Window Approach) / DWB (DWA 기반) | 현재 위치에서 일정 시간 동안 갈 수 있는 모든 경로를 비교한다. (v, ω) 조합을 샘플링해 모터를 제어한다 | 연산이 쉽다 | greedy 탐색이라 눈앞의 장애물만 피하려 해서 쉽게 갇힌다 |
| TEB (Timed Elastic Band) | 로봇과 waypoint를 고무줄처럼 연결한다. 장애물이 고무줄을 밀어내지만 고무줄이 이상한 모양으로 늘어나지는 않고, 탄성력(최대한 팽팽하고 부드러운 곡선)으로 최적 경로를 만든다. 양 끝에서 잡아당기므로 최단 경로 위주로 탐색한다 | 제자리 회전이 불가능한 로봇에게도 매끄러운 궤적을 준다 | 비선형 연산이라 연산량이 많다 |
| MPPI (Model Predictive Path Integral) | 예측 제어와 확률적 시뮬레이션을 결합한다. 수많은 가상 시나리오(몇 초 뒤의 미래)를 시뮬레이션하고, 점수(Critic) 상위 시나리오를 가중 평균해 모터를 제어한다 | 비선형 방정식을 풀지 않아도 되고, 부드럽게 주행한다 | 시나리오가 많아 GPU나 CPU 멀티스레딩을 극한으로 활용해야 한다 |

MPPI의 예측 제어는 로봇의 무게, 최대 속도 등을 고려해 미래를 예측하는 것이고, 확률적 시뮬레이션은 현실의 변수(노이즈)를 더해 가상 시나리오를 만드는 것이다. 하드웨어가 발전하면서 현업에서 사용되고 있다.

| 비교 | DWB | MPPI |
| --- | --- | --- |
| 예측 범위 | 짧은 미래 | 먼 미래 |
| 후보 생성 | 선속도·각속도 조합 | 노이즈를 더한 시뮬레이션 |
| 주행 | 급격한 변화에 급격히 조종해 버벅인다 | 가중 평균으로 부드럽게 주행한다 |

#### 4.2.12 MPPI Critic

Critic은 각 시나리오에 점수(cost)를 매기는 평가 기준이다.

| Critic | 감시 대상 |
| --- | --- |
| ConstraintCritic | 물리적 한계 (최대 속도, 가속도) |
| CostCritic | Costmap 기준 안전도 |
| GoalCritic | 최종 목적지까지의 거리 |
| GoalAngleCritic | 목적지 도착 시 로봇의 yaw 각도 |
| PathAlignCritic | Global Path와 일치하는 정도 |
| PathFollowCritic | Global Path와의 거리 |
| PathAngleCritic | Global Path의 waypoint 방향. 진행 방향을 선호하게 해서 너무 크게도, 너무 작게도 돌지 않게 한다 (Look-ahead 개념이 들어간다) |
| PreferForwardCritic | 전진 선호 유도 |

Critic에는 공통으로 weight와 power가 있다. 각 Critic이 계산한 값 $C$에 대해 비용은 다음과 같다.

$$
\text{cost} = w \cdot C^{P}
$$

| 항목 | `nav2_params.yaml` 이름 | 뜻 |
| --- | --- | --- |
| weight ($w$) | `cost_weight` | 이 Critic이 얼마나 중요한지 (0.0에서 20.0 정도) |
| power ($P$) | `cost_power` | 거듭제곱. 기본 1.0이며, 2.0이면 엄격하게, 3.0이면 매우 엄격하게 벌점을 준다 |

`offset_from_furthest`는 시뮬레이션한 궤적이 Global Path의 몇 번째 점까지 앞을 바라보고 평가할지를 정하는 값이다. 여러 Critic이 조합되어 하나의 주행 현상이 나타나므로, 파라미터를 조정할 때는 어떤 현상을 의도했는지 설명할 수 있어야 한다.

#### 4.2.13 Decision Making: FSM과 Behavior Tree

행동 단계에서는 상황에 따라 어떤 행동을 할지 정하는 효율적인 의사결정 구조가 필요하다.

| 구분 | FSM (Finite State Machine) | Behavior Tree |
| --- | --- | --- |
| 구조 | 그래프. State(상태)와 Transition(전이) | 트리. Node로 구성 |
| 적합한 경우 | 동작이 단순하고 순차적이며, 상태가 적고 서로 복잡하게 얽히지 않을 때 | 다양한 조건과 예외 처리가 복잡하게 얽혀 있을 때 |
| 특징 | 상태와 전이가 늘어날수록 복잡도가 기하급수적으로 증가한다 | 조건에 따라 동작을 유연하게 선택해 실행한다. 노드를 추가하거나 바꿔도 기존 로직에 주는 영향이 적다 |

Behavior Tree는 게임 NPC의 행동 양식에서 쓰이던 구조로, 로보틱스에서는 현실의 수많은 예외 상황과 조건을 다룰 때 사용한다. Nav2도 Behavior Tree로 동작한다.

**트리 용어**: Node, Root, Branch, Leaf, Parent/Child, Grandparent/Grandchild, Uncle/Nephew, Sibling처럼 족보식으로 부른다. Blackboard는 노드들이 함께 읽고 쓰는 공유 메모리(칠판)이다.

| 노드 종류 | 세부 종류 |
| --- | --- |
| 실행 노드 (Leaf) | Task/Action, Condition |
| 제어 노드 (Composite) | Selector, Sequence, Parallel |
| 제어 노드 (Decorator) | Inverter, Loop, Repeater, Succeeder, Failer |

모든 노드는 Success / Failure / Running 중 하나를 반환한다. 부모는 자식의 결과에 따라 다음 실행 흐름을 정하고, 결과는 부모로 전달(Bubble Up)된다. 트리는 Tick 단위로 평가되고 실행된다.

#### 4.2.14 Behavior Tree 제어 노드

| 노드 | 실행 순서 | Success | Failure | Running | 다음 Tick |
| --- | --- | --- | --- | --- | --- |
| Selector (= Fallback) | 왼쪽 → 오른쪽 | 하나라도 성공 | 전부 실패 | 하나라도 Running | Running Child부터 검사 (메모리 기반) |
| Sequence | 왼쪽 → 오른쪽 | 전부 성공 | 하나라도 실패 | 하나라도 Running | Running Child부터 검사 (메모리 기반) |
| Parallel | 모든 Child (순서 무관) | 성공한 Child 수 ≥ 성공 카운트 | 실패한 Child 수 ≥ 실패 카운트 | 두 조건을 모두 충족하지 않음 | 모든 Child 다시 실행·평가 (메모리 없음) |
| Reactive Fallback | 왼쪽 → 오른쪽 | 하나라도 성공 | 전부 실패 | 하나라도 Running | 모든 Child 다시 실행·평가 (메모리 없음) |
| Reactive Sequence | 왼쪽 → 오른쪽 | 전부 성공 | 하나라도 실패 | 하나라도 Running | 모든 Child 다시 실행·평가 (메모리 없음) |

- **Selector와 Fallback**: 같은 노드이다. 하나라도 성공하면 그 자리에서 멈추므로 "될 때까지 다음 방법을 시도"하는 구조이다.
- **메모리 기반과 Reactive**: 메모리 기반 노드는 Running이던 Child부터 이어서 실행한다. Reactive 노드는 매 Tick 처음부터 다시 평가하므로, 앞쪽 조건이 바뀌면 진행 중이던 행동을 바로 중단할 수 있다.
- **Pipeline Sequence**: Reactive Sequence와 같은 로직이지만, Running Child를 만나도 앞에서 이미 수행하던 작업을 계속 진행한다. 처리 지연(latency)이 있어도 파이프라인을 멈추지 않을 때 사용한다. 예를 들어 Camera Input [S] → Detection [R] → Action [–] 상태에서도 Camera Input은 멈추지 않고 계속 실행되며, 이후 Camera Input [R] → Detection [S] → Action [S]처럼 Detection이 끝나면 Action이 이어서 실행된다.
- **Recovery Node**: 자주 사용하며 Child가 2개로 제한된다. Child #1은 주 행동(예: 주행), Child #2는 실패했을 때의 회복 행동(예: 제자리 회전)이다. Child #1이 성공하면 Success, 회복 행동이 실패하거나 재시도 횟수를 넘으면 Failure를 반환한다.
- **Round Robin**: 일반 Selector/Sequence처럼 다음 Tick에서 Running Child부터 검사하고, Child가 Running이면 부모도 Running이다. 차이는 Child가 Success나 Failure를 반환하면 다음 Tick에서 다음 Child를 실행한다는 점이다. 모든 Child를 돌아가며 실행하는 데 의의가 있다.

#### 4.2.15 Behavior Tree 예시: 로봇청소기

![Behavior Tree 예시 (로봇청소기)](./images/behavior_tree_example.jpg)

이 트리는 로봇청소기의 행동을 표현한다. 배터리를 항상 먼저 확인해 30% 미만이면 충전기로 돌아가고, 배터리가 충분하면 명령받은 청소(Spot 청소 또는 General 청소)를 한다.

| 기호 | 뜻 |
| --- | --- |
| `P` (자식에 번호) | Priority. 번호 순서대로 실행하고, 성공한 자식이 나오면 멈춘다 (Fallback과 같은 방식) |
| `→` | Sequence |
| `≡` | Selector. 성공하는 자식 하나를 고른다 |
| 초록 상자 | Condition |
| 파란 오각형 | Task/Action |
| 주황 상자 | Blackboard 읽기·쓰기 (아래로 향하는 화살표는 저장, 위로 향하는 화살표는 읽기) |
| 마름모 `⊕` + 시간 | 시간 제한 Decorator. 자식을 정해진 시간(20초, 35초) 동안 실행한다 |
| 마름모 `↻` | 반복 Decorator. 자식이 실패할 때까지 반복한다 |

1. **우선순위 1 (충전 복귀)**: `BATTERY < 30` → `FIND HOME` → `GO HOME` → `DOCK`의 Sequence이다. `FIND HOME`은 찾은 경로를 Blackboard에 저장하고(`STORE HOME PATH`), `GO HOME`은 그 경로를 읽어(`RECALL HOME PATH`) 이동한다. 배터리가 충분하면 첫 Condition이 실패하므로 Sequence 전체가 실패하고 우선순위 2로 넘어간다.
2. **우선순위 2 (청소 명령, `≡`)**
   - **Spot 청소**: `SPOT` 명령이 있으면 `CLEAN SPOT`을 20초 동안 실행하고, `DONE SPOT`이 Blackboard의 Spot 명령을 지운다(`CLEAR SPOT`).
   - **General 청소**: `GENERAL CLEANING` 명령이 있으면 안쪽 `P`를 실행한다. 1순위는 먼지가 많은 곳(`DUSTY SPOT`)을 감지했을 때 `CLEAN SPOT`을 35초 동안 하는 것이고, 2순위는 `CLEAN FLOOR`를 실패할 때까지 반복하는 것이다. 끝나면 `DONE GENERAL`이 General 명령을 지운다(`CLEAR GENERAL`).
3. **우선순위 3**: 명령이 없으면 `DO NOTHING`을 실행한다.

이 트리에서 볼 수 있는 Behavior Tree의 특징은 다음과 같다.

- **우선순위로 예외 처리**: 매 Tick 루트부터 평가하므로, 청소 중에도 배터리가 30% 아래로 떨어지면 충전 복귀가 먼저 실행된다.
- **Blackboard로 데이터 공유**: `FIND HOME`이 저장한 경로를 `GO HOME`이 읽는 것처럼, 노드끼리 직접 연결되지 않아도 Blackboard로 데이터를 주고받는다.
- **Decorator로 재사용**: 시간 제한이나 반복은 Task를 고치지 않고 Decorator로 감싸서 만든다. 그래서 같은 `CLEAN SPOT`을 20초 청소와 35초 청소에 모두 사용한다.

---

## 5. 실습 내용 및 결과 분석

### 5.1 [7일차] SLAM 지도 작성과 저장 — `my_slam.launch.py`

- **사용 이론**: SLAM Cycle, Occupancy Grid Map, 지도 파일 형식
- **동작**: 하나의 launch 파일로 다섯 가지를 실행한다.

  | 순서 | 실행 대상 | 방법 |
  | --- | --- | --- |
  | 1 | 환경 변수 `TURTLEBOT3_MODEL=burger` | `SetEnvironmentVariable` |
  | 2 | Gazebo (`turtlebot3_world.launch.py`) | `IncludeLaunchDescription` |
  | 3 | `slam_toolbox` (`online_async_launch.py`) | `IncludeLaunchDescription` |
  | 4 | RViz (`~/.rviz2/example.rviz`) | `ExecuteProcess`로 `rviz2 -d` 실행 |
  | 5 | 주행 노드 (`3_lidar`의 `corner_escape_oa`) | `ExecuteProcess`로 새 터미널(`gnome-terminal`)에서 `ros2 run` 실행 |

  주행하며 지도를 완성한 뒤 `map_saver_cli`로 `world_map.pgm`, `world_map.yaml`을 저장했다.
- **결과 분석**
  - 장애물 회피 주행 노드가 스스로 돌아다니므로 키보드 조작 없이 지도가 그려진다.
  - 저장한 `world_map.yaml`의 `mode`는 `trinary`, `resolution`은 0.05 m이다. 확률값이 `occupied_thresh`(0.65)보다 크면 장애물, `free_thresh`(0.196)보다 작으면 빈 공간, 그 사이는 Unknown으로 저장되어 지도에는 세 가지 색만 나타난다.

### 5.2 [7일차] 저장한 지도로 위치 추정 — `nav2_bringup`

- **사용 이론**: AMCL, 대칭 구조에 의한 SLAM 실패, Lifecycle
- **동작**: `bringup_launch.py`에 저장한 지도를 넘겨 map_server와 AMCL, Nav2를 실행하고, RViz에서 2D Pose Estimate로 초기 위치를 지정했다.
- **결과 분석**
  - map_server는 지도를 한 번만 발행한다. RViz는 그보다 나중에 실행되었으므로, Map Display의 Durability를 기본값 Volatile에서 Transient Local로 바꿔야 이미 발행된 지도를 받아 표시한다. Transient Local은 발행자가 마지막 메시지를 보관했다가 나중에 들어온 구독자에게도 전달하는 설정이다.
  - 초기 위치를 지정하기 전에는 "Please set the initial pose" 메시지가 나온다. AMCL은 초기 위치 주변에 파티클을 뿌려 시작하기 때문이다.
  - 초기 위치를 실제와 반대편에 지정하면 파티클 필터가 로봇의 위치를 잡지 못했다. `turtlebot3_world`는 대칭 구조라서 반대편에서도 LiDAR 스캔이 비슷하게 보이므로, 잘못된 위치의 파티클도 높은 가중치를 받기 때문이다. 4.1.8의 대칭 구조 실패 원인을 확인한 결과이다.

### 5.3 [7일차] SLAM 실패 재현 — `random_motion.py`, LiDAR 노이즈

- **사용 이론**: SLAM이 실패하는 원인, 센서 노이즈
- **동작**
  - `random_motion.py`는 0.2초마다 선속도 0.3 m/s와 -2.5에서 1.8 rad/s 사이의 무작위 각속도를 `TwistStamped`로 `/cmd_vel`에 발행한다. 장애물은 고려하지 않는다.
  - `/opt`의 `model.sdf`에서 LiDAR의 가우시안 노이즈 `stddev`를 0.01에서 0.3으로 바꿔 실행했다.
- **결과 분석**
  - `random_motion`으로 주행하면 지도가 완전히 망가졌다. 고속 주행과 고속 회전, 벽 충돌이 모두 일어나서 스캔 사이의 이동량이 커지고 Odometry 오차가 쌓이기 때문이다. 각속도 범위가 음수 쪽으로 더 넓어 평균적으로 오른쪽(시계 방향)으로 더 많이 돈다.
  - `stddev`가 0.3이면 같은 벽까지의 거리도 매 측정마다 표준편차 0.3 m로 흔들린다. 벽 위치가 일정하지 않으므로 Scan Matching과 Occupancy 계산이 모두 불안정해진다.

### 5.4 [7일차] 커스텀 월드 — `6_gazebo`

- **사용 이론**: launch 파일 구조, `setup.py`의 `data_files`
- **동작**: `custom_world.world`를 `worlds` 폴더에 넣고, `turtlebot3_world.launch.py`를 복사한 `my_world.launch.py`에서 월드 경로만 `6_gazebo` 패키지의 `custom_world.world`로 바꿨다. `setup.py`의 `data_files`에 `launch`와 `worlds` 폴더를 등록했다.

  | 월드 구성 | 내용 |
  | --- | --- |
  | 기본 구조 | `turtlebot3_dqn_world` 모델 (`GZ_SIM_RESOURCE_PATH`에 `turtlebot3_gazebo/models`를 추가해 찾는다) |
  | 추가 장애물 | 상자 1개(0.7 × 0.7 × 0.5 m), 벽 4개, 원통 3개(그중 하나는 옆으로 눕힘) |
  | 로봇 시작 위치 | x = -2.0, y = -0.5 |

- **결과 분석**
  - 월드 파일만 바꾸고 로봇 생성과 bridge는 원본 launch 파일을 그대로 불러오므로, 적은 수정으로 새 환경을 만들 수 있다.
  - `get_package_share_directory('6_gazebo')`는 설치 폴더를 가리키므로, `setup.py`에 `worlds` 폴더를 등록하지 않으면 월드 파일을 찾지 못한다.

### 5.5 [7일차] EKF 센서 융합 — `7_sensor_fusion`

- **사용 이론**: Sensor Fusion, EKF, `ekf.yaml` 해석, TF
- **동작**
  - `robot_localization` 패키지의 `params/ekf.yaml`을 `config` 폴더로 복사하고, odom과 IMU를 융합하도록 내용을 바꿨다(4.1.12).
  - `my_slam.launch.py`를 바탕으로 `sensor_fusion_slam.launch.py`를 만들고, `ekf.yaml`을 읽는 `robot_localization`의 `ekf_node`를 추가해 `LaunchDescription`에 넣었다.
  - IMU 데이터가 발행되도록 `/opt`의 `model.sdf`에서 IMU 센서에 `gz_frame_id`와 IMU 시스템 플러그인(`gz-sim-imu-system`)을 추가했다.
- **결과 분석**
  - 이 구성에서는 RViz에 지도가 표시되지 않았다.
  - `ekf.yaml`의 `publish_tf: true`는 EKF가 `odom → base_footprint`를 발행한다는 뜻이다. 그런데 Gazebo의 DiffDrive 플러그인도 같은 변환을 발행하고 bridge가 이를 `/tf`로 전달한다. 하나의 변환을 두 곳에서 발행하면 TF 트리가 충돌한다. 이를 막으려면 `model.sdf`의 DiffDrive에 `publish_odom_tf`를 `false`로 넣고, bridge yaml의 `tf` 항목을 주석 처리해야 한다.
  - launch 파일의 `ekf_node`에는 `use_sim_time`이 지정되어 있지 않다. 다른 노드는 시뮬레이션 시간을 쓰는데 EKF만 실제 시간으로 TF를 발행하면 시각이 맞지 않는다.
  - 위 두 가지가 지도가 표시되지 않은 원인으로 생각되며, 6장에 개선 방향을 정리했다.

### 5.6 [7일차] Scan Matching 보정 주기 조정 — `mapper_params_online_async.yaml`

- **사용 이론**: SLAM Cycle, Scan-to-Map 매칭
- **동작**: `slam_toolbox`가 새 스캔으로 위치를 보정하는 조건을 바꿨다.

  | 파라미터 | 기본값 | 변경값 | 뜻 |
  | --- | --- | --- | --- |
  | `minimum_time_interval` | 0.5 | 0.1 | 스캔을 처리하는 최소 시간 간격 (초) |
  | `minimum_travel_distance` | 0.5 | 0.05 | 스캔을 처리하기 위한 최소 이동 거리 (m) |
  | `minimum_travel_heading` | 0.5 | 0.05 | 스캔을 처리하기 위한 최소 회전량 (rad) |

- **결과 분석**
  - 기본값에서는 로봇이 0.5 m 이상 이동하거나 약 29°(0.5 rad) 이상 회전해야 Scan Matching으로 위치를 보정한다. 그 사이에는 Odometry만 믿으므로, 바퀴가 헛돌 때 생기는 오차가 그대로 지도에 들어간다.
  - 변경값에서는 5 cm 이동이나 약 3°(0.05 rad) 회전마다 LiDAR가 위치를 보정한다. LiDAR가 빠른 주기로 Odometry의 오차를 바로잡아 주므로 지도가 덜 망가진다. 대신 Scan Matching 횟수가 늘어 연산량이 많아진다.
  - 시뮬레이션 LiDAR의 `update_rate`는 5 Hz이므로, 실제 보정은 0.2초에 한 번보다 자주 일어날 수 없다.

### 5.7 [7일차] 설정 파일 패키지화 — `8_custom_config`

- **사용 이론**: 설정 파일 관리, launch 파일 구조, `glob`, Lifecycle
- **동작**: 7일차에 사용한 launch, config, models 파일을 하나의 패키지로 모으고, 헷갈리지 않도록 이름을 바꿨다. launch 파일 안의 경로도 이 패키지를 가리키도록 수정했다. 센서 융합은 이 패키지의 실행 구성에서 제외했다.

  **파일별 출처와 변경 내용**

  | 패키지 안 파일 | 원래 파일 (위치) | 바꾼 내용 |
  | --- | --- | --- |
  | `launch/custom_slam.launch.py` | `my_slam.launch.py` (`5_slam/launch`) | Gazebo와 SLAM을 이 패키지의 launch 파일로 불러오도록 변경 |
  | `launch/my_world_edit.launch.py` | `turtlebot3_world.launch.py` (`turtlebot3_gazebo/launch`), `6_gazebo`의 `my_world.launch.py`를 거쳐 복사 | 월드를 `6_gazebo`의 `custom_world.world`로, 로봇 생성을 이 패키지의 `spawn_my_burger.launch.py`로 변경 |
  | `launch/spawn_my_burger.launch.py` | `spawn_turtlebot3.launch.py` (`turtlebot3_gazebo/launch`) | `model.sdf` 경로를 이 패키지의 `models`로 변경 |
  | `launch/online_async_custom.launch.py` | `online_async_launch.py` (`slam_toolbox/launch`) | 기본 파라미터 파일을 이 패키지의 `config`로 변경 |
  | `config/mapper_params_online_async.yaml` | 같은 이름 (`slam_toolbox/config`) | Scan Matching 주기 3개 값 변경 (5.6) |
  | `config/turtlebot3_burger_bridge.yaml` | 같은 이름 (`turtlebot3_gazebo/params`) | 변경 없음 (복사본) |
  | `config/ekf.yaml` | `7_sensor_fusion/config/ekf.yaml` | 변경 없음 (복사본) |
  | `models/turtlebot3_burger/` | 같은 이름 (`turtlebot3_gazebo/models`) | 변경 없음 (`stddev` 0.01) |

  원본 위치는 모두 `/opt/ros/jazzy/share/` 아래이다.

  **실행 시 파일 연결 구조**

  ```
  custom_slam.launch.py
  ├─ TURTLEBOT3_MODEL=burger 설정
  ├─ my_world_edit.launch.py
  │   ├─ gz_sim.launch.py (ros_gz_sim) ← 6_gazebo/worlds/custom_world.world
  │   ├─ robot_state_publisher.launch.py (turtlebot3_gazebo 원본)
  │   ├─ spawn_my_burger.launch.py (x = -2.0, y = -0.5 전달)
  │   │   ├─ ros_gz_sim create        ← 8_custom_config/models/turtlebot3_burger/model.sdf
  │   │   └─ ros_gz_bridge            ← turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml (원본)
  │   └─ GZ_SIM_RESOURCE_PATH에 turtlebot3_gazebo/models 추가
  ├─ online_async_custom.launch.py
  │   └─ async_slam_toolbox_node (Configure → Activate 자동 전이)
  │        ← 8_custom_config/config/mapper_params_online_async.yaml
  ├─ rviz2 -d ~/.rviz2/example.rviz
  └─ 새 터미널: ros2 run 3_lidar corner_escape_oa
  ```

- **결과 분석**
  - 로봇 모델과 SLAM 파라미터는 패키지 안의 파일을 읽으므로, `/opt`를 수정하지 않아도 Scan Matching 주기를 바꾼 설정으로 SLAM이 실행된다. `/opt`의 파일이 원상복구되거나 갱신되어도 영향을 받지 않는다.
  - bridge 설정은 원본(`turtlebot3_gazebo/params`)을 그대로 읽는다. 패키지 안의 `turtlebot3_burger_bridge.yaml`은 원본과 내용이 같은 복사본이고, 실행 중에는 읽히지 않는다.
  - `setup.py`에서 `glob('config/*.yaml')`을 쓰므로, 실행에 쓰이지 않는 `ekf.yaml`과 bridge 복사본도 설치 폴더에 함께 들어간다. 4.1.13에서 정리한 `glob`의 단점이 실제로 나타난 예이다.

### 5.8 [8일차] Nav2 자율주행 — `9_navigation`

- **사용 이론**: Nav2 Action Server, Lifecycle, AMCL, Behavior Tree
- **동작**
  - `8_custom_config`의 월드 launch 파일을 바탕으로 `my_nav_world.launch.py`, `spawn_my_burger_edit.launch.py`를 만들었다. 이번에는 bridge 설정도 패키지 안의 `config/turtlebot3_burger_bridge.yaml`을 읽도록 연결했다.
  - bridge 설정에서 `cmd_vel`의 ROS 타입을 `TwistStamped`에서 `Twist`로 바꿨다.
  - `nav2_bringup`과 함께 실행하고, RViz에서 2D Goal Pose로 목적지를 지정했다.
- **결과 분석**
  - 처음에는 목적지를 지정해도 로봇이 움직이지 않았다. `ros2 topic info /cmd_vel -v`로 확인하니 Nav2가 발행하는 메시지 타입(`Twist`)과 bridge가 받는 타입(`TwistStamped`)이 일치하지 않았다. 원본 bridge 파일을 고치지 않고 이 패키지의 bridge 파일만 `Twist`로 바꿔 해결했다. 이 패키지를 만든 이유이다.
  - 주행 중 로봇을 다른 위치로 옮겨(납치) 실행해도 회복 과정을 거쳤다. 로그에서 `bt_navigator`가 실패를 알리고, `behavior_server`가 제자리 회전(spin) 같은 회복 행동을 수행한 뒤 다시 경로를 계획하는 것을 확인했다. BT Navigator가 실패를 감지하면 Behavior Server에 Recovery를 명령하는 구조(4.2.1)이다.

### 5.9 [8일차] Costmap 확인과 파라미터 조정 — `10_costmap`

- **사용 이론**: Costmap, Cost Value, Costmap Layers, Global/Local Costmap
- **동작**
  - `nav2_bringup/launch/bringup_launch.py`를 `nav_bringup_costmap.launch.py`로, `nav2_bringup/params/nav2_params.yaml`을 `config/nav2_params.yaml`로 복사했다. launch 파일에 `bringup_dir2`(이 패키지의 설치 폴더)를 추가하고, `params_file` 기본값을 이 패키지의 `nav2_params.yaml`로 바꿨다. Localization과 Navigation launch 파일은 원본 `nav2_bringup`에서 불러오며, 이 패키지의 파라미터 파일을 넘긴다.
  - RViz에 Global Costmap(`costmap`, `obstacle_layer`, `static_layer`, footprint `Polygon`)과 Local Costmap(`costmap`, `voxel_layer`, footprint `Polygon`, `PointCloud2`)을 추가하고, 설정을 `global_costmap.rviz`로 저장했다.
  - `ros2 param set`으로 Global Costmap의 `robot_radius`와 `inflation_layer.inflation_radius`를 바꿔 보고, `robot_radius`는 `nav2_params.yaml`에 0.5로 적었다.

  `nav2_params.yaml`은 Nav2의 모든 서버 파라미터를 한 파일에 담고 있다. 주요 구성은 다음과 같다.

  | 항목 | 내용 |
  | --- | --- |
  | `amcl` | 파티클 필터 Localization 파라미터 (이번 실습에서는 바꾸지 않음) |
  | `bt_navigator` | 전체 총괄. 어떤 Behavior Tree로 Navigation을 수행할지 정한다 |
  | `controller_server` | 실제 제어. Local Planner(MPPI, `FollowPath`)와 Critic 설정 |
  | `local_costmap`, `global_costmap` | 각 Costmap의 크기, 주기, Layer, `robot_radius`, Inflation 설정 |
  | `planner_server` | Global Planner(`NavfnPlanner`) 설정. `use_astar`로 다익스트라와 A*를 전환한다 |
  | `behavior_server` | Recovery 행동(`spin`, `backup`, `drive_on_heading`, `assisted_teleop`, `wait`) 설정 |

  | 파라미터 | Global Costmap | Local Costmap |
  | --- | --- | --- |
  | 기준 프레임 (`global_frame`) | `map` | `odom` (rolling window, 3 × 3 m) |
  | 갱신 / 발행 주기 | 1.0 / 1.0 Hz | 5.0 / 2.0 Hz |
  | Layer | static, obstacle, inflation | voxel, inflation |
  | `resolution` | 0.05 m | 0.05 m |
  | `robot_radius` | 0.5 (기본 0.22에서 변경) | 0.22 |
  | `inflation_radius` | 0.7 | 0.70 |
  | `cost_scaling_factor` | 3.0 | 3.0 |

- **결과 분석**
  - Static Layer는 저장한 지도만 사용하므로, Gazebo에 새로 놓은 장애물은 나타나지 않았다. Obstacle Layer와 Costmap에서는 LiDAR로 감지한 새 장애물이 표시되었다.
  - `robot_radius`를 0.5로 키우면 벽에서 0.5 m 안쪽이 모두 내접 장애물(253)이 된다. `inflation_radius`가 0.7이므로, 비용이 서서히 줄어드는 팽창 구역(1에서 252)은 0.5 m에서 0.7 m 사이의 0.2 m만 남는다. `robot_radius`를 `inflation_radius`에 가깝게 키울수록 팽창 구역이 줄어들고, 같아지면 사라진다.
  - `robot_radius` 0.5는 실제 반지름(약 0.105 m)의 약 5배이다. 경로가 벽에서 더 멀리 떨어지지만, 폭이 1 m보다 좁은 통로는 로봇 중심이 지나갈 수 없는 곳으로 처리되어 경로 계획에서 막힌다.
  - Local Costmap은 로봇 주변 3 × 3 m만 계산하므로 로봇을 따라 움직인다. `PointCloud2`(`/local_costmap/clearing_endpoints`)는 Voxel Layer가 clearing에 사용한 레이저의 끝점을 보여 준다.

### 5.10 [8일차] 다익스트라와 A* — `dijkstra_astar.py`

- **사용 이론**: Global Planner, 다익스트라, A*, 휴리스틱
- **동작**: 8 × 10 격자 지도(0: 빈 공간, 1: 벽)에서 시작 노드 (0, 0)부터 목표 노드 (5, 4)까지의 경로를 두 알고리즘으로 찾는다. 상하좌우로 한 칸씩 이동하고, 한 칸의 이동 비용은 1이다.

  **코드 구성**

  | 구성 | 역할 |
  | --- | --- |
  | `GRID_MAP`, `START`, `GOAL` | 격자 지도, 시작 노드, 목표 노드 (행, 열) |
  | `draw_path()` | 지도 위에 시작(`S`), 목표(`G`), 경로(`*`), 벽(`#`), 빈 공간(`.`)을 출력한다 |
  | `measure_time()` | `time.perf_counter()`로 알고리즘을 한 번 실행하는 데 걸린 시간을 잰다 |
  | `dijkstra()` | $f(n) = g(n)$ 기준으로 경로를 찾는다 |
  | `heuristic()` | 두 노드 사이의 Manhattan 거리 $h(n)$을 계산한다 |
  | `astar()` | $f(n) = g(n) + h(n)$ 기준으로 경로를 찾는다 |

  | 변수 | 뜻 |
  | --- | --- |
  | `oheap` | Open Set. 탐색할 후보 노드를 (비용, 노드) 형태로 담는 Heap |
  | `closed_set` | Closed Set. 탐색이 끝난 노드 집합 |
  | `g_score` | 시작 노드에서 각 노드까지의 실제 이동 비용 $g(n)$ |
  | `f_score` | A*에서 각 노드의 전체 예상 비용 $f(n)$ |
  | `came_from` | 각 노드에 어느 노드를 거쳐 왔는지(부모 노드) 기록. 최종 경로 역추적에 사용 |
  | `neighbors` | 상하좌우 이동 방향 `(0, 1)`, `(0, -1)`, `(1, 0)`, `(-1, 0)` |

  **탐색 과정** (두 알고리즘이 같고, Heap에 넣는 비용만 다르다)

  1. 시작 노드의 $g$를 0으로 두고 Open Set(`oheap`)에 넣는다.
  2. `heapq.heappop()`으로 Open Set에서 비용이 가장 작은 노드를 꺼낸다. 다익스트라는 $g(n)$, A*는 $f(n)$이 가장 작은 노드이다.
  3. 꺼낸 노드가 목표이면 `came_from`을 따라 시작 노드까지 거슬러 올라가며 경로를 모으고, `[::-1]`로 뒤집어 시작 → 목표 순서의 경로와 탐색한 노드 수(`len(closed_set)`)를 반환한다.
  4. 목표가 아니면 현재 노드를 Closed Set에 넣는다.
  5. 상하좌우 이웃 노드(`current[0] + i, current[1] + j`)마다 이동 비용 `g_score[current] + 1`을 계산한다. 지도 범위를 벗어나거나, 벽이거나, 이미 탐색한 노드는 건너뛴다.
  6. 계산한 비용이 그 이웃의 기존 $g$보다 작으면 더 좋은 경로를 찾은 것이므로 `came_from`과 `g_score`를 갱신하고 Open Set에 넣는다. A*는 이때 $f = g + h$를 계산해 `f_score`에 저장하고, 이 값으로 Heap에 넣는다.
  7. Open Set이 빌 때까지 목표를 찾지 못하면 `False`를 반환한다.

  `heapq`는 가장 작은 값을 먼저 꺼내는 Heap이므로, 매번 비용이 가장 작은 노드부터 탐색하게 된다.
- **실행 결과**

  ![다익스트라와 A* 실행 결과](./images/dijkstra_astar.png)

  | 구분 | 경로 길이 | 탐색한 노드 수 |
  | --- | --- | --- |
  | 다익스트라 | 13칸 | 45개 |
  | A* | 13칸 | 32개 |

- **결과 분석**
  - 두 알고리즘 모두 같은 13칸짜리 경로(`S`에서 아래로 내려가 맨 아래 줄을 지나 `G`가 있는 칸으로 들어가는 경로)를 찾았다. 목표 노드가 있는 공간이 벽으로 둘러싸여 있어 아래쪽 (6, 4)로만 들어갈 수 있기 때문이다.
  - 지도의 빈 칸은 56개인데, 다익스트라는 그중 45개를 탐색했고 A\*는 32개만 탐색했다. 다익스트라는 목표 방향과 관계없이 비용이 같은 노드를 모두 넓게 탐색하지만, A\*는 휴리스틱 $h(n)$으로 목표에 가까운 노드를 먼저 꺼내므로 탐색 범위가 좁다.
  - 상하좌우 이동에서 Manhattan 거리는 실제 남은 비용보다 크지 않으므로, A*도 다익스트라와 같은 최단 경로를 찾았다.
  - 실행 시간은 실행할 때마다 조금씩 달라지지만, 탐색한 노드 수가 적은 A*가 대체로 더 짧다. 지도가 작아 차이가 작지만, 지도가 커질수록 탐색 노드 수의 차이가 연산량과 메모리 차이로 커진다.

### 5.11 [8일차] Path와 Trajectory 시각화, MPPI 파라미터 — `global_costmap.rviz`, `nav2_params.yaml`

- **사용 이론**: Path와 Trajectory, Local Planner, MPPI, MPPI Critic
- **동작**: RViz에 Path Display 3개를 추가해 Topic을 `/plan`, `/transformed_global_plan`, `/optimal_trajectory`로 지정했다. `nav2_params.yaml`의 `controller_server`에서 MPPI Controller(`FollowPath`)의 설정을 확인했다.

  | 파라미터 | 값 | 뜻 |
  | --- | --- | --- |
  | `controller_frequency` | 20.0 | 20 Hz로 속도 명령 계산 |
  | `batch_size` | 2000 | 한 번에 시뮬레이션하는 시나리오 수 |
  | `time_steps` | 56 | 시나리오 하나의 예측 단계 수 |
  | `model_dt` | 0.05 | 예측 한 단계의 시간 간격 (초) |
  | `vx_max`, `vx_min`, `wz_max` | 0.5, -0.35, 1.9 | 최대 전진·후진 속도(m/s), 최대 각속도(rad/s) |

  | Critic | `cost_weight` | `cost_power` | `offset_from_furthest` |
  | --- | --- | --- | --- |
  | ConstraintCritic | 4.0 | 1 | |
  | CostCritic | 3.81 | 1 | |
  | GoalCritic | 5.0 | 1 | |
  | GoalAngleCritic | 3.0 | 1 | |
  | PathAlignCritic | 14.0 | 1 | 20 |
  | PathFollowCritic | 5.0 | 1 | 5 |
  | PathAngleCritic | 2.0 | 1 | 4 |
  | PreferForwardCritic | 5.0 | 1 | |

- **결과 분석**
  - MPPI는 시나리오 하나마다 $56 \times 0.05 = 2.8$초 뒤까지 예측하고, 이런 시나리오 2000개를 매 주기(0.05초, 20 Hz)마다 평가한다. DWB보다 먼 미래를 보고, 많은 시나리오를 가중 평균하므로 부드럽게 주행한다.
  - `/plan`은 지도 전체의 Global Path이고, `/transformed_global_plan`은 그중 Local Costmap 범위 안의 부분이다. `/optimal_trajectory`는 Critic 점수로 고른 예측 궤적이므로, 장애물이나 회전 제약이 있으면 Global Path와 다를 수 있다. Local Planner가 Global Path를 반드시 그대로 따르지는 않는다.
  - PathAlignCritic의 weight가 14.0으로 가장 크므로, 기본 설정은 Global Path와 일치하도록 주행하는 것을 가장 중요하게 본다. 모든 `cost_power`가 1이므로 벌점은 Critic 값에 비례해 커진다.

---

## 6. 한계점 및 개선 방향

1. **센서 융합 미완성**: `7_sensor_fusion`은 지도가 표시되지 않았다. `model.sdf`의 DiffDrive에 `publish_odom_tf`를 `false`로 넣고 bridge yaml의 `tf` 항목을 주석 처리해 `odom → base_footprint`를 EKF만 발행하게 해야 한다. 또 `ekf_node`의 parameters에 `{'use_sim_time': True}`를 추가해 시뮬레이션 시간에 맞춰야 한다.
2. **패키지 밖 파일 의존**: `8_custom_config`는 월드(`6_gazebo`), RViz 설정(`~/.rviz2/example.rviz`), 주행 노드(`3_lidar`), bridge 설정(`turtlebot3_gazebo` 원본)을 패키지 밖에서 읽는다. 다른 환경에서 실행하려면 이 파일들이 모두 같은 위치에 있어야 한다. 월드와 RViz 설정도 패키지 안으로 옮기면 독립적으로 실행할 수 있다.
3. **`glob`으로 불필요한 파일 설치**: `8_custom_config`의 `glob('config/*.yaml')` 때문에 쓰지 않는 `ekf.yaml`도 설치된다. 쓰지 않는 파일을 지우거나, 필요한 파일 이름만 적는 방식으로 바꾸면 어떤 설정이 쓰이는지 명확해진다.
4. **`cmd_vel` 타입 차이**: `9_navigation`의 bridge는 `Twist`를 받으므로, `TwistStamped`를 발행하는 `3_lidar`의 주행 노드와는 함께 쓸 수 없다. 사용할 노드에 맞춰 월드 패키지를 골라야 한다.
5. **큰 `robot_radius`**: Global Costmap의 `robot_radius` 0.5는 실제 반지름의 약 5배라 좁은 통로를 지나지 못할 수 있다. 실제 크기에 가까운 값과 `inflation_radius`, `cost_scaling_factor`를 함께 조정해 안전 거리와 통과 가능한 통로 폭 사이의 균형을 맞춰야 한다.
6. **일시적인 파라미터 변경**: `ros2 param set`으로 바꾼 값은 노드가 꺼지면 사라진다. 실험으로 정한 값은 `nav2_params.yaml`에 적어야 재현할 수 있다. `inflation_radius`는 터미널에서만 바꿔 보았으므로 yaml에는 기본값(0.7)이 남아 있다.
