# 5·6일차 (261128 ~ 261129) LiDAR, Odometry, TF, SLAM과 위치 추정

5일차에는 피지컬 AI와 자율 이동 로봇의 인지·계획·행동 흐름, 자율주행에 쓰이는 센서와 LiDAR 데이터 구조를 배웠다. Gazebo 시뮬레이션과 RViz로 TurtleBot3의 LaserScan을 확인하고, LiDAR 기반 장애물 회피 주행 코드 3개(`simple_oa`, `simple_yaw_oa`, `corner_escape_oa`)를 작성했다. 또한 Odometry와 Pose, 오일러 각과 쿼터니언, 좌표계 변환 시스템인 TF를 배웠다.
6일차에는 TF를 직접 발행하고 받아 보는 실습(`4_transform`)으로 LiDAR 거리를 좌표로 바꾸고 다른 좌표계로 변환했다. 이어서 SLAM의 개념과 Localization 방법(스캔 매칭과 ICP, 칼만 필터, 파티클 필터, AMCL)을 배우고, `slam_toolbox`로 SLAM이 동작할 때의 TF 트리를 확인했다.

---

## 1. 파일 구조

```
Robotics-202136021/
├── 261128/                                      # 5일차
│   └── 3_lidar/                                 # ament_python 패키지
│       ├── package.xml
│       ├── setup.py                             # 실행 명령 3개 등록
│       ├── setup.cfg
│       ├── resource/3_lidar
│       ├── test/
│       └── 3_lidar/
│           ├── simple_oa.py                     # 앞이 막히면 더 넓은 쪽으로 회전
│           ├── simple_yaw_oa.py                 # odom의 yaw로 30°씩 회전 (State Machine)
│           └── corner_escape_oa.py              # 회전 방향을 고정해 코너 탈출
└── 261129/                                      # 6일차
    ├── README.md                                # 5·6일차 정리 문서 (이 파일)
    ├── frames_2026-11-29_16.22.37.pdf           # SLAM 실행 중 view_frames로 만든 TF 트리
    └── 4_transform/                             # ament_python 패키지
        ├── package.xml
        ├── setup.py                             # 실행 명령 5개 등록
        ├── setup.cfg
        ├── resource/4_transform
        ├── test/
        └── 4_transform/
            ├── tf_static.py                     # hello_base_link → hello_laser, hello_imu 고정 TF 발행
            ├── tf_dynamic.py                    # hello_odom → hello_base_link 동적 TF 발행 (원 운동)
            ├── tf_listener.py                   # hello_base_link 원점을 hello_laser 기준으로 변환
            ├── tf_listener_laser.py             # /scan 거리 → 좌표 → hello_base_link 기준으로 변환
            └── lidar_mapper.py                  # /scan 점을 hello_odom 절대 좌표로 누적해 마커로 발행
```

- 각 날짜 폴더는 실습 당시 `~/robot_navigation/colcon_ws/src/` 안에 있던 패키지를 그대로 옮긴 것이다. `build/`, `install/`, `log/`는 빌드할 때 생성되는 폴더이므로 저장소에 포함하지 않았다.

---

## 2. 개발 환경 및 의존성

| 구분 | 내용 |
| --- | --- |
| 운영체제 | Ubuntu 24.04 |
| ROS2 | Jazzy |
| 언어 | Python 3 (rclpy) |
| 빌드 도구 | colcon |
| 통신 미들웨어 | CycloneDDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`) |
| ROS_DOMAIN_ID | 11 (수업에서 부여받은 값, 6일차 TF 실습 중에는 주어진 값으로 변경) |
| 시뮬레이션 | Gazebo (`ros-jazzy-ros-gz`), TurtleBot3 burger (`TURTLEBOT3_MODEL=burger`) |
| 시각화 | RViz2 |
| ROS 패키지 | `rclpy`, `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `visualization_msgs`, `tf2_ros`, `tf2_geometry_msgs`, `tf_transformations`, `tf2_tools`, `slam_toolbox`, `turtlebot3_gazebo`, `turtlebot3_teleop` |
| Python 라이브러리 | `math` (표준 라이브러리) |

---

## 3. 실행 방법

### 3.1 ROS2 환경 설정

터미널을 열 때마다 필요한 ROS2 설정과 TurtleBot3 모델 설정을 `~/.bashrc`에 등록한다. `>>`는 파일 끝에 한 줄을 추가하므로, 등록 전에 `grep -n -e ros -e TURTLEBOT3 ~/.bashrc`로 이미 있는지 확인한다.

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc
echo "export ROS_DOMAIN_ID=11" >> ~/.bashrc
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
echo "source ~/robot_navigation/colcon_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

시뮬레이션, TF, SLAM 관련 패키지를 설치한다.

```bash
sudo apt update
sudo apt install ros-jazzy-tf2-ros ros-jazzy-tf-transformations \
                 ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-description ros-jazzy-turtlebot3-teleop \
                 ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-slam-toolbox
```

### 3.2 워크스페이스 구성 및 빌드

```bash
git clone https://github.com/SungYeopLim/Robotics-202136021.git
mkdir -p ~/robot_navigation/colcon_ws/src
cp -r Robotics-202136021/261128/3_lidar ~/robot_navigation/colcon_ws/src/
cp -r Robotics-202136021/261129/4_transform ~/robot_navigation/colcon_ws/src/

cd ~/robot_navigation/colcon_ws
colcon build --packages-select 3_lidar 4_transform
source install/setup.bash
```

- 빌드는 항상 워크스페이스 최상위(`colcon_ws`)에서 한다.
- 코드나 `setup.py`를 수정하면 다시 빌드하고 `source install/setup.bash`를 실행해야 바뀐 내용이 반영된다.

### 3.3 [5일차] Gazebo 시뮬레이션과 RViz

```bash
# 터미널 1: 시뮬레이션 월드 실행
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# 터미널 2: 키보드로 로봇 조종
ros2 run turtlebot3_teleop teleop_keyboard
# 터미널 3: 시각화
rviz2
```

RViz에서는 다음 순서로 설정한다.

1. Global Options의 Fixed Frame을 `base_footprint`로 바꾼다. 기본값 `map`은 SLAM을 실행하기 전에는 없는 프레임이라 에러가 난다.
2. Add → RobotModel을 추가하고 Description Source를 Topic, Description Topic을 `/robot_description`으로 지정한다.
3. Add → LaserScan을 추가하고 Topic을 `/scan`, Reliability를 Best Effort로 지정한다.

센서 데이터는 터미널에서도 확인할 수 있다.

```bash
ros2 topic echo /scan
ros2 topic echo /odom
ros2 topic info /cmd_vel -v     # 메시지 타입(TwistStamped)과 QoS 확인
```

로봇이 사라지거나 시뮬레이션이 꼬였을 때는 아래 명령으로 Gazebo를 모두 종료하고 다시 실행한다.

```bash
pkill -9 gz
pkill -9 gz_sim
pkill -9 ruby
```

### 3.4 [5일차] 장애물 회피 주행 (`3_lidar`)

Gazebo를 실행한 상태에서 셋 중 하나를 실행한다. 세 노드 모두 `/cmd_vel`을 발행하므로 동시에 실행하지 않는다.

```bash
ros2 run 3_lidar simple_oa
ros2 run 3_lidar simple_yaw_oa
ros2 run 3_lidar corner_escape_oa
```

### 3.5 [6일차] TF 발행과 변환 (`4_transform`)

`ROS_DOMAIN_ID`는 주어진 값으로 변경하며 실행한다.

```bash
export ROS_DOMAIN_ID=91          # 주어진 값 (모든 터미널에서 같게)
```

```bash
# 터미널 1: 고정 TF
ros2 run 4_transform tf_static
# 터미널 2: 동적 TF
ros2 run 4_transform tf_dynamic
# 터미널 3: hello_base_link 원점을 hello_laser 기준으로 변환
ros2 run 4_transform tf_listener
```

`/scan` 거리를 좌표로 바꾸는 실습은 `/scan`이 발행되는 상태에서 실행한다.

```bash
ros2 run 4_transform tf_listener_laser
```

### 3.6 [6일차] LiDAR 점 누적 (`lidar_mapper`)

`tf_static`, `tf_dynamic`이 실행 중이고 `/scan`이 발행되는 상태에서 실행한다.

```bash
ros2 run 4_transform lidar_mapper
rviz2
```

RViz에서 Fixed Frame을 `hello_odom`으로 바꾸고, Add → By topic → `/lidar_points`(MarkerArray)를 추가하면 누적된 점이 빨간 구로 표시된다. TF 프레임은 Add → TF로 함께 볼 수 있다.

### 3.7 [6일차] SLAM 관찰과 TF 트리

```bash
# 터미널 1
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# 터미널 2
ros2 launch slam_toolbox online_async_launch.py
# 터미널 3
ros2 run turtlebot3_teleop teleop_keyboard
# 터미널 4: RViz에서 Fixed Frame을 map으로 바꾸고 Map(/map), LaserScan, RobotModel 추가
rviz2
# 터미널 5: 현재 TF 트리를 PDF로 저장
ros2 run tf2_tools view_frames
```

`view_frames`를 실행한 폴더에 `frames_<날짜_시각>.pdf`가 생성된다.

---

## 4. 이론적 배경

### 4.1 5일차 (261128)

#### 4.1.1 피지컬 AI와 자율 이동 로봇 (AMR)

피지컬 AI는 몸체를 가지고 실제 세계에서 움직이는 AI이다. 형태에 따라 다음과 같이 나눌 수 있다.

- 휴머노이드형
- 자율주행차형
- 드론형
- 무인 운반차(AGV) 및 자율 이동 로봇(AMR)형

이 수업에서 다루는 자율 이동 로봇(AMR, Autonomous Mobile Robot)의 특징은 다음과 같다.

- 실시간으로 환경을 인식하고, 장애물을 회피하며, 최적 경로를 생성한다.
- AI, 컴퓨터 비전, LiDAR 등과 결합해 인식, 판단, 제어 기능을 고도화한다.
- 공장, 물류센터, 건설현장, 병원, 공항, 캠퍼스 등 다양한 현장에서 활용된다.
- 사람 작업자와 같은 공간에서 안전하게 상호작용하며 협업한다.

로보틱스의 현재 발달 수준을 보여 주는 대표적인 예가 고급 로봇청소기이다. 계단 오르기, 물건 집기 같은 기능이 나오고 있지만, 아직 배터리가 2시간 넘게 가는 로봇은 많지 않다. 로봇청소기에는 개인정보 문제 때문에 카메라 대신 LiDAR가 주로 쓰인다.

#### 4.1.2 로봇 자율주행 흐름: 인지, 계획, 행동

로봇 자율주행의 고수준 판단은 다음 세 단계로 이루어진다.

```
인지 (데이터 수집, 분석)  →  계획 (목표, 경로 계획)  →  행동 (동작 제어)
```

| 단계 | 하는 일 |
| --- | --- |
| 인지 | 다양한 센서로 환경 데이터를 수집하고, 전처리와 특징 추출을 거쳐 주변 환경과 객체를 인식한다. 로봇 자신의 위치와 주변 상태를 추정한다 |
| 계획 | 인지한 정보를 바탕으로 현재 상황을 판단하고, 목표 지점과 그곳까지 가는 경로를 정한다 |
| 행동 | 계획한 경로에 따라 이동 명령을 만들고, 로봇의 속도와 방향을 제어한다. 주행 중 위치와 자세를 실시간으로 보정하고, 상황이 바뀌면 동작을 바꾼다 |

로봇은 사람처럼 감각이나 중력, 관성을 느끼지 못한다. 로봇이 이동하는 것은 사람이 눈을 가리고 이동하는 것과 같아서, 센서로 얻은 데이터만으로 자신의 위치와 주변을 알아내야 한다. 그래서 인지 단계에서 로봇이 자신이 어디에 있는지 아는 것이 가장 중요하다.

#### 4.1.3 자율주행에 쓰이는 센서

| 센서 | 측정하는 것 | 장점 | 단점 |
| --- | --- | --- | --- |
| 카메라 | 영상 | 대부분의 로봇에서 사용하며 정보량이 매우 많다 | 처리할 데이터가 많다. 스테레오(이중) 카메라로 거리를 구하면 오차가 크다 |
| IMU | 가속도계로 선형 가속도, 자이로로 각속도 | 높은 주기로 자세와 운동 상태를 추정할 수 있다 | 시간이 지날수록 drift(누적 오차)가 생긴다 |
| GNSS | 위성 신호로 절대 위치와 속도 | 오래 사용해도 drift가 적어 전역 좌표 기준 위치 보정에 유리하다 | 건물, 터널, 지하처럼 실내에서는 신호가 막혀 정확도가 떨어지거나 사용할 수 없다 |
| 휠 엔코더 | 바퀴의 회전량 | 저속에서도 비교적 안정적인 이동 정보를 준다 | 타이어 슬립이나 미끄러짐이 생기면 누적 오차가 커진다 |
| LiDAR | 레이저로 측정한 거리 | 정확한 거리 측정, 360도 스캔 | 데이터량이 많고, 빛의 성질에 따른 한계가 있다 (4.1.4) |

엔코더는 모터에 달린 센서이다. 일반 모터는 자신이 몇 바퀴 돌았는지 알 수 없지만, 엔코더가 달린 모터는 회전량(몇 바퀴, 몇 라디안)을 스스로 측정한다. 회전량에 바퀴 둘레를 곱하면 이동 거리를 계산할 수 있다.

#### 4.1.4 LiDAR

LiDAR는 레이저를 쏘아 물체에 맞고 돌아오는 시간으로 거리를 측정하고, 센서를 회전시켜 360도를 스캔한다. 자율주행 차량, 로봇과 드론, 지형 측량, 안전 관리 등에 쓰인다.

| 구분 | 2D LiDAR | 3D LiDAR |
| --- | --- | --- |
| 특징 | 수평선 하나로 레이저 스캔 | 수평 레이저를 여러 채널(16, 32, 128채널)로 스캔 |
| 데이터 형태 | 평면의 x, y 좌표 | 3차원 Point Cloud, Voxel |
| 용도 | 2D 지도 작성, 장애물 회피, 위치 추정 | 야외 자율주행, 객체 인식, 정밀 측량, 3D 모델링 |
| 단점 | 높이 정보가 없다 | 연산량과 하드웨어 요구량이 매우 크다 |

3D LiDAR는 가장 높은 정확도를 가지지만 연산량이 매우 크므로, 수업에서는 2D LiDAR를 사용한다.

LiDAR의 한계는 다음과 같다.

- 거리만 측정하므로, 빛이 닿지 않는 곳은 알 수 없다. 사람이 앞을 지나가면 그 뒤는 보지 못한다.
- 유리처럼 빛이 통과하거나 굴절되는 물체는 제대로 측정하지 못한다.

로보틱스와 엔지니어링에서는 문제를 가장 효율적으로 풀어야 한다. LiDAR처럼 데이터량이 많으면 실시간성을 보장하기 위해 연산량을 줄여야 한다. 예를 들어 360도 전체가 아니라 필요한 270도만 계산하는 식으로 계산을 배제하고, 가격 대비 효율도 함께 따져야 한다.

#### 4.1.5 LaserScan 메시지 구조

ROS2에서 2D LiDAR 데이터는 `sensor_msgs/msg/LaserScan` 메시지로 `/scan` 토픽에 발행된다.

| 필드 | 뜻 | TurtleBot3 시뮬레이션 값 |
| --- | --- | --- |
| `header` | 측정 시각(`stamp`)과 기준 프레임(`frame_id`) | `base_scan` |
| `angle_min`, `angle_max` | 스캔 시작 각도와 끝 각도 (라디안) | 0.0, 6.28 (약 360°) |
| `angle_increment` | 측정점 사이의 각도 간격 (라디안) | 약 0.017 (1°) |
| `time_increment`, `scan_time` | 측정점 사이 시간, 한 바퀴 회전 주기 | |
| `range_min`, `range_max` | 측정 가능한 최소, 최대 거리 (미터) | 0.12, 3.5 |
| `ranges` | 각 방향의 측정 거리 리스트 | 360개 |
| `intensities` | 각 점의 반사 강도 | 모두 0.0 (시뮬레이션이라 강도를 계산하지 않음) |

`ranges[i]`는 `angle_min + i × angle_increment` 방향의 거리이다. TurtleBot3에서는 `ranges[0]`이 정면이고, 인덱스가 커질수록 반시계 방향(왼쪽)으로 돈다. 측정 범위 안에 물체가 없으면 `inf`가 들어간다.

#### 4.1.6 Gazebo와 RViz

| 도구 | 역할 |
| --- | --- |
| Gazebo | 로봇과 환경을 물리적으로 시뮬레이션한다. 실제 세계의 역할을 한다 |
| RViz | 로봇이 인지한 데이터(센서, 위치, 경로)를 시각화한다. 시뮬레이션이든 실제 로봇이든 로봇의 인지, 계획, 행동을 전부 보여 줄 수 있다 |

로봇이 무엇을 보고 어떻게 판단하는지는 RViz로 확인하므로, Gazebo는 로봇이 제대로 있는지 확인하는 정도로만 보면 된다. 두 프로그램은 마우스 조작이 다르다(드래그와 Shift+드래그의 동작이 서로 반대이다).

RViz 설정에서 알아 둘 점은 다음과 같다.

- Fixed Frame: 화면의 기준 좌표계이다. `map`은 SLAM을 실행해야 생기는 프레임이므로, SLAM 없이 볼 때는 `base_footprint`로 바꾼다. 문제가 생기면 Global Status와 각 Display의 상태 메시지를 보고 스스로 원인을 찾는다.
- RobotModel: 로봇의 생김새(description)를 토픽이나 파일에서 받아야 화면에 보인다.
- LaserScan: 토픽 이름이 비어 있으면 에러가 나므로 `/scan`을 지정한다. QoS의 Reliability를 Best Effort로 지정한다. Reliable은 유실된 데이터를 다시 보내 빠짐없이 전달하는 대신 실시간성이 떨어질 수 있고, Best Effort는 재전송하지 않아 빠르지만 일부 유실을 허용한다. 센서 데이터는 일부가 빠져도 최신 값이 중요하므로 Best Effort로 받는다.

Gazebo에서 같은 원통을 비추는데도 RViz의 LiDAR 점이 조금씩 흔들린다. 시뮬레이션이 현실을 최대한 흉내 내도록 센서 측정값에 노이즈(가우시안 노이즈)를 넣기 때문이다. 실제 센서의 오차 크기는 하드웨어 스펙에 적혀 있다.

`ros2 topic info /cmd_vel -v`처럼 토픽의 메시지 타입과 QoS를 읽는 방법을 아는 것이 디버깅에 중요하다. Jazzy의 TurtleBot3는 속도 명령으로 `Twist`가 아니라 시각이 포함된 `TwistStamped`를 받는다.

#### 4.1.7 장애물 회피와 Local minima, State Machine

가장 단순한 LiDAR 장애물 회피는 다음과 같다.

1. 정면 거리가 기준보다 멀면 직진한다.
2. 정면이 막히면 왼쪽과 오른쪽 중 더 넓은 쪽으로 회전한다.

멈출지 판단할 때는 정면 한 점을 써도 되고, 정면 구간의 최솟값이나 좌우 구간의 평균을 써도 된다.

이 방식은 매 스캔마다 회전 방향을 다시 정하기 때문에 코너에서 Local minima에 빠진다. 왼쪽으로 돌면 오른쪽이 넓어지고, 오른쪽으로 돌면 다시 왼쪽이 넓어져서 좌우를 번갈아 돌며 코너를 빠져나오지 못한다.

해결 방법은 다음과 같다.

- 회전에 최소값(최소 회전 각도나 시간)을 준다.
- State Machine을 사용한다. 로봇의 상태를 직진(MOVE)과 회전(TURN)으로 나누고, 회전 상태에서는 직진할지 회전 방향을 바꿀지 다시 결정하지 않는다.

#### 4.1.8 Odometry와 Pose

Odometry는 로봇이 자신이 얼마나 이동했는지를 누적해서 계산한 값이다. 이를 이용하면 로봇의 대략적인 위치를 알 수 있다.

Pose는 로봇의 위치(position)와 방향(orientation)을 합친 것이다. `/odom` 토픽의 `nav_msgs/msg/Odometry` 메시지는 다음 정보를 담는다.

| 필드 | 뜻 |
| --- | --- |
| `header.frame_id` | 기준 좌표계 (`odom`) |
| `child_frame_id` | 로봇 좌표계 (`base_footprint`) |
| `pose.pose.position` | 위치 x, y, z |
| `pose.pose.orientation` | 방향 (쿼터니언 x, y, z, w) |
| `twist.twist` | 선속도와 각속도 |
| `pose.covariance`, `twist.covariance` | 각 값의 불확실성 (공분산) |

방향이 x, y, z, w 네 개의 값인 이유는 회전을 쿼터니언으로 표현하기 때문이다(4.1.9).

#### 4.1.9 오일러 각과 쿼터니언

| 표현 | 값 | 특징 |
| --- | --- | --- |
| 오일러 각 (Euler) | roll, pitch, yaw | 사람이 이해하기 쉽다. 짐벌락 문제가 있다 |
| 쿼터니언 (Quaternion) | x, y, z, w | 사람이 직관적으로 이해하기 어렵다. 짐벌락이 없다 |

오일러 각은 세 축에 대한 회전으로 방향을 표현한다.

- roll: x축 회전 (앞뒤 축을 기준으로 옆으로 기울기)
- pitch: y축 회전 (야구공을 던질 때처럼 앞뒤로 숙이기)
- yaw: z축 회전 (제자리에서 좌우로 돌기)

오일러 각은 세 회전을 정해진 순서로 적용한다. 회전 순서가 바뀌면 결과 방향이 달라지므로, 하나의 자세를 하나의 결과로 계산하려면 회전 사이에 부모와 자식 관계가 필요하다. 짐벌의 고리로 비유하면, 바깥 고리(부모)가 돌면 안쪽 고리(자식)도 함께 돌지만, 안쪽 고리가 돌아도 가장 바깥 고리는 영향을 받지 않는다. 이때 전역 축과 각 고리의 지역 축을 구분해야 한다.

짐벌락은 이 구조 때문에 생긴다. 가운데 회전이 90°가 되면 두 고리의 회전축이 겹쳐서, 세 축으로 자유롭게 회전할 수 있어야 하는데(자유도 3) 자유도가 2로 줄어든다. 두 회전이 같은 축을 돌게 되어 한 방향의 회전을 표현할 수 없게 된다.

쿼터니언은 허수 단위 i, j, k를 사용하는 네 개의 값으로 회전을 표현한다.

$$
q = w + xi + yj + zk
$$

지구본에 꼬챙이를 꽂고, 그 꼬챙이를 축으로 지구본을 돌린다고 생각하면 된다. 꼬챙이 방향이 회전축 벡터 $\vec{u}$이고, 돌린 각도가 $\theta$이다.

$$
w = \cos\frac{\theta}{2}, \qquad (x, y, z) = \vec{u}\,\sin\frac{\theta}{2}
$$

w는 회전량, (x, y, z)는 회전축 방향을 나타낸다. 회전을 나타내는 쿼터니언은 항상 다음 식을 만족한다.

$$
w^2 + x^2 + y^2 + z^2 = 1
$$

예를 들어 (x, y, z, w) = (0, 0, 0, 1)이면 $\cos\frac{\theta}{2} = 1$이므로 $\theta = 0$, 즉 회전이 없다는 뜻이다.

코드에서는 `tf_transformations`의 `euler_from_quaternion`으로 `/odom`의 쿼터니언을 오일러 각으로 바꿔, 평면 주행에 필요한 yaw만 사용한다.

```python
from tf_transformations import euler_from_quaternion

q = msg.pose.pose.orientation
_, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])   # roll, pitch, yaw
```

#### 4.1.10 TF (Transform)

TF는 로봇의 여러 좌표계(frame) 사이의 위치와 회전 관계를 관리하는 시스템이다. 각 관계는 부모와 자식으로 정의한다.

| 용어 | 뜻 | 메시지 필드 |
| --- | --- | --- |
| Parent Frame | 기준 좌표계 | `header.frame_id` |
| Child Frame | 부모를 기준으로 위치와 회전이 정해지는 좌표계 | `child_frame_id` |

TF를 이용하면 센서 기준으로 측정한 장애물 위치를 로봇 기준, 나아가 세상 기준 절대 좌표까지 바꿀 수 있다. LiDAR 데이터를 `base_link` 기준으로 바꾸거나, SLAM과 Navigation에서 지도 위 위치를 계산할 때 쓰인다.

TurtleBot3의 TF 트리는 다음과 같다.

```
map → odom → base_footprint → base_link → wheel_left_link, wheel_right_link, caster_back_link, imu_link, base_scan
```

| 프레임 | 뜻 |
| --- | --- |
| `map` | 지도 기준 좌표계. SLAM이나 Localization이 실행되어야 생긴다 |
| `odom` | Odometry 기준 좌표계. 원점 (0, 0)은 로봇이 출발한 지점이다 |
| `base_footprint` | 로봇 중심을 바닥에 투영한 점 |
| `base_link` | 바닥에 투영하기 전 로봇 몸체의 실제 중심 |
| `base_scan`, `imu_link` 등 | 각 센서와 바퀴의 위치 |

`odom` 좌표계는 로봇이 얼마나 이동했는지를 나타내는 기준이고, `odom → base_footprint` 변환이 Odometry(누적 이동량)로 계산한 로봇의 현재 위치이다.

TF는 고정 TF와 동적 TF로 나뉜다.

| 구분 | 고정 TF (Static) | 동적 TF (Dynamic) |
| --- | --- | --- |
| 관계 | 로봇이 움직여도 서로 위치가 변하지 않는 부품 사이의 관계 (예: `base_link → base_scan`) | 시간에 따라 변하는 위치 관계 (예: `odom → base_footprint`) |
| 발행 | 처음 실행할 때 한 번만 broadcast하므로 네트워크 부하가 낮다 | 높은 주기로 끊임없이 발행하고 갱신한다 |
| 토픽 | `/tf_static` | `/tf` |

| 역할 | 하는 일 |
| --- | --- |
| Broadcaster | 각 링크 사이의 상대 위치를 방송한다. 동적 변환과 고정 변환을 나누어 보낸다 |
| Listener | 방송된 TF를 받아 메모리 버퍼에 저장하고, 특정 시점의 두 좌표계 관계를 계산해 원하는 기준 좌표계로 변환한다 |

Listener는 방송을 듣는 청취자에게 수첩(버퍼)을 주고 좌표를 받아 적게 하는 것과 같다. 필요할 때 수첩을 펴서 두 좌표계 사이의 관계를 계산한다.

TF 하나는 `geometry_msgs/msg/TransformStamped` 메시지로 표현된다.

| 필드 | 뜻 |
| --- | --- |
| `header.stamp` | 이 변환이 유효한 시각 |
| `header.frame_id` | 부모 프레임. 누구를 기준으로 계산했는지 알려 준다 |
| `child_frame_id` | 자식 프레임 |
| `transform.translation` | 부모 기준 자식의 위치 x, y, z |
| `transform.rotation` | 부모 기준 자식의 회전 (쿼터니언 x, y, z, w) |

### 4.2 6일차 (261129)

#### 4.2.1 LiDAR 거리를 좌표로 바꾸기

좌표는 (x, y, z) 값과 기준 프레임이 함께 있어야 의미가 있다. 같은 점도 어떤 프레임을 기준으로 하느냐에 따라 값이 달라진다.

LiDAR의 `ranges`는 좌표가 아니라 거리이다. i번째 거리 $r_i$를 LiDAR 기준 좌표로 바꾸려면 그 점의 각도 $\theta_i$가 필요하다.

$$
\theta_i = \text{angle\_min} + i \cdot \text{angle\_increment}
$$

$$
x_i = r_i \cos\theta_i, \qquad y_i = r_i \sin\theta_i
$$

이렇게 구한 좌표의 기준 프레임은 LiDAR 프레임이다. LiDAR가 움직이면 기준 프레임도 함께 움직이므로, 세상 기준의 절대 좌표가 필요하면 TF로 `odom` 같은 고정된 프레임으로 변환해야 한다. 부모 프레임 기준 좌표는 자식 프레임 기준 좌표에 회전을 적용하고 이동량을 더해 구한다.

$$
p_{\text{parent}} = R \, p_{\text{child}} + t
$$

#### 4.2.2 SLAM

SLAM(Simultaneous Localization And Mapping)은 위치 추정과 지도 작성을 동시에 실행하는 기술이다.

위치 추정과 지도 작성은 닭과 달걀의 관계이다. 지도를 그리려면 로봇의 위치를 알아야 하고, 위치를 알려면 지도가 필요하다. 로봇은 현재 위치에서 보이는 만큼 지도를 그리고, 이동한 뒤 자신의 위치를 추정하고, 그 위치를 기준으로 지도를 이어서 그린다. 그래서 위치가 정확해야만 정확한 지도가 나온다. SLAM이 나오기 전에는 지도를 불완전하게 먼저 작성한 뒤 위치를 추정했지만, SLAM은 두 작업을 동시에 하면서 지도를 보고 Odometry의 오차를 바로잡는다.

Odometry와 Localization은 완전히 다른 기술이다.

| 구분 | Odometry | Localization |
| --- | --- | --- |
| 계산 방식 | 바퀴가 얼마나 돌았는지로 이동량을 누적 | 지도와 센서 측정값을 비교해 위치를 추정 |
| 결과 | 출발점 기준의 상대 좌표 | 지도 기준의 절대 좌표 |
| 오차 | 시간이 지날수록 누적된다 | 지도와 비교해 보정한다 |

Odometry는 노이즈를 고려하지 않지만, 실제 세계는 노이즈로 가득하다.

1. 센서 노이즈: 엔코더에는 오차가 있고, 이 오차가 계속 누적된다. 시뮬레이션에서는 오래 지나야 틀어지지만, 실제 로봇은 몇 초만 지나도 오차가 크게 쌓인다.
2. 환경 요인: 세상에는 고려할 요소가 너무 많다. 작은 장애물을 밟기만 해도 로봇의 각도가 크게 틀어진다.

| 입력 | 출력 |
| --- | --- |
| 카메라 이미지, LiDAR laser scan, IMU orientation, 바퀴 엔코더, GNSS | 지도 (2D map, point cloud, mesh, topology), 로봇 pose |

SLAM을 실행하며 주행하면 로봇이 RViz에서 순간적으로 움찔하며 위치가 바뀐다. 위치 추정과 지도 작성을 동시에 하면서 위치를 보정하기 때문이다. 반면 LiDAR 점을 단순히 누적한 것은 지도라고 할 수 없다. 오차를 보정하지 않고 쌓기만 했기 때문이다(5.8). 카메라 기반 SLAM(vSLAM)은 3차원 세계를 2차원 영상으로 만드는 과정부터 오차가 생기므로 오차가 매우 크다.

#### 4.2.3 Online SLAM과 Offline SLAM, Async와 Sync

| 구분 | Online SLAM | Offline SLAM |
| --- | --- | --- |
| 입력 | 실시간 센서 데이터 | 저장된 로그 파일 |
| 실행 속도 | 현실 시간에 맞춰 실행 | CPU 성능에 맞춰 읽으며 실행 |
| 사용 | 직접 주행하며 SLAM | 주행 기록으로 나중에 SLAM |

| 구분 | Async SLAM | Sync SLAM |
| --- | --- | --- |
| scan 처리 | 들어오면 바로 처리 | buffer에 쌓아 두었다가, 내부 optimization step이 실행될 때나 일정량이 쌓였을 때 처리 |
| 장점 | 이동 중 mapping이 자연스럽고 실시간 SLAM에 적합 | 쌓인 데이터를 함께 처리해 안정적 |
| 단점 | Noisy 환경에서 지도 안정성이 떨어질 수 있다 | 실시간 반응성이 떨어진다 |

실습에서 사용한 `online_async_launch.py`는 Online, Async 방식이다.

#### 4.2.4 Localization과 Kidnapped Robot Problem

Localization은 로봇이 지도 위에서 자신의 위치 $(x, y, \theta)$를 추정하는 문제이다. $\theta$는 로봇이 바라보는 방향이다.

Kidnapped Robot Problem은 누군가 로봇을 들어 다른 위치에 놓아, 로봇 입장에서 순간이동한 것과 같은 상황이다. 이때 주변 풍경이 비슷한 곳이 많으면 Localization이 엉망이 된다. 이 수업에서는 이런 비정상적인 상황은 일어나지 않는다고 전제한다.

#### 4.2.5 측정값 기반 추정: IMU와 휠 엔코더

| 센서 | 측정값 | 추정하는 것 |
| --- | --- | --- |
| IMU | 선형 가속도, 각속도, 절대 방위 | 로봇의 자세와 회전 |
| 휠 엔코더 | Encoder Pulse Count | 바퀴 이동 거리, 로봇 이동 거리, 로봇 회전 각도 |

엔코더는 바퀴가 돌 때 일정 간격으로 펄스(틱)를 낸다. 한 바퀴에 몇 틱이 나오는지(PPR, Pulses Per Revolution)를 알면 누적된 틱 수로 총 회전량을 구할 수 있다.

수업용 로봇처럼 바퀴 두 개의 속도 차이로 방향을 바꾸는 로봇을 차동 구동(Differential Drive) 로봇이라고 한다. 자동차는 조향 장치로 바퀴 축 자체를 돌리지만, 차동 구동 로봇은 두 바퀴를 반대로 돌리면 방향이 바뀐다. 제자리 회전이 가능하다는 장점이 있지만, 마찰 때문에 오차가 생기기도 한다.

바퀴 이동 거리는 다음과 같다. $C$는 Pulse Count, PPR은 한 바퀴당 펄스 수, $R$은 바퀴 반지름이다.

$$
d_l = \frac{C_l}{PPR} \times 2\pi R, \qquad d_r = \frac{C_r}{PPR} \times 2\pi R
$$

시뮬레이션에서는 바퀴의 회전각을 바로 알 수 있으므로, 호의 길이(각도 × 반지름)로 구한다.

$$
d = R \times (\text{바퀴 회전각})
$$

두 바퀴의 이동 거리로 로봇의 이동 거리와 회전 각도를 구한다. $L$은 두 바퀴 사이의 거리이다.

$$
\Delta s = \frac{d_r + d_l}{2}, \qquad \Delta\theta = \frac{d_r - d_l}{L}
$$

두 바퀴의 이동 거리가 다르면 로봇은 원호를 그리며 이동한다. 원호의 반지름은 $R_c = \Delta s / \Delta\theta$이고, 이동 전 로봇 기준의 이동량은 다음과 같다.

$$
x = R_c \sin(\Delta\theta), \qquad y = R_c \,(1 - \cos(\Delta\theta))
$$

#### 4.2.6 LiDAR 스캔 매칭과 ICP

LiDAR의 `ranges`로도 로봇의 위치를 추정할 수 있다.

| 방법 | 비교 대상 | 얻는 것 |
| --- | --- | --- |
| Scan-to-Scan 매칭 | 현재 scan과 과거 scan | 상대 pose (Odometry) |
| Scan-to-Map 매칭 | 현재 scan과 지도 | 절대 pose (Localization) |

ICP(Iterative Closest Point)는 두 Point Cloud의 위치를 맞추는 대표적인 스캔 매칭 방법이다.

1. 처음 스캔의 점들을 P, 다음 스캔의 점들을 Q라 하고, 각 점을 (x, y) 배열로 만든다.
2. P의 각 점마다 Q에서 가장 가까운 점을 찾아 대응점으로 정한다. 1대1로 미리 정해진 짝이 아니라, 가장 가까운 점을 대응점으로 삼는다.
3. 두 점 집합의 무게중심 $\bar{p}, \bar{q}$를 각 좌표에서 뺀다. 그러면 두 점 집합 $P', Q'$이 모두 원점을 중심으로 놓인다.
4. $P'$와 $Q'$를 행렬곱하고 SVD로 분해한다.
   $$
   H = P'^{\top} Q' = U \Sigma V^{\top}
   $$
5. $U$와 $V$로 회전 행렬을 구한다. 결과는 cos, sin으로 이루어진 2차원 회전 행렬이다. 회전을 구하면 무게중심의 차이로 이동량도 구한다.
   $$
   R = V U^{\top} = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}, \qquad t = \bar{q} - R\,\bar{p}
   $$
6. 구한 회전과 이동을 P에 적용하고 2번부터 반복한다. 오차가 충분히 작아져 수렴하면 종료한다.

결과는 회전량과 이동량이므로, LiDAR만으로 이전 스캔 이후 로봇이 얼마나 이동하고 회전했는지 알 수 있다. 이 과정은 점 집합을 회전과 이동으로 정합하는 최적화 문제이며, 반복할수록 오차가 수렴한다.

ICP와 스캔 매칭의 약점은 다음과 같다.

- 복도처럼 대칭적이거나 비슷한 구조에 취약하다. 복도를 달리면 스캔이 항상 똑같아서 이동하지 않았다고 판단한다.
- LiDAR에는 최대 거리가 있어, 멀리 있는 구조는 보이지 않으므로 오차가 생길 수밖에 없다.

Scan-to-Map 매칭은 Localization이라고 할 수 있다. 다만 실제로는 Odometry가 있어야 매칭을 시작할 초기 위치를 알 수 있으므로 Odometry도 함께 필요하다.

#### 4.2.7 베이즈 추정과 칼만 필터

베이즈 추정(Bayesian Estimation)은 베이즈 정리를 이용해 과거의 추정값과 현재 측정값을 함께 사용하는 방법이다. 과거 정보를 바탕으로 현재 상태를 예측한다. 베이즈 관점에서 센서 측정값은 정답이 아니다. 센서에는 항상 노이즈가 있으므로, 측정값을 그대로 믿지 않고 예측과 함께 판단한다.

칼만 필터(Kalman Filter)는 대표적인 베이즈 추정 방법으로, Localization과 Tracking에 사용한다.

$$
\text{Previous State} + \text{Current Measurement} = \text{Current State}
$$

1. Prediction 단계: 현재 측정값 없이, 이전 상태와 이동 모델만으로 현재 상태를 예측한다.
2. Update 단계: 현재 측정값으로 예측을 보정한다. 예측과 측정 중 불확실성이 작은 쪽을 더 믿는다.

칼만 필터는 센서 측정값이 없는 순간에도 예측을 이어 갈 수 있고, 센서 노이즈를 걸러 낸다. 단점은 다음과 같다.

- 초기값이 없으면 매우 불안정하다.
- 선형 시스템과 가우시안 노이즈를 가정한 상태 추정 문제에만 쓸 수 있다. 선형 문제가 아니면 쓰기 어렵다.
- 위치를 하나만 예측한다.

#### 4.2.8 결정론적 추정과 확률론적 추정, 몬테카를로

| 구분 | Deterministic (결정론적) | Stochastic (확률론적) |
| --- | --- | --- |
| 추정 결과 | 위치를 하나만 예측 | 확률 모델(분포)로 pose를 추론 |
| 비슷한·대칭 구조 | 취약하다 | 여러 위치의 가능성을 열어 둔다 |

몬테카를로(Monte Carlo) 추정법은 랜덤 샘플을 많이 뽑아 확률을 근사하는 방법이다. 샘플이 많을수록 실제 값으로 수렴하지만, 근사이므로 오차가 존재한다(샘플이 많을수록 오차가 줄어든다).

#### 4.2.9 파티클 필터

파티클 필터(Particle Filter)는 몬테카를로 방법으로 로봇의 위치를 추정한다. 각 파티클(입자)은 로봇이 있을 수 있는 하나의 위치 후보를 뜻한다.

1. Initialization: 파티클을 지도 전체에 랜덤하게 뿌린다. 로봇의 초기 위치를 안다고 해도 처음(t = 0)에는 그 위치를 바로 믿지 않고 지도 전체에 뿌린다. 파티클이 N개이면 각 파티클의 확률은 1/N이다.
2. Prediction: 로봇이 이동하면(t = 1) 모든 파티클을 로봇이 이동한 만큼(Odometry) 이동시킨다. 이때 현실의 노이즈를 반영하기 위해 파티클마다 노이즈를 더한다.
3. Update: 실제 LiDAR 스캔과, 각 파티클 위치에서 지도를 보았을 때 예상되는 스캔을 비교한다. 그 파티클이 진짜 위치였다면 두 스캔이 비슷하므로 가중치가 높아지고, 아니면 낮아진다. 가중치의 합이 1이 되도록 정규화한다.
4. Resampling: 다음 라운드(t + 1)에 쓸 N개의 파티클을 중복을 허용해 다시 뽑는다. 확률이 높은 파티클만 뽑는 것이 아니라, 각 파티클이 자신의 확률만큼 뽑힐 가능성을 가진다. 그 결과 가능성이 희박한 파티클은 사라지고, 가능성이 있는 파티클은 살아남는다.

최종 위치는 사후 확률이 가장 큰 위치(MAP, Maximum a Posteriori)로 추정한다.

파티클 필터의 핵심은 여러 가능성(가설)을 동시에 유지하는 것이다. 그런데 리샘플링을 반복하면 다양성 저하 문제가 생긴다.

- 좋은 파티클만 계속 복제되어 파티클이 점점 한 곳에 집중된다.
- 여러 가설을 유지해야 하는데 한 가설만 남아, 그 가설이 틀리면 Local minima에 갇힌다.

해결 방법은 다음과 같다.

| 방법 | 내용 |
| --- | --- |
| 샘플 수 증가 | 파티클 수를 늘려 다양성을 유지한다 |
| Jittering | 파티클을 복제한 뒤 노이즈를 더해 위치를 조금씩 흩뜨린다 |
| Systematic Resampling | 누적 분포(CDF)를 일정한 구간으로 나누고 구간마다 하나씩 뽑아, 확률이 낮은 파티클도 고르게 뽑힐 기회를 준다 |
| Adaptive Resampling | ESS가 낮을 때만 리샘플링해 파티클이 과도하게 제거되는 것을 막는다 |

ESS(Effective Sample Size, 유효 샘플 수)는 지금 파티클들이 실제로 쓸모 있는 샘플 역할을 하고 있는지를 나타내는 정보량이다. 가중치가 고르게 퍼져 있으면 크고, 몇 개의 파티클에 몰려 있으면 작다. $w_i$는 정규화된 가중치이다.

$$
\text{ESS} = \frac{1}{\sum_i w_i^2}
$$

#### 4.2.10 AMCL

AMCL(Adaptive Monte Carlo Localization)은 파티클 필터를 상황에 맞게 조절하는 Localization 방법이다.

| 항목 | 방법 |
| --- | --- |
| 파티클 수 | 고정하지 않는다. 로봇 위치가 확실하면 파티클 수를 줄이고(downsample), 불확실하면 기존 파티클에 더해 지도 전체에 새 파티클을 추가로 뿌린다 |
| 리샘플링 주기 | 고정하지 않는다. ESS를 기준으로 필요할 때만 리샘플링한다 (Adaptive Resampling) |

파티클 수를 줄이는 이유는 연산의 효율 때문이다. 로봇이 움직이면 파티클이 점점 진짜 위치 근처로 모이며, 특히 회전할 때 주변 모습이 크게 바뀌므로 파티클이 빠르게 모인다. 다만 Kidnapped Robot Problem에서는 이 방법들을 모두 써도 문제가 많이 생긴다.

---

## 5. 실습 내용 및 결과 분석

각 실습의 출력 예시는 코드의 `get_logger()` 출력 형식에 따라 정리했으며, `<값>`은 실행할 때마다 달라지는 값이다.

### 5.1 [5일차] Gazebo와 RViz로 LaserScan 확인

- **사용 이론**: LaserScan 메시지 구조, Gazebo와 RViz, RViz 설정, 센서 노이즈
- **동작**: `turtlebot3_world`를 실행하고 키보드로 로봇을 움직이며, RViz와 `ros2 topic echo /scan`으로 LiDAR 데이터를 확인한다.
- **결과 분석**
  - `/scan`의 `angle_min`은 0.0, `angle_max`는 6.28 라디안(약 360°), `angle_increment`는 약 0.017 라디안(1°)이므로 `ranges`에는 360개의 거리가 들어 있다.
  - `range_min`이 0.12 m이므로 그보다 가까운 물체는 측정하지 못한다. `intensities`는 시뮬레이션이라 모두 0.0이다.
  - RViz의 Fixed Frame이 `map`이면 에러가 나고, `base_footprint`로 바꾸면 로봇 모델과 LiDAR 점이 함께 보인다. SLAM 없이는 `map` 프레임이 없기 때문이다.
  - 같은 원통을 비춰도 점이 조금씩 흔들리는 것은 시뮬레이션이 센서에 노이즈를 넣기 때문이다.

### 5.2 [5일차] 단순 장애물 회피 — `simple_oa.py`

- **사용 이론**: LaserScan 구조, 장애물 회피와 Local minima
- **동작**
  - `ranges[:31]`(0°에서 30°, 정면 왼쪽)와 `ranges[-30:]`(330°에서 359°, 정면 오른쪽)에서 `inf`를 뺀 값을 사용한다.
  - 두 구간을 합친 정면 ±30°의 최솟값이 `front_threshold`(0.25 m) 이상이면 0.2 m/s로 직진한다.
  - 그보다 가까우면 멈추고, 왼쪽 평균과 오른쪽 평균 중 큰 쪽으로 0.5 rad/s로 제자리 회전한다.
  - 계산한 속도를 `TwistStamped`에 담아 `/cmd_vel`로 발행한다.
- **결과 분석**
  - 정면 한 점이 아니라 ±30° 구간의 최솟값을 쓰므로, 정면에서 조금 비껴 있는 장애물에도 멈춘다.
  - 스캔이 들어올 때마다 회전 방향을 다시 정하므로, 코너에서는 왼쪽으로 돌면 오른쪽 평균이 커지고 오른쪽으로 돌면 왼쪽 평균이 커져 좌우를 번갈아 도는 Local minima에 빠질 수 있다.

### 5.3 [5일차] yaw 기반 회전 — `simple_yaw_oa.py`

- **사용 이론**: State Machine, Odometry와 Pose, 오일러 각과 쿼터니언
- **동작**
  - `/odom`을 구독해 쿼터니언을 `euler_from_quaternion`으로 바꾸고 현재 yaw를 저장한다.
  - 상태를 `MOVE`와 `TURN`으로 나눈다. `MOVE`에서 정면이 막히면 더 넓은 쪽으로 `rotation_angle`(π/6, 30°)만큼 돈 목표 yaw를 정하고 `TURN`으로 바꾼다.
  - `TURN`에서는 목표 yaw와 현재 yaw의 차이에 비례하는 각속도(`0.5 × angle_diff`)로 회전하고, 차이가 `yaw_tolerance`(0.05 rad, 약 3°) 이하가 되면 `MOVE`로 돌아간다.
  - `normalize_angle`은 `atan2(sin, cos)`로 각도를 -π에서 π 사이로 맞춘다. 179°에서 -179°로 넘어갈 때 차이가 358°가 아니라 2°로 계산되게 하기 위해서이다.
- **결과 분석**
  - 회전하는 동안에는 스캔으로 방향을 다시 정하지 않으므로, 한 번 회전을 시작하면 30°를 끝까지 돈다. State Machine으로 매 스캔마다 방향이 바뀌는 문제를 줄였다.
  - 남은 각도가 작아질수록 각속도가 줄어들어 목표 yaw를 지나치지 않고 부드럽게 멈춘다.
  - 30°를 다 돌고 `MOVE`로 돌아왔을 때 여전히 막혀 있으면 방향을 다시 비교한다. 이때 반대쪽이 넓어 보이면 반대로 돌게 되어, 90°나 120° 코너에서는 여전히 좌우를 오갈 수 있다.

### 5.4 [5일차] 코너 탈출 — `corner_escape_oa.py`

- **사용 이론**: State Machine, Local minima
- **동작**: `simple_yaw_oa.py`에 `turn_dir` 변수 하나를 추가했다.
  - `turn_dir`이 0(미정)일 때, 즉 직진하다가 처음 막혔을 때만 왼쪽(1)과 오른쪽(-1) 중 회전 방향을 정한다.
  - 30° 회전 후에도 막혀 있으면 저장된 `turn_dir`로 같은 방향을 계속 돈다.
  - 앞이 열려 직진하면 `turn_dir`을 0으로 되돌려 다음 장애물에서 다시 방향을 정한다.
- **결과 분석**
  - 코너에서 한 방향으로 30°씩 계속 돌기 때문에, 회전 방향이 좌우로 바뀌지 않고 결국 열린 쪽을 찾아 직진한다. 90° 코너뿐 아니라 120°처럼 더 좁은 코너에서도 같은 원리로 빠져나온다.
  - 기존 `simple_yaw_oa.py`의 구조는 그대로 두고 변수 하나와 조건 하나만 추가해, 코드의 흐름을 크게 바꾸지 않고 Local minima를 해결했다.

### 5.5 [6일차] 고정 TF 발행 — `tf_static.py`

- **사용 이론**: TF, 고정 TF, Broadcaster, TransformStamped
- **동작**: `StaticTransformBroadcaster`로 두 고정 TF를 한 번 발행한다.

  | 부모 → 자식 | translation (x, y, z) | rotation (x, y, z, w) |
  | --- | --- | --- |
  | `hello_base_link → hello_laser` | (0.2, 0.3, 1.0) | (0, 0, 0, 1) |
  | `hello_base_link → hello_imu` | (0.0, 0.0, -1.0) | (0, 0, 0, 1) |

- **결과 분석**
  - 회전이 (0, 0, 0, 1)이므로 두 센서 프레임은 로봇과 같은 방향을 보고, 위치만 떨어져 있다.
  - 고정 TF는 처음 한 번만 발행해도 `/tf_static`에 남아 있어, 나중에 실행한 Listener도 이 관계를 받을 수 있다.

### 5.6 [6일차] 동적 TF 발행 — `tf_dynamic.py`

- **사용 이론**: TF, 동적 TF, Broadcaster
- **동작**: 0.1초마다 `hello_odom → hello_base_link` TF를 발행한다. 위치는 `(cos(angle), sin(angle), 0)`이고, 발행할 때마다 `angle`이 0.05씩 커진다.
- **결과 분석**
  - `hello_base_link`는 `hello_odom` 원점을 중심으로 반지름 1 m인 원을 그린다. 각속도는 0.05 rad / 0.1 s = 0.5 rad/s이므로 한 바퀴에 약 12.6초(2π / 0.5)가 걸린다.
  - 회전은 항상 (0, 0, 0, 1)이므로, 로봇은 원 위를 이동하지만 방향은 바꾸지 않고 계속 같은 쪽을 바라본다.
  - `hello_base_link`의 자식인 `hello_laser`, `hello_imu`도 고정 TF 관계를 유지한 채 함께 원을 그린다.

### 5.7 [6일차] TF 변환 — `tf_listener.py`

- **사용 이론**: Listener와 버퍼, 좌표와 기준 프레임
- **동작**: 0.5초마다 `hello_base_link`의 원점 (0, 0, 0)을 `hello_laser` 기준 좌표로 변환해 출력한다.
- **출력 형식**

  ```
  [tf_listener]: TF point: x=-0.20, y=-0.30, z=-1.00
  ```

- **결과 분석**
  - `hello_laser`는 `hello_base_link`에서 (0.2, 0.3, 1.0)만큼 떨어져 있으므로, 거꾸로 `hello_laser`에서 본 `hello_base_link` 원점은 (-0.2, -0.3, -1.0)이다.
  - 두 프레임은 고정 TF로 연결되어 있으므로, 로봇이 원을 그리며 움직여도 이 값은 변하지 않는다.
  - 변환 대상을 `hello_odom`으로 바꾸면 동적 TF가 반영되어, 출력 좌표가 반지름 1 m인 원을 따라 계속 바뀐다.

### 5.8 [6일차] LiDAR 거리 → 좌표 변환 — `tf_listener_laser.py`

- **사용 이론**: LaserScan 구조, 거리를 좌표로 바꾸기, TF 변환
- **동작**
  - `/scan`을 구독하고, 스캔이 들어올 때마다 점 개수, 시작 각도, 각도 간격을 출력한다.
  - 각 거리를 $\theta_i = \text{angle\_min} + i \cdot \text{angle\_increment}$로 `hello_laser` 기준 (x, y) 좌표로 바꾼다. `inf`, `nan`은 건너뛴다.
  - 각 좌표를 TF로 `hello_base_link` 기준 좌표로 변환해 출력한다.
- **출력 형식**

  ```
  [tf_listener]: points: <점 개수>, angle_min: <시작 각도> deg, angle_increment: <각도 간격> deg
  [tf_listener]: [<인덱스>] TF point: x=<x>, y=<y>, z=1.00
  ```

- **결과 분석**
  - RViz 없이도 첫 줄로 스캔이 몇 개의 점으로, 몇 도 간격으로 이루어졌는지 알 수 있고, 이어지는 좌표를 보면 주변 장애물의 모양을 파악할 수 있다.
  - `hello_laser`가 `hello_base_link`와 같은 방향을 보므로, 변환된 좌표는 LiDAR 기준 좌표에 (0.2, 0.3, 1.0)을 더한 값이다. 그래서 z는 항상 1.00이다.
  - 거리만으로는 위치를 알 수 없고, 각도와 기준 프레임이 함께 있어야 좌표가 된다는 것을 확인할 수 있다.

### 5.9 [6일차] LiDAR 점 누적 — `lidar_mapper.py`

- **사용 이론**: 거리를 좌표로 바꾸기, TF 변환, 절대 좌표, SLAM
- **동작**
  - 5.8과 같은 방법으로 각 거리를 `hello_laser` 기준 좌표로 바꾸고, 이번에는 세상 기준인 `hello_odom` 좌표로 변환한다.
  - 변환한 점을 `self.points` 리스트에 계속 저장하고, 최근 2000개를 빨간 구 모양의 `Marker`로 만들어 `/lidar_points`(`MarkerArray`)로 발행한다.
- **출력 형식**

  ```
  [lidar_mapper]: saved points: <누적된 점 개수>
  ```

- **결과 분석**
  - 라이다는 로봇과 함께 움직이지만, 점을 `hello_odom` 기준 절대 좌표로 저장하므로 RViz(Fixed Frame `hello_odom`)에서는 각 시점에 측정한 점이 세상 기준 위치에 그대로 쌓인다.
  - 이 결과는 점을 누적한 것일 뿐 지도라고 할 수 없다. Odometry나 TF에 오차가 있으면 같은 벽도 조금씩 다른 위치에 쌓이는데, 이를 보정하는 과정이 없기 때문이다. 위치를 보정하면서 지도를 그리는 것이 SLAM이다.

### 5.10 [6일차] SLAM 관찰과 TF 트리 — `frames_2026-11-29_16.22.37.pdf`

- **사용 이론**: TF 트리, 고정 TF와 동적 TF, SLAM
- **동작**: Gazebo와 `slam_toolbox`(Online Async)를 실행하고, 키보드로 로봇을 움직이며 RViz에서 지도가 그려지는 모습을 관찰했다. 실행 중 `view_frames`로 TF 트리를 PDF로 저장했다.
- **결과 분석**: PDF의 TF 트리는 다음과 같다.

  | 변환 | 발행 주기 | 종류 | 발행 주체 |
  | --- | --- | --- | --- |
  | `map → odom` | 약 5 Hz | 동적 | `slam_toolbox` |
  | `odom → base_footprint` | 약 50 Hz | 동적 | Gazebo (Odometry) |
  | `base_footprint → base_link` | 고정 | 고정 | 로봇 모델 |
  | `base_link → wheel_left_link`, `wheel_right_link` | 약 20 Hz | 동적 | 바퀴 관절 상태 |
  | `base_link → caster_back_link`, `imu_link`, `base_scan` | 고정 | 고정 | 로봇 모델 |

  - SLAM을 실행하기 전에는 없던 `map` 프레임이 `odom`의 부모로 생긴다. SLAM은 로봇 위치를 직접 바꾸는 대신 `map → odom` 변환을 조정해 Odometry의 누적 오차를 보정한다.
  - `odom → base_footprint`는 50 Hz로 빠르게 갱신되고, `map → odom`은 스캔 매칭을 마칠 때마다 약 5 Hz로 갱신된다. 주행 중 로봇이 순간적으로 움찔하는 것은 이 `map → odom` 보정이 반영되는 순간이다.
  - 센서와 캐스터는 몸체에 고정되어 있으므로 고정 TF(PDF에서 주기 10000, 버퍼 0.0으로 표시)이고, 바퀴는 회전하므로 동적 TF이다.

---

## 6. 한계점 및 개선 방향

1. **회전 중 장애물 무시**: `simple_yaw_oa.py`, `corner_escape_oa.py`는 `TURN` 상태에서 스캔을 보지 않는다. 제자리 회전이므로 큰 문제는 없지만, 회전 중 가까이 다가오는 장애물에는 반응하지 못한다.
2. **좌우 평균에서 `inf` 제외**: 좌우 평균을 구할 때 `inf`를 빼므로, 측정 범위(3.5 m)보다 넓게 열린 쪽은 오히려 남은 가까운 점들만으로 평균이 계산되어 좁게 판단될 수 있다. `inf`를 `range_max`로 바꿔 평균에 넣으면 열린 쪽을 더 정확히 판단할 수 있다.
3. **스캔 시각과 TF 시각**: `tf_listener_laser.py`, `lidar_mapper.py`는 시각을 0으로 두어 가장 최근 TF로 변환한다. 로봇이 움직이는 동안에는 스캔을 측정한 시각과 TF 시각이 조금 달라 점이 어긋날 수 있다. 스캔의 `header.stamp`를 사용하면 측정 시각에 맞춰 변환할 수 있다.
4. **누적 점의 한계**: `lidar_mapper.py`는 점을 계속 쌓기만 하고 오차를 보정하지 않으므로 지도로 쓸 수 없다. 또 스캔마다 최대 2000개의 마커를 다시 발행하므로 점이 많아질수록 부하가 커진다.
