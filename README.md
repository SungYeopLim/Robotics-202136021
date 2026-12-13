# Robotics-202136021

임성엽 · 가천대학교 컴퓨터공학과 · 피지컬 AI(로보틱스) 과정 (2026.11 ~ 2026.12)

ESP32 기반 PCB 로봇으로 임베디드 제어부터 ROS2 Nav2 자율주행까지 단계별로 쌓아 올린 실습 기록이다. 마지막에는 시뮬레이션에서 완성한 자율주행 파이프라인을 micro-ROS로 실제 로봇에 연결했다.

![ROS2-MCU 파이프라인](./FinalProject/docs/images/pipeline.png)

---

## 프로젝트

| 프로젝트 | 내용 | 자료 |
| --- | --- | --- |
| [최종 프로젝트](./FinalProject/README.md) | 로봇 자율주행: 고수준 판단(PC, ROS2)과 저수준 제어(ESP32, FreeRTOS)를 micro-ROS로 연결. 탈출 주행, narrow_world Costmap 튜닝, Behavior Tree Recovery 재설계, RTOS Task 설계 | [README](./FinalProject/README.md) · [발표 자료](./FinalProject/docs/final_presentation.pdf) · [영상](./FinalProject/docs/videos/) |
| [Project01](./Project01/README.md) | ESP32 단독 LiDAR 장애물 회피 주행. 상태 두 개(FORWARD, TURN)와 정지·재출발 기준 분리 | [README](./Project01/README.md) · [알고리즘](./Project01/algorithm/algorithm.pdf) · [영상](./Project01/Project01.mp4) |

## 주요 내용

| 주제 | 한 일 |
| --- | --- |
| 코너 탈출 | 막힐 때마다 좌우를 다시 비교해 코너에 갇히던 문제를 `turn_dir` 하나로 회전 방향을 고정해 해결 |
| Costmap 튜닝 | 가장 좁은 틈(중심에서 양옆 0.155 m)에 맞춰 `robot_radius`를 0.5 m에서 0.13 m로 줄이고, Global은 넓고 완만하게, Local은 좁고 가파르게 inflation을 나눠 네 방향 통로 모두 경로 확보 |
| Behavior Tree | 원본이 오류 205(시작점이 장애물 안)를 복구 대상으로 보지 않던 문제를 찾아, 위치 추정 실패와 장애물 상황으로 Recovery를 나눠 재설계 |
| ROS2–MCU 파이프라인 | `/scan`, `/odom`을 ESP32에서 직접 계산해 발행하고 `/cmd_vel`로 모터 구동. Odometry 계산 50 Hz, 발행 20 Hz(Nav2 컨트롤러 주기와 동일) |
| RTOS Task 설계 | 주기가 중요한 `odom_task`를 최우선으로, UART를 놓치지 않게 `lidar_task`를 분리하고, ROS 통신은 `micro_ros_task` 한 곳에 모음 |

## 수업 기록

| 일차 | 주제 | 정리 |
| --- | --- | --- |
| 1·2일차 | 로봇 구동 시스템과 임베디드 기초 (LED, 버튼, 가변저항, 서보, 부저) | [261115](./261115/README.md) |
| 3·4일차 | ROS2 기초: 토픽, 런치, 서비스, 사용자 정의 인터페이스 | [261122](./261122/README.md) |
| 5·6일차 | LiDAR, Odometry, TF, SLAM과 위치 추정 | [261129](./261129/README.md) |
| 7·8일차 | Occupancy Grid Map, 센서 융합, Nav2와 경로 계획, Behavior Tree | [261206](./261206/README.md) |
| 9·10일차 | 최종 프로젝트 (하드웨어 자율주행) | [FinalProject](./FinalProject/README.md) |

## 기술 스택

| 구분 | 사용 기술 |
| --- | --- |
| 하드웨어 | ESP32 PCB 로봇 (DC 모터 4개, 엔코더, 2D LiDAR) |
| 펌웨어 | C/C++, ESP-IDF, FreeRTOS, micro-ROS, Arduino |
| ROS2 | ROS2 Jazzy, Gazebo, slam_toolbox, AMCL, robot_localization(EKF), Nav2 (NavFn, MPPI), Behavior Tree, Groot2 |
| 기타 | Python, LaTeX(알고리즘 문서) |

## 폴더 구조

```text
Robotics-202136021/
├── 261114, 261115/     # 1·2일차 임베디드 실습 (README는 261115)
├── 261121, 261122/     # 3·4일차 ROS2 기초 (README는 261122)
├── 261128, 261129/     # 5·6일차 LiDAR, TF, SLAM (README는 261129)
├── 261205, 261206/     # 7·8일차 센서 융합, Nav2 (README는 261206)
├── 261212/             # 최종 프로젝트용 ROS2 워크스페이스와 펌웨어 (10_costmap, 11_bt 포함)
├── Project01/          # LiDAR 장애물 회피 주행
├── FinalProject/       # 최종 프로젝트: README, 발표 자료, 영상, ROS2 패키지, ESP32 펌웨어
└── sample_code/        # 수업 예제 코드 (Arduino, ROS, LaTeX)
```
