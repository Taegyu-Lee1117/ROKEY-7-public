# 지진 재난 현장 AMR 2대 수색 · 구조 지원 시스템 (ROKEY-7)

지진이 난 실내에 TurtleBot4 두 대가 먼저 들어가, 한 대(TB-6)는 SLAM으로 지도를 만들며 Frontier 자율 탐색으로 구조 대상(인형)을 찾고, 다른 한 대(TB-5)는 고정된 그 지도 위에서 대상 앞까지 출동해 구조대원을 출구로 안내하는 ROS 2 기반 멀티 로봇 수색 시스템

<!-- 시연 영상: 유튜브 업로드 후 VIDEO_ID 두 곳을 실제 영상 ID로 바꾸고 이 주석을 풀면 됩니다.
## 시연 영상

<div align="center">

[![재난 수색 AMR 시연 영상](https://img.youtube.com/vi/VIDEO_ID/hqdefault.jpg)](https://www.youtube.com/watch?v=VIDEO_ID)

</div>
-->

<div align="center">
<img src="docs/readme/demo_strip.jpg" alt="웹캠 지진 감지, 관제 웹 SLAM 지도, 실습장 TB-6 자율 탐색, RViz SLAM 지도와 costmap 장면" width="900">
</div>

## 프로젝트 개요

- **목표**: 지진이 난 실내에 로봇 두 대가 먼저 들어가 지도를 만들고 구조 대상(인형)을 찾는다. 찾으면 다른 한 대가 대상 앞까지 가서 구조대원을 출구로 안내한다.
- **주요 기능**
  - 고정 웹캠이 지진 흔들림을 잡으면 TB-6 탐색이 자동으로 시작된다.
  - TB-6가 SLAM으로 지도를 만들면서 인형과 출구 QR을 찾는다.
  - 인형을 찾으면 보고를 저장하고 지도를 고정한 뒤 TB-5가 출동한다.
  - 터널은 깊이 카메라로 높이를 재서 46 cm 이상일 때만 지나간다.
  - 관제 웹에서 지도, 로봇 카메라, 웹캠 영상, 사건 기록을 본다.
- **팀 구성**: 7명
- **사용 장비**: TurtleBot4 2대(Create 3 + Raspberry Pi 4B, OAK-D-Pro, RPLIDAR A1M8), 웹캠 DRGO WC720, PC 4대
- **개발 환경**: Ubuntu 24.04 LTS, ROS 2 Jazzy, Python 3.12, Gazebo(gz Harmonic)
- **주요 기술 스택**: ROS 2, Nav2(MPPI), slam_toolbox, AMCL, explore_lite · Frontier 탐색, Fast DDS Discovery Server, YOLO26n, OpenCV, Flask, SQLite

## 담당 역할

탐색 로봇 **TB-6가 지도 없는 현장에서 SLAM으로 지도를 만들고, 다음에 갈 곳을 스스로 골라 탐색한 뒤 돌아오도록** 만드는 SLAM · 자율 탐색 · 주행 전 과정을 담당했습니다. 탐색 알고리즘 실기 비교와 선정, 탐색 → 복귀 → 도킹 사이클, 탐색 임무의 준비 판정 · 실패 처리, 두 로봇이 같은 망에서 서로를 찾는 통신 구성과 현장 실기까지 이어서 맡았습니다.

<div align="center">
<img src="docs/readme/role_pipeline.png" alt="SLAM, 탐색기 선정, 주행 · 복귀, 임무 안전, 통신 · 현장으로 이어지는 담당 흐름" width="900">
</div>

- **TB-6 SLAM** — slam_toolbox로 실시간 지도(`/robot6/map`)를 만들고, 서 있는 로봇도 위치가 나오도록 최소 이동 조건을 0으로 둔 TB-6 전용 설정을 저장소에 넣었습니다. ([tb6_slam.launch.py](src/rescue_bringup/launch/tb6_slam.launch.py), [slam_field.py](src/rescue_bringup/rescue_bringup/slam_field.py))
- **Frontier 탐색기 선정** — 후보 5종을 조사하고 Jazzy에서 도는 3종(explore_lite · frontier_exploration_ros2 · frontier_toolbox)을 같은 조건으로 실기 비교해 explore_lite를 권고했습니다. ([선정안](docs/implementation/exploration-algorithm-selection-2026-10-13.md), [실기 기록](docs/implementation/exploration-field-results-2026-10-13.md))
- **팀 공유 실행 구성** — SLAM · Nav2(MPPI) · RViz · 탐색 launch와 설정을 한 폴더에 모아 팀원이 같은 구성으로 돌릴 수 있게 했습니다. ([exploration/](src/rescue_perception/rescue_perception/exploration/README.md))
- **탐색 → 복귀 → 도킹** — 컨트롤러, 정지 판정, 지도 신선도, 복귀 설정, 복귀 명령 순서의 다섯 가지 막힌 곳을 고쳐 탐색 한 사이클을 이었습니다.
- **탐색 임무의 준비 판정 · 실패 처리** — Nav2 lifecycle이 모두 active일 때만 출발을 승인하고, 출발하지 못한 목표와 갈 수 없는 경계를 구분해 실제로 수행한 결과에서만 탐색 결론을 내도록 했습니다.
- **멀티 로봇 통신 · 현장 실기** — Fast DDS Discovery Server 구성, 로봇 Pi 무선 절전 끄기, 큰 영상 중복 수신 제거로 통신을 안정화하고 현장 막힌 곳을 원인별로 정리했습니다.

## 시스템 구성

### 문제 정의

- 지진 직후 건물 안은 사람이 먼저 들어가기 위험하고, **미리 만들어 둔 지도도 쓸 수 없습니다.** 로봇이 지도 없이 지도를 그리면서, 다음에 어디로 갈지를 스스로 정해야 합니다.
- Frontier 탐색 패키지는 대부분 TurtleBot3 · ROS 2 Humble 기준이라 TurtleBot4 · Jazzy에서 되는지부터 확인해야 했습니다.
- 탐색 로봇이 찾은 위치를 다른 로봇이 같은 좌표로 써야 해서, **지도 하나를 두 로봇이 공유**하는 방법이 필요합니다.
- PC 4대와 로봇 2대가 한 Wi-Fi에 있어 RGB · 깊이 영상이 망을 쉽게 막고, 다른 팀 노드가 섞여 들어올 수 있습니다.
- 라이다(0.23 m 평면)는 머리 위 가로대 · 터널 천장을 보지 못합니다.

### 해결 방안

- TB-6는 slam_toolbox + Nav2 위에서 **Frontier(아는 곳과 모르는 곳의 경계)** 를 목표로 골라 탐색합니다. 탐색기는 실기 비교로 고르고, 협업 실행에서는 조정기가 목표를 고르고 `rescue_robot`만 Nav2 목표를 보냅니다.
- 기준 지도를 따로 두지 않고 **TB-6의 SLAM 지도를 복사해 고정**하고, TB-5는 그 고정 지도 위에서 AMCL로 위치를 잡습니다.
- 명령 권한을 한 곳으로 모읍니다. 로봇마다 `task_input`만 Nav2 목표를, `command_watchdog`만 속도 명령을 보내고, 임무는 `mission_coordinator` 하나가 정합니다.
- RGB · 깊이 영상은 로봇 담당 PC만 받고, 운영 PC에는 판정 결과와 작은 미리보기만 보냅니다.
- 터널은 깊이 카메라로 머리 위 여유를 재서 46 cm 이상일 때만 지나가고, 통과 불가 자리는 Nav2 진입 금지 지도로 피합니다.

<div align="center">

### 시스템 아키텍처

<img src="docs/diagrams/system_architecture.png" alt="시스템 아키텍처 — 운영 PC, TB-6 담당 PC, TB-5 담당 PC와 TurtleBot4 두 대" width="820">

### 동작 순서도

<img src="docs/diagrams/mission_flow.png" alt="동작 순서도 — 웹캠 판정, TB-6 탐색, 보고 · 1차 고정, TB-5 구조, 마무리" width="820">

</div>

### 예외 처리

| 상황 | 처리 |
| --- | --- |
| 위치·지도·시각을 모름 | 새 명령을 막고 이유를 남긴다 |
| 두 로봇이 너무 가까움 | 새 명령을 막는다. TB-5가 먼저 가고 TB-6는 비킨다 |
| 지도 고정 세 번째 요청 | 거절 |
| 탐색이 끝났는데 인형이 없음 | TB-5는 출발하지 않고 `NO_SURVIVOR_FOUND` |
| 정지를 확인하지 못함 | `STOP_UNCONFIRMED`, 현장에서 사람이 직접 정지 |

### 명령 처리 시퀀스

<div align="center">
<img src="docs/diagrams/command_flow.png" alt="명령 처리 시퀀스" width="760">
</div>

임무가 끝나거나 취소되면 항상 정지를 확인한다. 확인하지 못하면 `STOP_UNCONFIRMED`로 남기고 새 임무를 막는다.

### 지도 고정

기준 지도는 따로 없다. TB-6의 SLAM 지도를 두 로봇이 같이 쓰고, 한 회차에 두 번까지 복사해서 고정한다.

<div align="center">
<img src="docs/diagrams/map_flow.png" alt="지도 고정 흐름" width="760">
</div>

### PC별 실행

| PC | launch | 하는 일 |
| --- | --- | --- |
| 운영 PC | `operations.launch.py` | 현장 상태 DB, 명령 API, 보고 저장, 웹캠 판정, 영상 중계 |
| 운영 PC | `coordinator.launch.py` | 두 로봇의 임무 결정, 지도 고정 요청 |
| 운영 PC | `python3 -m rescue_console` | 관제 웹 |
| TB-6 담당 PC | `tb6_slam` · `robot` · `map_freeze` | SLAM, Nav2, 정지 감시, 임무 실행, 지도 고정 |
| TB-6 담당 PC | `amr_perception` · `passage_points` · `overhead_passage` | 인형·출구 QR 탐지, 터널 판정 |
| TB-5 담당 PC | `frozen_localization` · `robot` | 고정 지도 위 AMCL, Nav2, 정지 감시, 임무 실행 |
| TB-5 담당 PC | `passage_points` · `overhead_passage` | 터널 판정 |
| Discovery 전용 PC | `fastdds discovery --server-id 0` | ROS 2 발견 서버 |

### 네트워크 구성

<div align="center">
<img src="docs/diagrams/network.png" alt="네트워크 구성" width="700">
</div>

PC와 로봇은 같은 무선망에 있고, Fast DDS Discovery Server로 서로를 찾는다.
최종 구성에서는 모든 PC가 Discovery 전용 PC의 서버(ID 0, UDP 11811)에 붙는다. 로봇 Pi의 서버(TB-5 ID 5, TB-6 ID 6)는 그대로 둔다.
운영 방법은 [Discovery 전용 PC 운영 안내](docs/process/discovery-host.md)에 있다.

### 인식 방식

| 대상 | 방식 | 한계 |
| --- | --- | --- |
| 지진 징후 | 웹캠 화면 전체의 왕복 횟수를 센다. 손 가림, 어두움, 영상 끊김은 판단 보류 | 판정 값은 현장에서 잰 ROI와 임계값에 따라 달라진다 |
| 인형 | OAK-D 영상에서 YOLO26n으로 찾고(`assets/models/best.pt`), 깊이로 거리를 구해 지도 좌표로 바꾼다 | 먼 거리에서 confidence가 낮았다 |
| 인형 소실 | 웹캠 영상에 YOLO26n(`assets/models/webcam-yolo26n-best.pt`) | 소실 후보만으로 구출 완료로 보지 않는다 |
| 출구 | QR을 읽어 허용 목록 글자(`EXIT-1`, `EXIT-2` …)와 같을 때만 출구로 기록한다 | QR이 없으면 TB-5 출발 자리가 출구다 |
| 터널 | 깊이 영상을 점구름으로 바꿔 머리 위 여유를 잰다 | 라이다가 못 보는 높이는 깊이로만 막는다 |

## 핵심 기술 상세

### 1. Frontier 탐색기 3종 실기 비교와 선정

<div align="center">
<img src="docs/readme/explore_compare.png" alt="explore_lite, frontier_exploration_ros2, frontier_toolbox 관측 시간 · 이동 거리 · 확인 영역 비교" width="900">
</div>

SLAM은 지도를 그려 주지만 **다음에 어디로 갈지**는 따로 정해야 했습니다. 후보 5종(explore_lite, frontier_exploration_ros2, frontier_toolbox, RRT_exploration, ARiADNE)을 조사하고, Jazzy에서 돌릴 수 있는 3종을 TB-6 한 대로 같은 조건에서 비교했습니다. 매 회차 새 SLAM 지도로 시작하고, 세 회차의 Nav2 설정 파일이 같은지 SHA256으로 확인했으며, 중단 뒤에는 odom으로 실제 바퀴 정지까지 확인했습니다.

| 알고리즘 | 관측 시간 | odom 이동 거리 | 지도 확인 영역 | 종료 |
| --- | ---: | ---: | ---: | --- |
| **explore_lite** | **29.93 s** | **6.30 m** | 19.62 m² | 자체 종료 · 정지 확인 |
| frontier_exploration_ros2 | 36.60 s | 7.27 m | 19.87 m² | 자체 종료 |
| frontier_toolbox | 136.15 s | 7.30 m | 19.81 m² | 같은 목표 반복 · 정체로 중단 |

frontier_toolbox는 남은 경계가 있는데도 **같은 목표를 약 1초마다 취소 · 재전송**하며 지도가 늘지 않았고, 재전송 설정을 바꿔 다시 시험해도 자체 완료에 이르지 못해 보류했습니다. 선정 기준은 "가장 빠르다"가 아니라 **스스로 끝내고 실제로 멈추는가, 시작 · 중단 · 기록 절차를 다시 쓸 수 있는가, 연결이 단순한가**였습니다. 원자료는 [comparison.csv](docs/evidence/exploration-2026-10-13/comparison.csv)와 회차별 폴더에 있습니다.

> 한계: 알고리즘별 한 회차 관측이라 통계적 우열은 확정하지 않았습니다. "frontier가 없다"는 신호는 전체 공간 탐색 완료를 뜻하지 않습니다. 협업 실기에서는 explore_lite를 그대로 넣지 않고, 조정기가 `search_mode` FRONTIER로 TB-6의 다음 목표를 직접 고릅니다([grid_search](src/rescue_contracts/rescue_contracts/grid_search.py), [search_area.field.json](config/field/search_area.field.json)).

### 2. 탐색 → 복귀 → 도킹 한 사이클

<div align="center">
<img src="docs/readme/explore_return_dock.png" alt="언도킹부터 도킹까지의 흐름과 막힌 곳 다섯 개의 개선 전후" width="900">
</div>

탐색이 끝나면 로봇이 스스로 시작 위치로 돌아와 도킹까지 해야 했는데, 문제가 다섯 개 겹쳐 있었습니다. 한 번에 하나씩 고쳐 탐색 종료 → 복귀(약 38초) → 도킹(`docked`, `stopped`)까지 이었습니다.

| 항목 | 개선 전 | 개선 후 |
| --- | --- | --- |
| 컨트롤러 | 원한 MPPI 대신 DWB로 설정 | FollowPath를 MPPI로 (0.26 m/s · 1.0 rad/s, 후진 0, inflation 0.25 m) ([nav2.yaml](src/rescue_perception/rescue_perception/exploration/nav2.yaml)) |
| 정지 판정 | odom 시각이 PC보다 최대 33 ms 앞서 "정지 아님"으로 거절 | 미래 시각 100 ms까지 허용, 0.5초 연속 정지 조건 유지, 단위 시험 8개 통과 |
| 지도 신선도 | 새 SLAM인데 odom 원점이 남아 옛 지도로 오판 | 운영자가 새 SLAM을 확인하는 옵션, 지도 메시지가 없으면 사전 점검 거절 |
| 복귀 설정 | 탐색 완료 뒤 복귀 설정이 꺼져 있음 | `return_to_init` true |
| 복귀 명령 순서 | 복귀 목표가 기존 목표 취소에 휩쓸려 바로 멈춤 | 취소 응답을 받은 뒤 복귀 목표 전송, 거절 · 실패 로그 추가 |

> 각 항목은 개별 실기 기록 기준이며, 일부 수정은 단독 실험 브랜치에만 있습니다.

### 3. 탐색 임무의 준비 판정과 실패 처리

현장 실습에서 재난 선포 2초 만에 TB-6가 한 걸음도 움직이지 않은 채 임무가 `NO_SURVIVOR_FOUND`로 끝난 일이 있었습니다. 원인은 두 가지가 겹친 것이었습니다.

| 원인 | 수정 |
| --- | --- |
| Nav2 `bt_navigator`가 inactive인데 "준비됨" (액션 서버는 configure 단계에서 생기므로 "서버가 있다"만으로는 참) | lifecycle 관리자 기준으로 **모두 active일 때만** 출발 승인. 거절 시 `TASK_ARM refused <코드> missing=[...]`로 빠진 항목을 로그 · 응답에 남김 |
| 첫 목표가 Nav2에서 거절되자 그 경계를 "가 봤음"으로 막아 몇 초 만에 탐색 종료 | 출발하지 못한 목표는 다시 고르고 `SCOUT_GOAL_NOT_STARTED` 표시, 실패한 경계는 두 번까지 재시도하고 포기한 경계만 남으면 `EXPLORATION_FRONTIERS_FAILED`로 구분 |

"준비됨"이 실제로 일할 수 있는 상태를 뜻하게 됐고, 로봇 쪽 실패와 "갈 수 없음"을 나눠 **실제로 수행한 결과에서만 임무 결론**을 내도록 바뀌었습니다. ([task_site_runtime.py](src/rescue_robot/rescue_robot/task_site_runtime.py), [rescue_coordination ros_node.py](src/rescue_coordination/rescue_coordination/ros_node.py))

같은 맥락에서 깊이 점으로 앞을 막으면 멈추던 통로 정지(`PassageStop`)는 도크 · 벽까지 잡아 **제자리 회전도 못 하는 교착**(시뮬레이션에서 120초 정지)을 만들었습니다. 네 가지 방법을 비교한 뒤 깊이 정지를 빼고, 터널은 높이 판정 결과로 **Nav2 진입 금지 지도**(keepout)를 만들어 피하도록 바꿨습니다([교착 분석](docs/design/passage-stop-deadlock.md), [passage_keepout.py](src/rescue_robot/rescue_robot/passage_keepout.py)).

### 4. 멀티 로봇 통신과 현장 실기

| 증상 | 원인 | 조치 |
| --- | --- | --- |
| TB-5 ping 손실 97~100%, 지연 1초 이상 | 로봇 Pi 무선 절전이 재부팅마다 다시 켜짐, 큰 RGB 영상을 받는 프로세스마다 Wi-Fi로 한 번씩 더 옴 | Pi 무선 절전 · 자동 업데이트 끄기, 준비 점검을 가벼운 `camera_info`로, 같은 영상을 두 곳이 받지 않게 정리 |
| Discovery 전용 PC 재부팅 뒤 전체가 안 보임 | 서버를 터미널에서 띄워 재부팅 뒤 다시 안 뜸 | 실습 순서 맨 앞에 Discovery 서버 · 무선 절전 · 지도 발행 노드 확인 줄 추가 |
| 다른 팀 지도가 우리 `/robot6/map`처럼 표시 | Discovery Server에서는 도메인이 무시돼 같은 서버를 쓰는 다른 노드가 들어옴 | 지도 발행 노드가 `slam_toolbox` 하나인지 확인 |
| 서 있는 TB-6의 위치가 안 나옴 | slam_toolbox 기본값은 0.1 m · 0.1 rad 이상 움직인 스캔만 처리 | 최소 이동 조건 0인 TB-6 전용 SLAM 설정, inactive면 한 번 재활성화 → 정지 상태에서 2 Hz 위치 발행 |

TB-5 launch를 정리하자 로봇 담당 PC 수신량이 **8.3 MB/s → 약 2 MB/s**로 줄고 손실 0%로 회복했습니다([현장 기록](docs/evidence/field-2026-10-15-run1015.md)). 현장 막힌 곳은 원인 · 막는 방법 · 상태로 정리해 [레슨런](docs/process/lessons-learned.md)(LL-12~17)으로 남겼습니다.

### 통합 결과

| 시험 | 결과 |
| --- | --- |
| Frontier 탐색기 3종 실기 비교 | explore_lite 29.93 s · 6.30 m · 자체 종료 · 정지 확인 → 기본 후보 권고 |
| 탐색 → 복귀 → 도킹 (단독 실기) | 탐색 종료 뒤 시작 위치 복귀 약 38초, `docked` · `stopped` 확인 |
| 서 있는 TB-6 위치 발행 | 전용 SLAM 설정으로 2 Hz |
| 현장 통신 정리 | 로봇 담당 PC 수신 8.3 → 약 2 MB/s, 손실 0% |
| 인형 탐지 YOLO26n (팀) | test mAP50-95 99.38%, 2.2 m에서 confidence 0.98 ([결과](docs/implementation/yolo26n-v2-results.md)) |
| 깊이 보정 (팀) | 보정 계수 0.9594, 실측 82 cm 기준 보정 후 82.2~82.8 cm ([기록](docs/implementation/depth-click-calibration.md)) |
| Gazebo 시뮬레이션 | 웹캠 지진 → TB-6 자동 탐색 → 지도 고정까지 동작 |

> 결과는 각 기능의 단독 시험 기준입니다. 현장에서 두 로봇 전체 시나리오(인형 발견 → TB-5 출동 → 출구 도착)는 끝까지 완주하지 못했고, 시뮬레이션에서도 TB-5 접근 지점 문제(`SUPPORT_APPROACH_NOT_FREE`)로 출동 직전에 멈췄습니다. 중간 목표 성공을 경계 탐색 완료로 처리하는 조기 종료 문제는 [핵심 로직 감사](docs/evidence/audit-2026-10-16-sim-core.md)에 재현 방법과 함께 남겼습니다.

## 트러블슈팅

| 문제 | Before | After |
| --- | --- | --- |
| ⭐ 1. 어떤 탐색기를 쓸지 정하는 문제 | 지도 수치가 가장 좋은 탐색기가 4회 중 0회 완료 | 스스로 끝내고 멈추는 explore_lite 선정 |
| ⭐ 2. 탐색 뒤 복귀 목표가 바로 취소됨 | 복귀 실패 | 복귀 약 38초 → 도킹 완료 |
| 3. 멈춰 있는데 "정지 아님"으로 거절 | 33ms 시각 차이로 출발 거절 | 사전 점검 통과 (docked · stopped) |
| 4. 새 지도를 옛 지도로 잘못 판단 | 도킹 위치가 엉뚱하게 표시 | 운영자 확인 + 지도 없으면 거절 |

### ⭐ 1. 지도 수치가 가장 좋은 탐색기가 한 번도 끝나지 않던 문제

- 🔍 **상황** 지도 없는 현장에서 TB-6가 다음 갈 곳을 스스로 정해야 했습니다. Jazzy에서 돌아가는 Frontier 탐색기 3종을 같은 장소 · 같은 Nav2 설정(설정 파일 해시까지 동일) · 매번 새 SLAM 지도로 비교했습니다.
- 🔴 **문제** 벽 일치도가 가장 높은 frontier_toolbox(99.54%)는 남은 경계가 있는데도 **같은 목표를 반복 전송하며 멈춰** 있었습니다. 재전송 설정을 끄고 3번 더 시험해도 정체 · 예외 종료 · 벽 걸림으로 **4번 중 0번** 끝났습니다.
- 🟡 **원인** 지도 정확도는 세 탐색기 차이가 1cm 미만(지도 해상도 5cm)으로 사실상 같았습니다. 실제 운용에서 갈린 것은 **스스로 끝내고 실제로 멈추는가**였습니다.
- 🔵 **수정** 선정 기준을 "가장 정확한 것"에서 **자체 종료 · 실제 정지 확인 · 시작/중단 절차 재사용**으로 바꿨습니다. explore_lite를 골라 팀원이 같은 구성으로 돌릴 수 있게 실행 설정을 공유했습니다.
- 🟢 **결과** explore_lite는 29.93초에 자체 종료하고 실제 정지까지 확인됐습니다. 각 1회 시험이라 성능 우열로 일반화하지 않았다는 점도 함께 적었습니다.

### ⭐ 2. 탐색이 끝나도 시작 위치로 돌아오지 못하던 문제

- 🔴 **문제** 탐색이 끝나면 시작 위치로 돌아와 도킹해야 했는데, 첫 회차에서 복귀 목표가 바로 취소되며 로봇이 멈췄습니다.
- 🟡 **원인** 두 가지가 겹쳐 있었습니다.
  - 탐색 완료 뒤 복귀 설정(`return_to_init`)이 꺼져 있었습니다.
  - 기존 목표 취소와 새 복귀 목표 전송 순서가 엇갈려, 복귀 목표가 취소에 휩쓸린 것으로 추정했습니다.
- 🔵 **수정** 복귀 설정을 켜고, explore_lite 코드에서 **기존 목표의 취소 응답을 받은 뒤** 복귀 목표를 보내도록 바꿨습니다. 복귀 거절 · 실패 로그도 추가했습니다.
- 🟢 **결과** 탐색 종료 → 복귀 약 38초 → 도킹 완료(docked, stopped)까지 한 사이클이 이어졌습니다. 반복 성공률은 아직 확인하지 않았습니다.

### 3. 멈춰 있는 로봇을 "정지 아님"으로 판단해 출발을 거절하던 문제

- 🔴 **문제** 도킹된 채 서 있는 로봇인데도 실행기가 "정지 아님"으로 보고 탐색 시작을 거절했습니다.
- 🟡 **원인** 로봇이 보낸 odom 메시지의 시각이 PC 시계보다 **최대 33ms 앞서**, 미래 시각 메시지를 버리고 있었습니다.
- 🔵 **수정** 미래 시각을 **100ms까지만** 허용하고, 정지 속도와 0.5초 연속 확인 조건은 그대로 유지했습니다.
- 🟢 **결과** 단위 시험 8개 통과, 실제 로봇 사전 점검에서 docked · stopped 확인.

### 4. 새로 만든 지도를 이전 지도로 잘못 판단하던 문제

- 🔴 **문제** SLAM을 새로 켰는데 도킹 위치가 지도 원점이 아닌 (-3.70, 0.82)로 나타나, 실행기가 이전 지도로 판단했습니다.
- 🟡 **원인** 새 SLAM을 켜도 로봇의 odom 원점은 그대로 남아 있어서, 위치만으로는 새 지도인지 가릴 수 없었습니다.
- 🔵 **수정** 도킹 위치에서 새 SLAM을 시작했음을 **운영자가 확인하는 옵션**(`--confirm-fresh-slam`)을 넣고, 지도 메시지가 아예 없으면 사전 점검에서 거절하도록 했습니다.
- 🟢 **결과** 새 SLAM 실행 뒤 사전 점검에서 MAP_FRESH_OPERATOR_CONFIRMED · PRECHECK_OK 확인.

## ROS 2 인터페이스 · 설정

```text
Topic     /rescue/site_events (SiteEvent)                       웹캠 → 조정기, db_writer
          /rescue/observations (TargetObservation)              인형 관측 → target_locator
          /rescue/target_locations · /rescue/exit_location      인형·출구 지도 좌표 → 조정기
          /robot6/map (OccupancyGrid)                           TB-6 실시간 SLAM 지도
          /rescue/map/frozen · /rescue/map/frozen_revision      고정 지도, 판 번호
          /rescue/robots/<id>/status · pose · map_state         실행기 → 조정기, db_writer
          /rescue/system_state (SystemState)                    임무 상태
          /rescue/reports (RescueReport) → /rescue/report_receipts (ReportReceipt)
          /rescue/robots/<id>/overhead_passages (JSON)          터널 판정 목록
          /rescue/cameras/cam_fixed/debug_image/compressed      웹캠 판정 화면
Action    /rescue/robots/<id>/execute_task (ExecuteTask)        조정기 → 로봇 실행기
Service   /rescue/operator_command (SubmitOperatorCommand)      db_writer → 조정기
HTTP      운영 PC   POST /api/operator-commands · GET·POST /api/webcam
          관제 웹   rescue_console (Flask), 현장 상태 DB는 읽기만
```

- 로봇 ID는 `robot_a`(TB-6, `/robot6`), `robot_b`(TB-5, `/robot5`)다.

- 메시지 정의는 [rescue_interfaces](src/rescue_interfaces/README.md), 계약은 [contracts.md](docs/design/contracts.md)에 있다.

| 설정 파일 | 내용 |
| --- | --- |
| [`tb6_slam.launch.py`](src/rescue_bringup/launch/tb6_slam.launch.py) | TB-6 SLAM + Nav2. TurtleBot4 `slam.yaml`에서 최소 이동 조건만 0으로 |
| [`exploration/nav2.yaml`](src/rescue_perception/rescue_perception/exploration/nav2.yaml) | 탐색 단독 실기용 Nav2. FollowPath MPPI, 0.26 m/s · 1.0 rad/s |
| [`exploration/explore.yaml`](src/rescue_perception/rescue_perception/exploration/explore.yaml) | explore_lite 탐색 설정 |
| [`config/field/search_area.field.json`](config/field/search_area.field.json) | 협업 실기 탐색 구역, `search_mode` FRONTIER |
| [`config/robots/`](config/robots/) | 로봇별 설정(`robot_a` = TB-6, `robot_b` = TB-5), Nav2 기준 설정 |
| [`config/deployment.example.json`](config/deployment.example.json) | 배포 프로파일 예시 |

## 실행 방법

### 실행 환경

#### 운영체제 환경

| 항목 | 값 |
| --- | --- |
| OS | Ubuntu 24.04 LTS |
| ROS 배포판 | ROS 2 Jazzy |
| Python | 3.12 (CI는 3.10 ~ 3.12) |
| 빌드 | colcon |
| DB | SQLite |
| 통신 | Fast DDS (`rmw_fastrtps_cpp`), Discovery Server |

#### 개발 PC

| 항목 | 값 |
| --- | --- |
| PC | MSI Pulse 16 AI C1VGKG (노트북) |
| CPU | Intel Core Ultra 9 185H, 22스레드 |
| 메모리 | 31 GiB |
| GPU | NVIDIA GeForce RTX 4070 Laptop (드라이버 580.178.04), Intel Arc Graphics |
| 저장장치 | WD PC SN560 NVMe 1 TB |
| OS | Ubuntu 24.04.5 LTS, 커널 7.0.0-38-generic |
| ROS 2 | Jazzy (`ros-jazzy-desktop` 0.11.0, `navigation2` 1.3.13, `slam-toolbox` 2.8.5) |
| Python | 3.12.3 |

#### 사용한 장비 목록

##### 로봇 · 센서 · 카메라

<div align="center">
<img src="docs/diagrams/hardware_stack.png" alt="장비 구성" width="760">
</div>

| 장비 | 모델 | 비고 |
| --- | --- | --- |
| 로봇 ×2 | TurtleBot4 (Create 3 + Raspberry Pi 4B) | TB-6 탐색(`robot_a`, `/robot6`), TB-5 구조(`robot_b`, `/robot5`) |
| 로봇 카메라 | OAK-D-Pro | RGB + depth. 인형 탐지와 터널 높이 판정에 쓴다 |
| 라이다 | RPLIDAR A1M8 | 360° 2D 스캔. SLAM과 장애물 회피 |
| 고정 웹캠 | DRGO WC720 | 지진 징후 판정, 인형 소실 감시. 운영 PC에 USB로 연결 |
| 출구 표시 | QR 코드 | 허용 목록 글자와 같을 때만 출구 |
| 구조 대상 | 인형 | |
| PC ×4 | 운영 PC, TB-6 담당 PC, TB-5 담당 PC, Discovery 전용 PC | 시험 중에는 TB-6·TB-5 담당 PC를 한 PC에서 돌리기도 한다 |

- 로봇은 한 번에 한 사람만 움직인다. 언도크, 도킹, 이동 전후에 팀에 알린다.
- 로봇에는 패키지를 설치하거나 업그레이드하지 않는다. 설정을 바꿀 때는 백업과 되돌리는 방법을 남기고 승인을 받는다.

##### 작업대 · 작업물

<div align="center">
<img src="docs/diagrams/arena_map.png" alt="작업대 배치" width="560">
</div>

작업대 전체는 343 × 557 cm이고 메인 구역(343 × 356 cm)과 로봇 구역(343 × 201 cm)으로 나뉜다. 치수 원본은 [arena_map_source.svg](docs/diagrams/arena_map_source.svg)다.

| 번호 | 구성 | 크기 | 비고 |
| --- | --- | --- | --- |
| 1 | 관제 박스 | 80 × 140 cm | 노트북, 공유기, 카메라 삼각대 |
| 2 | 박스 기둥 | 50 × 63 cm | |
| 3 | 기둥과 벽 | 기둥 26 × 28 cm, 벽 92 cm | |
| 4 | 터널 2 | 72 × 81 cm | 통과 불가 |
| 5 | 터널 1 | 68 × 45 cm | 높이 47 cm, 통과 가능 |
| 6 | 흰 박스 칸 | 135 × 45 cm | 막힌 칸, 안에 흰 박스(46 × 36 cm) |
| 7 | 인형 | | 메인 구역, 터널 2 바로 왼쪽 |
| 8 | TB-6, TB-5 | 지름 약 34 cm | 로봇 구역 아래쪽 도크 |

#### 의존성

##### ROS 2 (apt)

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-depth-image-proc \
  ros-jazzy-image-proc ros-jazzy-cv-bridge ros-jazzy-irobot-create-msgs \
  ros-jazzy-rmw-fastrtps-cpp
```

| 패키지 | 주요 의존 (`package.xml`) |
| --- | --- |
| `rescue_interfaces` | `rosidl_default_generators`, `action_msgs`, `geometry_msgs`, `nav_msgs` |
| `rescue_robot` | `rclpy`, `nav2_msgs`, `irobot_create_msgs`, `tf2_ros`, `rescue_interfaces` |
| `rescue_perception` | `rclpy`, `cv_bridge`, `message_filters`, `tf2_ros`, `python3-opencv`, `rescue_interfaces` (ultralytics, torch는 pip) |
| `rescue_bringup` | `launch_ros`, `nav2_amcl`, `slam_toolbox`, `turtlebot4_navigation`, `turtlebot4_viz` |

`turtlebot4_*`는 `src/vendor/turtlebot4`, `src/vendor/turtlebot4_desktop`을 같이 빌드한다.
`rescue_contracts`, `rescue_mapping`, `rescue_console`은 ROS 없이 import된다.

##### Python (pip)

버전을 고정한 파일은 없다. 아래는 개발 PC에 깔린 버전이고, CI에서 고정하는 건 `flask==3.1.3`뿐이다.

```text
ultralytics 8.4.170 · torch 2.14.1 · torchvision 0.29.1
opencv-python 4.9.0.80 · numpy 1.26.4 · scipy 1.11.4 · Pillow 10.2.0
Flask 3.1.3 · pydantic 1.10.14 · PyYAML 6.0.1
pytest 9.1.1
```

##### 관제 웹

관제 웹(`rescue_console`)은 Flask가 HTML을 그려서 보내는 방식이다. 프론트엔드 빌드와 npm 의존성은 없다.

```text
Flask 3.1.3 (pip)
```

### 실행 순서

자세한 명령은 [rescue_bringup README](src/rescue_bringup/README.md)의 「현장 실행 순서」에 있다.

#### 0. 빌드와 환경 (모든 PC, 처음 한 번)

```bash
colcon build --packages-up-to rescue_bringup
source install/setup.bash
export ROS_DOMAIN_ID=<프로파일 domain_id>
export ROS_DISCOVERY_SERVER='<Discovery 전용 PC>:11811'
python3 scripts/field/preflight_role.py --role <host id>   # 전부 PASSED여야 다음으로
```

#### 1. Discovery 전용 PC

```bash
/usr/bin/fastdds discovery --server-id 0 --ip-address <DISCOVERY_HOST_IP> --port 11811
```

ROS를 source한 셸에서는 `fastdds` 대신 `/usr/bin/fastdds`를 쓴다.

#### 2. 운영 PC

```bash
ros2 launch rescue_bringup operations.launch.py profile_path:=<profile.json> ...
python3 -m rescue_console --accounts <계정 DB> --site-state <site_state.sqlite3> \
  --operations http://127.0.0.1:<api 포트> --camera <launch 로그의 값>
ros2 launch rescue_bringup coordinator.launch.py profile_path:=<profile.json> ...
```

조정기는 로봇 launch를 띄운 PC와 다른 PC에서 띄운다.

#### 3. TB-6 담당 PC · TB-5 담당 PC

```bash
# TB-6 담당 PC (robot_a)
ros2 launch rescue_bringup tb6_slam.launch.py profile_path:=<profile.json> field_path:=$F robot_id:=robot_a
ros2 launch rescue_bringup passage_points.launch.py ... robot_id:=robot_a
ros2 launch rescue_bringup overhead_passage.launch.py ... robot_id:=robot_a
ros2 launch rescue_bringup robot.launch.py ... robot_id:=robot_a
ros2 launch rescue_bringup map_freeze.launch.py ... output_dir:=<회차마다 새 절대 경로>   # TB-6가 움직이기 전에

# TB-5 담당 PC (robot_b)
ros2 launch rescue_bringup passage_points.launch.py ... robot_id:=robot_b
ros2 launch rescue_bringup overhead_passage.launch.py ... robot_id:=robot_b
ros2 launch rescue_bringup frozen_localization.launch.py ... robot_id:=robot_b
ros2 launch rescue_bringup robot.launch.py ... robot_id:=robot_b
```

#### 4. 배선 점검과 실행

```bash
ros2 daemon stop && ros2 daemon start
python3 scripts/field/wiring_check.py ...    # 전부 PASSED여야 로봇을 움직인다
```

두 로봇을 arm하고 웹캠 앞에서 흔들림을 만들면 TB-6 탐색이 시작된다.
인형을 찾으면 1차 고정과 함께 TB-5가 출동한다. 탐색이 끝나면 2차 고정을 하고, TB-6는 `tb6_slam`을 끈 뒤 `frozen_localization.launch.py robot_id:=robot_a`를 띄운다.
TB-5가 출구에 도착하면 끝난다.

#### 정지

```bash
bash scripts/field/stop_robot.sh /robot6      # TB-5는 /robot5
```

그래도 움직이면 사람이 로봇을 들어 올린다. 정지 수단은 웹 연결에 의존하지 않는다.

#### 로컬 검사 (로봇 없이)

```bash
python3 -I scripts/run_tests.py
python3 -I scripts/check_docs.py
PYTHONPATH=src/rescue_bringup python3 -m rescue_bringup config/deployment.example.json
```

`STATIC CONFIG VALID`는 설정 파일 검사만 통과했다는 뜻이다. 로봇이나 ROS 그래프를 확인한 건 아니다.

## 프로젝트 구조

```text
ROKEY-7/
├── src/                     # ROS 2 패키지
│   ├── rescue_contracts/    # 공통 오류·ID·시각·임무 수락 계약 (ROS 없음)
│   ├── rescue_interfaces/   # msg, srv, action 정의
│   ├── rescue_mapping/      # 3D 좌표, 변환 검증, 지도 revision
│   ├── rescue_perception/   # RGB-D 관측, 탐지, 웹캠 판정, 출구 QR
│   ├── rescue_robot/        # 임무 실행, Nav2 어댑터, 정지 판정, 지도 고정
│   ├── rescue_coordination/ # 임무 배정, 접근 확인, 통로 점유, 임무 조정기
│   ├── rescue_operations/   # 보고 장부, 현장 상태 DB, db_writer, report_node
│   ├── rescue_console/      # 관제 웹 (Flask)
│   ├── rescue_bringup/      # launch, 배포 프로파일 검사, 합성 리허설
│   └── vendor/              # 외부 패키지 (m-explore-ros2, turtlebot4)
├── config/                  # 배포 프로파일, 로봇·현장 설정, Nav2 설정
├── assets/
│   ├── models/              # YOLO26n 가중치 (best.pt, webcam-yolo26n-best.pt)
│   └── manifest/            # 모델·지도 출처와 해시
├── scripts/                 # 검사 도구, 현장 도구 (preflight, wiring_check, stop_robot.sh)
├── tools/                   # 탐지 평가, bag 재생, depth 보정, diagrams/(그림 소스)
├── tests/                   # 단위·통합 시험
└── docs/                    # 요구, 설계, 구현, 현장 기록, diagrams/(README 그림)
```

## 팀

| 이름 | 역할 | 담당 |
| --- | --- | --- |
| 백승민 | PM · 프로젝트 총괄 / 시스템 설계 | 일정 · 요구사항 관리, 시스템 설계, 발표 자료 |
| 정해윤 | 재난 감지 / 알고리즘 | 지진 징후 · 영상 분석, 탐색 알고리즘 선택 |
| 박세준 | AI Vision / 객체 인식 | 요구조자 탐지 모델, RGB-D 위치 추정 |
| 임재범 | 임무 제어 / 중앙 관제 웹 | 임무 흐름 · 출동 명령, 관제 웹 개발 및 운영 |
| 박주은 | 상태 모니터링 / 통합 | 로봇 · 임무 상태 DB 기록, 시스템 통합 및 검증 |
| **이태규** | **SLAM / 자율 탐색** | **TB-6 지도 생성 · 공유, 자율 탐색 · 주행 제어** |
| 전제환 | AMR / 구조 지원 | TB-5 구조 지점 접근, 장애물 회피 · 안전 정지 |

## 회고

- **알고리즘은 가장 정확한 것보다 끝까지 멈추고 반복할 수 있는 것을 고른다.** 지도 수치가 가장 좋던 탐색기는 4번 중 한 번도 끝나지 않았고, 자체 종료와 정지를 확인할 수 있는 explore_lite가 실제 운용에 맞았습니다.
- **"준비됨", "정지", "새 지도" 같은 상태는 실제로 확인해야 한다.** 33ms 시각 차이 하나로 정지한 로봇이 출발을 거절당했고, 상태를 추정하지 않고 확인하는 절차를 넣은 뒤에야 탐색 → 복귀 → 도킹이 이어졌습니다.

## 문서 · 참고

| 문서 | 내용 |
| --- | --- |
| [시뮬레이션 핵심 로직 감사](docs/evidence/audit-2026-10-16-sim-core.md) | TB-6 탐색·TB-5 접촉 수거의 누락, 재현 방법, 최신 main 정정 및 후속 담당 범위 |
| [AMR 레인 작업 기록과 책임 주장 검증](docs/process/amr-lane-record-2026-10-16.md) | AMR 코드·설정 PR 비율(146개 중 임재범 138·전제환 2), 전제환 작업 기록, 「계약 때문에 실습 못 함」 주장의 검증, 10-15 실기 원인 |
| [탐색 알고리즘 선정안](docs/implementation/exploration-algorithm-selection-2026-10-13.md) | Frontier 탐색기 3종 비교 결과와 explore_lite 권고 |
| [탐색 실기 기록](docs/implementation/exploration-field-results-2026-10-13.md) | 회차별 조건 · 결과 · 원자료 |
| [explore_lite 단독 실기 인계](src/rescue_perception/rescue_perception/exploration/README.md) | SLAM · Nav2 · 탐색 실행 구성 |
| [통로 정지 교착 분석](docs/design/passage-stop-deadlock.md) | 깊이 정지 교착 원인과 방법 비교 |
| [레슨런](docs/process/lessons-learned.md) | 현장 실습에서 남긴 교훈 |
