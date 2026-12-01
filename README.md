# cap_robot · ROS 2 Humble

두 대의 xArm6가 자연어 명령에 따라 물체를 집어 옮기고, 바구니에 재료를 쌓거나 두 손잡이를 잡아 함께 운반하는 패키지입니다. Workstation은 전체 계획(Guidebook)을 발행하고 각 Agent는 자신의 카메라와 로봇 좌표계를 사용해 작업을 수행합니다.

이 문서의 수치는 패키지에 포함된 [Agent 1 설정](config/agent1.yaml), [Agent 2 설정](config/agent2.yaml), [재료 프로필](cap_robot/object_profiles.py) 기준입니다. 설치된 노드의 실제 파라미터는 `ros2 param get`으로 확인할 수 있습니다.

## 배치 구조

| 컴퓨터 | 실행 | 역할 |
|---|---|---|
| 연구실 컴퓨터 | `ros2 launch cap_robot workstation.launch.py` | 고정 RealSense, ArUco TF, 손잡이 인식, **공용 구역 토큰 매니저(`zone_token_manager`)** |
| 연구실 컴퓨터 | `ros2 run cap_robot workstation_llm` | 자연어 해석, 전체 계획 작성, Agent 검토 수집, 최대 1회 재계획 |
| 노트북 1 | `ros2 launch cap_robot agent1.launch.py` | Agent 1 LLM, YOLO perception, xArm6(192.168.1.218) 실행 |
| 노트북 2 | `ros2 launch cap_robot agent2.launch.py` | Agent 2 LLM, YOLO perception, xArm6(192.168.1.198) 실행 |

모든 컴퓨터에서 같은 `ROS_DOMAIN_ID`와 호환되는 DDS 설정을 사용해야 합니다.

## 태스크 실행 흐름

### 일반 Pick-and-Place

1. Workstation LLM이 의미적 Guidebook과 의존성을 작성합니다.
2. READY Task마다 각 Agent LLM이 자신의 perception으로 실행 후보를 만듭니다.
3. Task claim 방식으로 실행 Agent를 결정합니다.
4. `/agent_task` 경로와 TF 변환, SDK 안전 상자 검사 및 xArmAPI 실행기를 사용합니다.

### 바구니 양팔 협동

1. `yolo_extra_perception`이 고정 카메라의 파란 스티커 두 개를 손잡이로 검출합니다.
2. 손잡이 좌표와 각 Agent의 접근 가능성을 `/perception/yolo_extra`에 JSON으로 발행합니다.
3. Workstation LLM이 두 손잡이 배정과 전체 공유 `actions`를 작성합니다.
4. 두 Agent LLM이 계획을 각각 승인 또는 거부합니다.
5. 하나라도 거부하면 Workstation LLM이 전체 계획을 **한 번만** 다시 작성합니다.
6. 승인 후 각 action에서 두 Agent가 `READY → GO → DONE/FAILED` barrier를 통과합니다.
7. 파지 후 이동은 `cooperative_move_relative`만 허용됩니다.

동기화는 ROS 메시지 기반의 단계 barrier이며 실시간 제어 버스는 아닙니다. 두 노트북의
네트워크 지연 편차가 크면 `step_start_delay_sec`를 늘리십시오.

### 공용 구역(A+B) 충돌 방지 — 토큰(Mutex)

일반 작업의 공용 구역 진입은 `robot_agent`가 `workspace_0`의 Pick·Place 좌표로 판정합니다. 토큰 한 개로 두 Agent의 구역 점유 순서를 정합니다.

- **구역 정의**: `SHARED_ZONE` 사각형(`workspace_0` 절대좌표, mm). 기본값
  `x∈[150,450]`, `y∈[-50,500]`. `agent*.yaml`의 `shared_zone_x_min/x_max/y_min/y_max`,
  `shared_zone_margin_mm`로 조정합니다.
- **일반 Pick·Place**에서 Pick 지점이 구역 안이면 첫 `move_to_object` 전에 토큰을 확보합니다. Place 지점이 안쪽이거나 Pick→Place 선분이 구역을 지나면 첫 `move_to_place` 전에 확보합니다. 좌표가 불명확하면 첫 Pick 접근 전부터 토큰을 요구합니다. 경로가 구역 밖에 있으면 각 Agent가 병렬로 작업할 수 있습니다.
- **양상추 적층 비전 보정**에서는 경로가 구역 밖에 있어도 관측 이동 전에 토큰을 확보합니다. 토큰과 SDK 안전 상자가 모두 활성화되어야 이 작업을 실행할 수 있습니다.
- **바구니 협동 운반**에서는 coordinator 한 대가 협동 구간 전체의 토큰을 확보하고, 두 Agent는 각 이동 단계를 barrier로 동기화합니다.

- **매니저**(`zone_token_manager`, 시스템 전체 1개): `holder` 1명 + FIFO 대기열.
  반납 시 대기 중인 상대에게 우선 이전(공정 큐), 재요청자는 큐 뒤로. grant마다 `epoch`가
  증가하여 lease 회수 후 지각 반납은 무시됩니다.
- **lease / 하트비트**: grant에 `lease_sec`(기본 45초) 만료 시각이 붙고, 보유 중인
  Agent는 `lease_sec/3`마다 재-acquire로 갱신합니다. 홀더 프로세스가 죽으면 lease 만료로
  자동 회수됩니다. 일반 작업의 획득 대기 한도는 60초입니다. 협동 작업은 토큰 대기 한도와 단계 동기화 한도 중 작은 값(현재 30초)을 사용합니다.
- **끄기**: `zone_token_enabled: false`로 일반 작업의 구역 게이트를 끌 수 있습니다. 이 설정에서는 양상추 적층 비전 보정의 시작 조건을 충족하지 못합니다.

> `agent*.yaml`의 `zone_token_lease_sec`와 `workstation.launch.py`의
> `zone_token_manager` `lease_sec`을 같은 값으로 유지하십시오.

## 주요 토픽

| 토픽 | 형식 | 용도 |
|---|---|---|
| `/mission/guidebook` | `std_msgs/String` JSON | Workstation 전체 계획 |
| `/mission/task_claim` | `std_msgs/String` JSON | 일반 Task claim |
| `/mission/task_status` | `std_msgs/String` JSON | `plan`, `task`, `step` 상태 |
| `/agent_task` | `std_msgs/String` JSON | 일반/협동 실행 메시지 |
| `/perception/yolo_extra` | `std_msgs/String` JSON | 손잡이 및 Agent별 접근성 |
| `/basket/handle_0_pose` | `geometry_msgs/PoseStamped` | workspace_0 기준 손잡이 0(m) |
| `/basket/handle_1_pose` | `geometry_msgs/PoseStamped` | workspace_0 기준 손잡이 1(m) |
| `/zone_token/request` | `std_msgs/String` JSON | 공용 구역 토큰 `acquire`/`release`/`abandon` (Agent → 매니저) |
| `/zone_token/state` | `std_msgs/String` JSON (latched) | 현재 `holder`, `queue`, `epoch`, `lease_remaining_sec` (매니저 → 전체) |

## 빌드 및 실행 환경

```bash
source /opt/ros/humble/setup.bash
cd ~/capstone_ws
rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install -r src/cap_robot/requirements.txt
colcon build --packages-select cap_robot --symlink-install
source install/setup.bash
```

각 실행 터미널에서 ROS 2 Humble과 작업공간의 `install/setup.bash`를 불러온 뒤 위 배치 표의 명령을 실행합니다. 자연어 명령은 `workstation_llm` 터미널에 입력합니다.

Ollama에는 연구실 컴퓨터의 Workstation 모델과 각 노트북의 Agent 모델이 준비되어야
합니다. 기본값은 각각 `qwen3.8:27b`, `gemma4:e4b`이며 YAML/ROS 파라미터로 변경할 수
있습니다.

Agent LLM의 thinking은 각 `agent*.yaml`의 `llm_think`로 제어합니다. 실행 중에도 다음
명령으로 변경할 수 있으며, 변경값은 다음 LLM 요청부터 적용됩니다.
`true`이면 Ollama의 추론 토큰과 최종 JSON 응답이 각 노드를 실행한 터미널에 실시간으로
분리 출력됩니다. Workstation LLM도 기본적으로 thinking이 켜져 있습니다.

```bash
# Agent 1 thinking 켜기/끄기
ros2 param set /agent1/robot_agent_node llm_think true
ros2 param set /agent1/robot_agent_node llm_think false

# Agent 2 thinking 켜기/끄기
ros2 param set /agent2/robot_agent_node llm_think true
ros2 param set /agent2/robot_agent_node llm_think false

# Workstation thinking 켜기/끄기
ros2 param set /workstation_llm llm_think true
ros2 param set /workstation_llm llm_think false
```

## 빵·양상추·햄 모델 통합

두 Agent는 `models/yolo11m-seg.pt`와 `models/yolo-bread-lettuce-ham.pt`를 함께
로드합니다. 추가 모델은 segmentation 모델이며 클래스는 `0: bread`, `1: lettuce`,
`2: ham`입니다. 인식 결과는 각각 **빵**, **양상추**, **햄**으로 기존 Agent
perception에 들어갑니다.
마스크와 정렬 depth로 구한 위치·yaw를 `workspace_0` 좌표로 변환하고,
기존 `latest_poses`와 `current_detected_items`를 통해 Agent LLM의 target 및
relative_object reference 선택에 사용합니다. 각 모델에는 시각화 전 원본 영상을 입력합니다.

모델 간 검출 박스의 IoU가 `yolo_cross_model_iou_threshold`(기본 0.6) 이상이면
`yolo_model_paths`의 뒤쪽 모델을 우선합니다. 예를 들어 같은 빵에 기본 모델의
`apple`과 재료 전용 모델의 `bread`가 겹치면 `bread`만 화면과 Agent 인식 목록에
남습니다. 별도 위치의 사과와 같은 모델에서 검출한 여러 빵은 유지합니다.
임계값을 낮추면 중복을 더 많이 제거하지만, 실제로 겹쳐 있는 서로 다른 물체도
제외할 수 있으므로 현장 영상에 맞게 조정하세요.

모델은 패키지 share 디렉터리 기준 상대 경로로 로드합니다. 새 모델을 배치한 뒤
각 Agent 실행 환경에서 아래 명령으로 설치 목록과 설정을 갱신하세요.

```bash
cd ~/capstone_ws
colcon build --packages-select cap_robot --symlink-install
source install/setup.bash
```

시작 로그의 `YOLO model loaded`에서 두 모델의 파일명과 재료 모델의 세 클래스(`bread`, `lettuce`, `ham`)를 확인합니다.
재료 인식은 각 Agent의 카메라에서 수행하며, `/perception/yolo_extra`는 기존
고정 카메라의 바구니 손잡이 인식용입니다.

### 여러 물체의 개별 기억

같은 종류의 물체도 `빵_1`, `빵_2`, `햄_1`처럼 개별 ID로 `latest_poses`에 저장하며,
`current_detected_items`와 Agent LLM에도 전체 ID 목록 및 개체별 좌표를 전달합니다.
화면의 `Bread_1`, `Bread_2` 표기로 각각 확인할 수 있습니다. 깊이/TF 변환이
성공한 물체만 실행 후보에 들어갑니다.

이전 workspace 위치와 같은 클래스의 새 검출을 일대일로 매칭하므로 검출 순서가
바뀌어도 ID를 유지합니다. 기본 매칭 거리는 60 mm이며, 잠시 가려진 물체의 ID는
마지막 관측 후 3초간 기억합니다. 미검출 물체의 과거 좌표는 현재 실행 후보에서
제외합니다. `agent*.yaml`의 `object_match_distance_mm`,
`object_memory_retention_sec`로 조정할 수 있습니다.

LLM의 `target`과 `relative_object.reference`는 정확한 ID를 선택합니다. 클래스
이름만 받은 구버전 입력은 해당 종류가 하나일 때만 허용하며, 여러 개면 임의 선택하지
않습니다. `빵_2`에도 빵의 그리퍼·배치 자세를 적용하며 `assembly.material`은
계속 `빵`처럼 종류 이름을 사용합니다.

ID는 Agent별 프로세스 내부 값이며 재시작 시 초기화됩니다. 기억 시간이 지나거나
물체가 매칭 거리보다 크게 이동하면 새 ID가 붙습니다. 가까운 동종 물체가 교차하거나
겹치는 경우의 동일성, Agent 간 동일 물체 ID 공유, 집어 옮긴 물체의 재식별은
보장하지 않습니다. 실제 검출 품질과 파지 자세는 카메라·로봇 환경에서 확인해야 합니다.

## 실기 통합 체크리스트

패키지에 포함된 두 Agent 설정은 모두 **`dry_run: false`**입니다. 아래 순서로 장비를 점검할 때는 Agent를 시작하기 전에 두 노드에 적용할 `dry_run` 값을 먼저 확인합니다. `true`에서도 xArm 연결, 오류 초기화, 모션 활성화, 그리퍼 활성화는 수행합니다. 장비 없이 검사하려면 [로봇 없이 테스트](#로봇-없이-테스트)의 pytest 명령을 사용합니다.

1. **통신과 연결** — 세 컴퓨터에서 `ROS_DOMAIN_ID`와 DDS 통신 설정을 확인합니다. 워크스테이션과 두 Agent를 시작한 뒤 `ros2 node list`에서 서로의 노드가 보이는지, Agent 로그의 로봇 IP가 배치 표와 일치하는지 확인합니다. 노드 검색이 불안정하면 네트워크 인터페이스, 방화벽과 Wi-Fi 절전 설정을 확인합니다.
2. **TF와 카메라** — `aruco_calib`가 초기 표본을 모아 `workspace_0`를 `/tf_static`에 고정했는지 확인합니다. 아래 명령으로 두 로봇 base에서 본 작업대의 위치·방향을 실제 설치와 비교합니다. 각 노트북에서는 해당 Agent의 TCP와 RealSense optical frame 사이 hand-eye TF도 확인합니다.
3. **손잡이와 공용 구역** — 바구니를 움직여 두 손잡이 좌표의 축·부호가 실제 이동과 일치하는지 확인합니다. `/perception/yolo_extra`에서 `valid`, 두 손잡이, Agent별 `within_safety_box`, 원래 촬영 시각 `stamp_sec`를 함께 봅니다. 손잡이를 놓치면 마지막 유효 좌표와 원래 시각이 다시 발행될 수 있습니다. 적층 중심 계산의 수신·촬영 시각 허용 범위는 각각 10초입니다. 유사한 파란 물체는 시야에서 치우고, 유휴 상태의 토큰 매니저에서 `holder`가 `null`인지 확인합니다.
4. **협동 계획** — 두 Agent를 `dry_run: true`로 실행한 상태에서 Workstation에 짧은 협동 운반 명령을 입력합니다. Guidebook의 `execution_mode=cooperative`, 두 참여자, 서로 다른 손잡이 배정과 공유 액션을 확인합니다. 두 Agent의 `ACCEPTED` 뒤 Workstation의 `APPROVED`가 오는지 봅니다. 거부 경로를 시험할 때는 재계획이 최대 한 번이고 다시 거부되면 `FAILED`로 끝나는지 확인합니다.
5. **단계 동기화** — 같은 액션 번호에 두 Agent의 `READY`가 모인 뒤 `GO`가 발행되는지 봅니다. 상대 응답이 끊긴 모의 시험에서는 `step_sync_timeout_sec` 뒤 후속 액션이 중단되는지 확인합니다. `cooperative_move_relative`의 workspace 변위가 각 로봇의 base로 올바르게 변환되는지도 로그에서 비교합니다.
6. **제한된 실기 시험** — 작업공간의 장애물을 치우고 각 로봇의 비상정지를 조작할 수 있는 작업자를 배치합니다. 낮은 속도에서 그리퍼 열기와 높은 접근, 손잡이 접근과 동기 파지, 작은 Z 이동, X/Y/Z 운반 순으로 확인합니다. 실행 제어는 Agent의 xArmAPI 경로를 사용하며 별도 드라이버에서 동시에 이동 명령을 보내지 않습니다. 한쪽이 실패하면 두 팔과 바구니의 실제 상태를 확인한 뒤 복구합니다.

```bash
ros2 run tf2_ros tf2_echo robot_1_base workspace_0
ros2 run tf2_ros tf2_echo robot_2_base workspace_0
ros2 topic echo /perception/yolo_extra --once
ros2 topic info /mission/task_status -v
ros2 topic echo /mission/task_status
```

상태 스트림은 Ctrl+C로 종료합니다. 현재 토큰 보유자와 대기열은 다음 명령으로 확인합니다.

```bash
ros2 topic echo /zone_token/state --qos-durability transient_local --once
```

## 손잡이 인식 주의사항

`yolo_extra_perception`은 **파란 스티커 HSV 분할과 정렬 depth**로 손잡이를 검출합니다. ArUco 검출은
`aruco_calib`에만 남아 있고, 두 노드는 동일 RealSense ROS 스트림을 구독하므로 장치를
중복으로 직접 열지 않습니다. 파란 스티커의 기본 HSV 범위는 **H 80–150, S 80–255,
V 40–255**입니다(OpenCV 기준 H 0–179). 조명에 따른 임계값은
`config/yolo_extra_perception.yaml`의 `sticker_hsv_lower`와 `sticker_hsv_upper`에서
조정한 뒤 `workstation.launch.py`를 다시 실행합니다. 이 설정은 고정 카메라 인식
노드에 적용되며 두 Agent가 결과를 공유합니다.
`/perception/yolo_extra`의 `source`는 `blue_handle_detector`이며,
바구니 중심 계산도 이 source를 검증합니다.

## 패키지 구성

| 파일 | 역할 |
|---|---|
| [workstation_llm.py](cap_robot/workstation_llm.py) | 자연어 입력, Guidebook 검증·발행, 협동 검토 결과 처리 |
| [robot_agent.py](cap_robot/robot_agent.py) | 인식, Task 선택·검증, 토큰 획득, 로봇 실행 |
| [prompts](prompts) | Workstation 계획 생성, Agent 일반 Task 정책, 협동 검토용 LLM 입력 |
| [material_handling.py](cap_robot/material_handling.py) | 적층 의존성 검증과 명목 배치 좌표 계산 |
| [stack_place.py](cap_robot/stack_place.py) | 직전 층 관측, 표본 검증, 배치 위치 보정 |
| [config](config) | Agent별 실행 파라미터, 손잡이 인식 및 카메라 보정 설정 |

두 계획·정책 프롬프트에는 양상추 보정을 Agent 1에 한정하거나 비활성으로 설명하는 문구가 남아 있습니다. 이 기능의 적용 여부는 각 Agent의 실행 파라미터와 `robot_agent.needs_stack_place()` 조건으로 결정됩니다.

## 재료별 그리퍼 설정과 바구니 적층

실험값은 `cap_robot/object_profiles.py`에서 관리합니다.

| 재료 | 배치된 두께(mm) | 그리퍼 닫기 |
| --- | ---: | ---: |
| 빵 | 20 | 150 |
| 양상추 | 0 | 100 |
| 바나나 | 35 | 330 |
| 햄 | 5 | 30 |

양상추처럼 두께가 무시할 만큼 작으면 0 mm를 허용합니다. 등록된 재료는 일반
이동에서도 해당 그리퍼 값을 사용하고, `assembly` Task에만 적층 높이를 적용합니다.

### 좌표계와 바구니 중심

`config/calibration.yaml`에서 마커 0의 배치 오프셋은 `[0, 0, 0]`입니다.
따라서 `workspace_0`의 원점은 마커 0 중심이며, `aruco_calib.py`는 보이는 여러
마커의 알려진 배치와 코너를 함께 solvePnP하여 workspace 자세를 추정합니다. 등록된 마커 6개 중 최소 4개가 동시에 보여야 추정값을 얻으며, 시작 시 30개 표본에서 이상치를 걸러 기준 TF를 고정합니다.
마커 0의 개별 TF를 그대로 복사하는 방식은 아닙니다.

바구니 중심은 `/perception/yolo_extra`의 `basket_handle_0`, `basket_handle_1`
(파란 점 두 개, workspace 기준 mm) 좌표를 평균하여 계산합니다.

```text
center_x = (blue0.x_mm + blue1.x_mm) / 2
center_y = (blue0.y_mm + blue1.y_mm) / 2
center_z = (blue0.z_mm + blue1.z_mm) / 2
```

조립 X/Y에 center_x/y를 사용합니다. center_z는 파란 점 높이이며 바구니 내부
바닥 높이가 아닙니다. 내부 바닥은 `BASKET_FLOOR_Z_MM`으로 별도 입력합니다.
마커 평면 Z=0과 바구니 내부 바닥도 같다고 가정하지 않습니다.
고정 `BASKET_CENTER_XY_MM` 설정은 사용하지 않습니다.

Agent는 두 점의 좌표, 기준 프레임, 인식 결과의 출처와 시각을 검사합니다. 실행 시작 시 중심을 다시 계산하며, 양상추 비전 보정 경로에서는 선행 Task와 토큰을 기다린 뒤 관측 직전에 손잡이 좌표를 다시 읽습니다. 작업 중 바구니가 고정되어 있다는 전제입니다.

### 배치 높이와 양상추 비전 보정

바구니 바닥 높이(`BASKET_FLOOR_Z_MM`)는 5 mm, 배치 yaw는 0°입니다. 재료별 배치 TCP 높이 오프셋은 빵 90 mm, 양상추 60 mm, 햄 120 mm, 바나나 0 mm입니다. 아래 식의 높이는 모두 `workspace_0` 기준입니다.

```text
명목 해제 TCP Z = 바구니 바닥 Z + 앞 층 두께의 합 + 현재 재료의 place_tcp_offset_mm
```

예를 들어 첫 빵의 명목 해제 높이는 95 mm이고, 그 위에 놓는 양상추는 85 mm입니다. Place 액션의 `z_offset=40`은 해제 높이에 해당하고, `z_offset=200`은 그보다 160 mm 높은 접근 위치입니다.

두 Agent 모두 `stack_place_vision.enabled: true`이며, 보정 대상은 바구니의 두 번째 층 이상(`layer_index >= 1`)에 놓는 양상추입니다. 양상추의 명목 XY는 손잡이 중심에 `[0, -30]` mm를 더한 위치입니다.

1. 실행 Agent가 양상추를 집어 올린 뒤, 선행 Task의 성공과 공용 구역 토큰을 확인합니다.
2. 마운트 카메라가 직전 층을 보도록 관측 자세로 이동합니다. 정지 후 새 RGB·Depth 영상과 촬영 시각의 TF로 직전 층 재료의 중심을 구합니다. 첫 빵 위에 양상추를 놓는 경우 관측 대상은 빵입니다.
3. 바구니 안에서 높이·신뢰도 조건을 만족하는 후보의 안정된 표본 3개를 수집합니다. 첫 층 윗면의 허용 Z는 각 로봇의 base 기준으로 Agent 1은 55–85 mm, Agent 2는 30–150 mm입니다. Agent 2 값은 YAML에 미실측 잠정값으로 표시되어 있습니다.
4. 현재 양상추 중심 파지 설정에서는 관측 중심으로 최종 XY를 정하며, 명목 위치 대비 허용 보정 거리는 70 mm입니다. 해제 Z는 명목 해제 Z와 ‘관측한 윗면의 평균 Z + 양상추 오프셋 60 mm’ 중 큰 값입니다. 이 위치로 접근해 하강·해제·후퇴합니다.

#### 관측 자세와 표본 판정

관측 자세는 Pick 상승 시점의 카메라 중심보다 base Z 방향으로 100 mm 높은 곳에서 직전 층을 바라보도록 계산합니다. 이때 TCP 위치도 바뀝니다. TCP +X축과 base +Z축 사이 각도는 최대 45°로 제한하고, 계산한 TCP가 Pick 상승 위치보다 100 mm 넘게 내려가면 관측 이동 전에 중단합니다. 관측 회전과 보정 Place의 속도는 양상추 프로필의 `place_tilt_speed`와 해당 액션 속도로 제한합니다.

아래 값은 두 Agent YAML에 공통으로 적용됩니다. `perception_settle_sec` 이외의 항목은 `stack_place_vision.` 하위 파라미터입니다.

| 판정 항목 | 현재 설정 | 의미 |
|---|---|---|
| 관측 경로 | `observation_validated=true`, `tcp_frame=agent1_tcp` 또는 `agent2_tcp` | 해당 Agent의 TCP와 마운트 카메라 사이 TF로 관측 자세를 계산 |
| 바구니 범위 | `basket_half_extent_mm=[165, 55]` | 손잡이 중심 기준 workspace X·Y 반폭(mm) |
| 프레임 시각 | `perception_settle_sec=0.5`, `max_age_sec=4.0`, `sync_tolerance_sec=0.08` | 정지 후 안정 시간을 지난 새 영상만 사용. 촬영·수신 경과 시간 및 RGB·Depth 시각 차이를 초 단위로 검사 |
| 검출 신뢰도 | `min_confidence=0.35` | 직전 층 재료의 후보를 판정하는 최소 신뢰도 |
| 안정 표본 | `samples=3`, `stability_mm=3.0`, `timeout_sec=5.0` | 서로 다른 영상에서 XYZ 간 거리가 3 mm 이내인 표본 3개를 안정 시간 이후 5초 안에 수집 |

RGB 촬영 시각의 TF와 정렬 Depth로 후보를 `workspace_0`에 투영하고, 높이는 해당 로봇 base에서 검사합니다. 더 높은 층을 관측할 때는 첫 층의 허용 Z 범위에 그 위에 이미 쌓인 층들의 두께를 더합니다. 같은 조립에서 직전 층과 동일한 재료가 더 아래에도 있어 층을 구분할 수 없으면 관측을 중단합니다.

후보가 없는 프레임은 건너뛰고 다음 새 영상을 기다립니다. 새 표본이 기존 표본 중 하나와 3 mm 넘게 떨어지면 새 표본부터 다시 모으며, 5초 마감은 그대로입니다. 복수 후보, 유효하지 않은 좌표·TF 또는 보정 거리 초과는 실패로 처리합니다.

#### 실패 진단과 현장 확인

관측 로그에서 프레임 번호, 촬영·수신 시각, 원시 검출 박스와 신뢰도, 후보의 XY·Z 검사, 표본 간 거리와 최종 보정량을 확인할 수 있습니다. 관측 수집 실패 시 오류 로그가 가리키는 작업 디렉터리의 `log/stack_place_vision/`에서 JSON의 `task_id`와 `failure`를 먼저 확인합니다. 영상이 있으면 같은 이름의 `*_rgb.png` 및 가용한 `*_annotated_rgb.png`에서 원시 검출 위치를 비교할 수 있습니다. 영상이 없으면 JSON만 저장합니다.

실기에서는 파지한 양상추가 카메라를 가리는지, 관측 중 미끄러지는지, 바구니와 도구 사이에 간섭이 있는지 확인합니다. 2026년 11월 6일 시험에서는 늘어진 양상추가 하강 중 빵에 닿아 C31 오류가 발생했고, 이후 양상추 해제 높이 오프셋을 60 mm로 조정했습니다. 같은 시험에서 첫 빵의 높이는 workspace를 다시 고정할 때마다 달라졌지만 Agent 1 base에서는 67–70 mm로 관측되어, 후보 높이 검사는 로봇 base를 기준으로 합니다.

관측 보호 구간에 들어간 뒤 작업이 실패하면 Agent는 그리퍼 상태와 보유 중인 토큰을 유지하고 후속 작업을 차단합니다. 작업자가 실제 로봇과 바구니 상태를 확인하고 복구해야 합니다.

### 빵·햄 배치 기울임

재료별 공통 파지값, TCP 높이와 배치 기울임은 `cap_robot/object_profiles.py`의
`OBJECT_PROFILES`에서 설정합니다. 빵과 햄의 `place_roll_offset_deg`는
`{"agent1": 30.0, "agent2": -30.0}`으로, 실행 Agent에 맞는 값을 선택합니다.
기본 배치 자세 대비 roll 보정이며 pitch 보정은 0°입니다. Agent가 누락되거나
설정에 없으면 이동 전에 거부합니다. 양상추에는 기울임을 적용하지 않습니다.
빵과 햄 모두 높은 접근 위치에서 기울이고, 내려놓은 뒤 기울임을 유지하여 후퇴한
다음 높은 위치에서 기본 자세로 복원합니다. 빵·햄의 기울임 동작은 액션 속도와 재료의 `place_tilt_speed`(150) 중 작은 값을 사용합니다. 이후 Agent의 `motion_speed_scale`(1.5)과 TCP 속도 상한(300 mm/s)이 적용됩니다.
두께와 바구니 바닥 Z는 공통 설정입니다.

각 적층 Task는 `assembly`에 id, container=basket, layer_index, material을 갖고
직전 층 Task에 의존합니다. 앞 층이 `EXECUTING`이면 다음 층의 Pick을 먼저 진행할 수 있습니다. 다음 층은 첫 Place 전에 선행 Task가 모두 `SUCCEEDED`가 될 때까지 기다립니다. 선행 Task가 실패하면 Place를 중단합니다.
이는 동작 시퀀스/홈 복귀 성공이며 카메라로 적층 성공을 확인하는 기능은 아닙니다.
실패 후 새 미션을 시작할 때 실제 적층 상태를 먼저 정리해야 합니다.

## 로봇 없이 테스트

ROS 2 Humble과 패키지 의존성이 설치된 환경에서 실행합니다. pytest가 함수형 테스트와 `unittest` 테스트를 함께 수집합니다.

```bash
source /opt/ros/humble/setup.bash
cd ~/capstone_ws/src/cap_robot
python3 -m pytest -q test
```

[테스트 디렉터리](test)에는 LLM 액션 검증, Ollama 스트리밍, 검출 병합, 물체 ID 기억, 손잡이 인식, 적층 계산·비전 보정, 공용 구역 판정 및 토큰 대기열 검사가 있습니다. 실제 카메라 시야, TF 보정 정확도, 파지·해제와 두 로봇의 동기화는 장비에서 별도로 확인합니다.
