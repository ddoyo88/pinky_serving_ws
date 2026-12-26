# 결정 기록 (ADR)

## ADR-01 웹 대시보드: 표준 라이브러리 HTTP 서버 + rclpy 노드 하나 (2026-12-16)

**상황.** 실행·관제·명령·캘리브레이션을 한 화면에서 하는 대시보드가 필요. 첫 기능은 캘리브레이션.
pinky_pro에는 캘리브레이션 코드가 없고(파라미터 `wheel_radius`·`wheel_separation`만 있음), 카메라 절차는
pinklab-art/pinky_study(Pinky Blue, pinkylib) 문서뿐이며 pinkylib 소스는 공개되지 않음.

**결정.**
- `src/pinky_dashboard` 패키지: rclpy 노드 하나가 토픽을 받고 `/cmd_vel`을 내며, 같은 프로세스의 `http.server`가
  JSON API · SSE(상태 5 Hz) · MJPEG(카메라)를 제공. 브라우저는 순수 HTML/JS.
- Flask·FastAPI·rosbridge를 쓰지 않음: 이 PC에 설치되어 있지 않고(apt/pip 추가 의존성), 캘리브레이션은
  서버 쪽 폐루프 제어(30 Hz)와 OpenCV 계산이 필요해서 브라우저에서 ROS를 직접 다루는 rosbridge 이점이 적음.
- 카메라 캘리브레이션은 pinky_study 절차(8×6 내부 코너, 25 mm, 10장+)를 OpenCV로 다시 구현하고, 결과는 ROS
  camera_info YAML(+ numpy)로 저장.
- pinky_pro 서브모듈은 고치지 않음. 오도메트리 결과는 `bringup_robot.launch.xml`의 launch 인자로 적용.

**결과.** 추가 설치 없이 `ros2 run pinky_dashboard dashboard` 하나로 뜸. 실행 탭(프로세스 관리)·관제·명령은 같은
서버에 API를 늘려 붙임.

## ADR-02 핑키 2대(서빙 1 · 서빙 2)는 ROS_DOMAIN_ID로 나눔 (2026-12-16)

**상황.** 서빙 로봇을 2대로 운영. 같은 토픽·TF 이름(`/odom`, `odom → base_footprint`)이 겹치지 않게 해야 함.
upstream pinky_pro `dev/multi` 브랜치는 namespace(`/pinky1/odom`, TF `pinky1/odom`)로 나누지만, 같은 브랜치에서
bringup의 `wheel_radius`·`wheel_separation` 파라미터를 없애고 코드 상수(0.028 · 0.0961)로 바꿈. 고정된 서브모듈
`main` @ b1600c3 은 파라미터는 있지만 namespace·frame_prefix 를 지원하지 않음.

**결정.** 로봇마다 ROS_DOMAIN_ID 를 다르게 함 (`config/robots.yaml`: 서빙 1 = 37, 서빙 2 = 38 — 2026-12-19 축구 프로젝트의 핑키 2대를 그대로 쓰면서 11 · 12에서 바꿈. 시뮬은 `sim_domain_id` 47 · 48, 대시보드 `--sim`).
- 로봇의 bringup 은 그대로 쓰고 `export ROS_DOMAIN_ID=37` 만 다름. 로봇별 캘리브레이션 값을 launch 인자로 넣을 수 있음.
- 대시보드는 한 프로세스에서 로봇마다 rclpy Context(domain)를 따로 만들어 둘 다 봄.
- 시뮬은 `cafe_sim_two.launch.py`가 같은 카페를 domain 별로 하나씩 띄움.
- `robots.yaml`에 namespace 칸을 남겨 둠: dev/multi 방식으로 옮길 때 domain_id 를 같게 하고 namespace 만 넣으면 대시보드는 그대로 동작.

**결과 / 한계.**
- Nav2·RViz 도 로봇마다 그 domain 에서 띄움. 두 로봇 정보를 한 화면에 모으는 일은 대시보드가 함.
- 시뮬: 처음에는 domain 마다 카페를 따로 띄워 두 로봇이 서로 안 보였음 → `multi_sim.py`가 MuJoCo 카페 **하나에 2대**를
  넣고 로봇마다 자기 domain(47 · 48)으로 토픽을 냄 (`cafe_sim_two.launch.py`). 두 대가 서로를 라이다로 봄.

## ADR-03 자유 주행 + 테이블마다 자리 두 개 + 같이 못 쓰는 자리 자동 계산 (2026-12-22 – 12-24)

**상황.** 1370 × 960 바닥에 테이블 6 · 의자 12, 로봇(컵 홀더 포함) 회전 지름 약 320 mm. 일방통행 루프 · 양보존(TC-30까지)은
테이블이 늘자 통로가 막히고 한 대가 서면 다른 대가 못 지나감. 사용자: 정해진 길 없이 어떤 로봇이든 어떤 테이블이든.

**결정.**
- `loop.mode: free`: 넓은 가운데는 Nav2 navfn + RPP(`Free`), 테이블 옆 좁은 곳은 generate가 만든 S자 레인(`lanes`)을 따라 들어가고
  거꾸로 나옴. RPP가 거절하면 같은 길을 `Reverse` 컨트롤러로(필요하면 후진).
- 테이블마다 가로(`serve_T`) · 세로(`serve_T_v`) 자리. `clearance.py`가 자리 · 돌 자리 · 레인을 서로 검사해
  `free.conflicts`(같이 못 씀) · `free.blocks`(a가 서 있으면 b로 못 감) · `free.bad`(가구에 닿음, 레인 35° 넘게 가파름)를 만듦.
- 대시보드가 음료 올림 때 자리를 고름(`pick_stop`): 상대가 쓰거나 가는 자리, 상대 픽업 출입을 막는 자리는 뺌. 없으면 비면 출발.
  쓸 수 있는 자리가 둘이면 다른 테이블을 가장 적게 막는 자리(2026-12-25, TC-36): T1 · T5는 세로 — 가로면 T2 · T6 자리가 다 막혀 상대가 기다림.
- 실패하면 serve_tour가 스스로 복구(비용 지도 지움 → AMCL 다시 → 들어온 길로 빠져나옴 / 앞뒤 10 cm) 뒤 다시, 대시보드 '지금 다시 시도'.

**결과.** 두 대 전체 조합 72/72 (TC-34). 배치를 바꾸면 generate 한 번으로 자리 · 레인 · 충돌 쌍이 다시 계산됨. 한계: 실물에서
AMCL · 바퀴 미끄러짐이 시뮬보다 큼 — 실물 시험 필요.

## ADR-04 픽업존 앞은 한 대씩 (대시보드 gate, 2026-12-25)

**상황.** 두 픽업 앞 자리는 200 mm 떨어져 있고 로봇은 돌려면 약 320 mm가 필요. 두 대가 거의 같이 돌아오면(T6 → T3 쌍) 한 대가
자기 픽업 앞에서 돌려는 순간 다른 대가 옆에 와서, 둘 다 회전 · 후진이 막혀 복구를 되풀이함(194 s · 211 s, 한 번은 6분 넘게).
같이 출발은 안 하지만 테이블에 머무는 시간에 따라 돌아오는 시점은 겹칠 수 있음.

**결정.** 대시보드 `Service.gate_tick`: 자기 픽업 앞 0.45 m 안에 먼저 들어온 로봇(돌아오는 중 · 나가는 중)이 픽업 구역을 가짐.
다른 로봇이 돌아오다 0.45 m 안에 들어오면 `traffic/hold` = `gate`로 세움(serve_tour는 그 자리에서 멈춤) → 먼저 로봇이
주차하거나 구역을 벗어나면 풀어 줌. 120 s 넘게 서 있으면 풀고(그 뒤로는 serve_tour 복구에 맡김) 구역을 떠날 때까지 다시 안 세움.

**결과.** serve_tour는 고치지 않음(기존 hold 처리 그대로). 0.45 m는 T2 · T6 레인 중간(x ≈ 0.74)에서 세우는 거리라 먼저 로봇의
회전 공간(픽업 앞 반지름 0.16 m)과 겹치지 않음. 결과는 TC-35.

## ADR-05 받음은 상부 카메라로 (2026-12-26)

**상황.** 실물 시험에서 컵(투명 플라스틱)을 트레이에 올리니 라이다가 어떤 때는 못 보고(190 mm 안 점 0개) 어떤 때는
로봇 뒤 90–140 mm에 폭 70 mm로 봄. 라이다는 몸체 낮은 곳의 한 줄만 재서 컵을 믿고 쓸 수 없음. 손님이 음료를 가져갔는지(받음)는
지금 대시보드 버튼이나 60 s 기다림뿐.

**결정.** 천장 RealSense 컬러 영상(이미 관제 화면 · 배치 표시에 쓰는 것, 자세 보정됨)으로 판단 — 사용자 결정: 컵이 테이블로 올라가면 받음.
로봇이 테이블에 서면 1 s 뒤 그 로봇의 트레이(컵 높이 기둥을 투영)와 그 테이블 윗면(로봇 몸 가린 부분 뺌)의 흑백 모습을 기준으로 두고,
같은 픽셀끼리 비교: 트레이가 바뀌고(컵이 떠남) 테이블 윗면이 바뀌고(무언가 놓임) 화면이 가만하면(손이 움직이는 중 아님) 1 s 뒤 받음.
라이다의 몸 윤곽 필터는 지금은 안 넣음(사용자 결정).

**결과.** 대시보드 `cup_watch.py`, 버튼 '받음'과 같은 길(`tray/taken`, by = 상부 카메라). 같은 픽셀 비교라 AMCL 위치가 몇 cm 틀려도
보는 자리만 조금 밀림. 투명 컵이 흰 테이블 위에서 얼마나 보이는지가 기준값(250 px)을 정하는 열쇠 — 실물로 맞춤. 결과는 TC-38.

## ADR-06 CafeOS 연동은 대시보드 앞에 다리 노드 하나 (2026-12-26)

**상황.** 팀이 공용 통신 패키지 `cafe_interfaces` v0.2를 정함: 각자 내부는 자유, 서로 주고받을 때만 형식을 지킴. 핑키 몫은
액션 `/cafe/serving/task` 하나(`GO_PICKUP` → 로봇팔 `LOAD` → `DELIVER`)와 상태 토픽. 그런데 우리는 로봇 2대가 각자 domain(37 · 38)에서
돌고, 서빙 운영 · 자리 고르기 · 받음 판단은 대시보드(`Service`, `cup_watch`)에 있음.

**결정.** `pinky_dashboard/cafe_bridge.py` — `cafe_common.TaskServerNode`를 상속한 노드 하나를 CafeOS domain에서 켜고,
대시보드 HTTP API(`/api/state`, `/api/service`)로만 서빙 운영을 부림. `GO_PICKUP` = 픽업 자리에서 기다리는 로봇을 골라 주문에 묶음
(번갈아 쓰기), `DELIVER` = 그 로봇에 `loaded` → `service/state`가 `returning` + `taken`이면 성공. 패키지는 서브모듈로만 받고 복사 · 수정하지 않음.

**결과.** 대시보드 · serve_tour는 고치지 않음, 로봇 domain에 CafeOS 토픽이 섞이지 않음. 한계(팀 레포 이슈 후보): 액션 하나 · 상태 하나라
두 대를 동시에 쓸 수 없음(BUSY면 `ROBOT_BUSY`), 픽업 위치 `LOC-HANDOFF-01` 하나(우리는 pickup_1 · pickup_2), 테이블 `TABLE-01`–`03`(우리는 6개).
결과는 TC-39.
