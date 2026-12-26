# pinky_serving_ws — 핑키로봇 서빙

> 이 README는 로보틱스 실전 프로젝트 문서화 가이드의 6대 목차(요약·시연 → 아키텍처 → 환경 → 설치 → 실행 → 문제 해결) 순서로 정리되어 있습니다. 기획·설계·검증 기록은 [docs/README.md](docs/README.md)에서 찾을 수 있습니다.

## 빠른 실행 (처음 받은 PC에서 시뮬 띄우기)

Ubuntu 24.04 + [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)(`ros-jazzy-desktop`)가 있는 PC에서:

```bash
git clone --recurse-submodules https://github.com/ddoyo88/pinky_serving_ws.git
cd pinky_serving_ws
bash scripts/setup.sh      # 처음 한 번: apt · rosdep · pip(MuJoCo) 설치 + 빌드 (sudo 비밀번호 입력, 10분쯤)
bash scripts/run.sh        # 시뮬 대시보드 켜기 (와이파이 없어도 됨)
```

1. 브라우저에서 **http://localhost:8080** 을 엽니다 (같은 와이파이의 다른 기기는 `http://<이 PC IP>:8080`).
2. **실행** 탭 → **시뮬로 시작**: MuJoCo 카페(로봇 2대) → 두 대 Nav2 → 두 대 서빙 운영까지 차례로 켜짐 (약 30 s, 단계가 모두 '완료'가 될 때까지). 서빙 1은 픽업 1, 서빙 2는 픽업 2.
   `bash scripts/run.sh --start`로 켜면 이 버튼까지 자동으로 누릅니다.
3. **명령** 탭 → 서빙 운영 카드: 로봇의 **음료 올림 → T1…T6** → 대시보드가 가로 / 세로 자리를 골라 출발(자리가 다 막혀 있으면 비면 출발) → 테이블에서 컵을 가져가면(상부 카메라가 봄, 또는 **음료 가져감**, 시간 제한 없음) → 자기 픽업존. 실패하면 카드의 **지금 다시 시도**.
4. **관제** 탭에서 두 대 위치 · 경로를, 끄기는 터미널에서 **Ctrl+C** (대시보드가 켠 시뮬 · Nav2도 같이 꺼짐).

실물 로봇 2대는 `bash scripts/run.sh --real` → 실행 탭 **실물로 시작** ([다른 PC에서 실물 로봇에 연결하기](#다른-pc에서-실물-로봇에-연결하기) 먼저).

---

## 1. 한 줄 요약 & 시연

![MuJoCo 카페 장면 (레이아웃 l, 2026-12-26): 테이블 6 · 의자 12 · 픽업 1(파랑) · 픽업 2(노랑, 서빙 2 주차) · 트레이 자리(분홍), 서빙 1은 T3 가로 자리](docs/assets/cafe_mujoco.png)

Pinky Pro **2대(서빙 1 · 서빙 2)**가 트레이에 음료를 싣고 카페 테이블 6곳에 서빙하는 프로젝트. 지금 단계: **시뮬(MuJoCo 하나에 2대)에서 자유 주행 서빙 완성** — 두 대가 테이블 6곳을 어떤 조합으로 가도 72/72 성공(TC-34), 실패 뒤 복구 · 후진 · 픽업존 앞 한 대씩(TC-35). 다음은 실물 카페 · 실물 로봇.

---

## 2. System Architecture

```
config/cafe_layout.yaml (도면, mm)
        │  generate.py
        ├─► worlds/cafe.world   ── pinky_mujoco bridge ──► /scan /odom /tf /camera /ground_truth
        ├─► maps/cafe.yaml/pgm  ── Nav2 map_server + AMCL
        ├─► config/poses.yaml   ── 서빙 자리(가로 · 세로) · 픽업 · S자 레인 · 같이 못 쓰는 쌍(clearance.py) ──► serve_tour · 대시보드
        ├─► docs/assets/layout.png (평면도 미리보기)
        └─► build_plan · cut_templates ──► docs/cafe_build_plan.pdf (치수 · 좌표) · docs/cut_templates.pdf

config/robots.yaml (서빙 1 = ROS_DOMAIN_ID 37, 서빙 2 = 38 · 시뮬 47 · 48)
        ├─► cafe_sim_two.launch.py ── MuJoCo 카페 하나에 2대 (multi_sim.py, 로봇마다 자기 domain으로 토픽)
        └─► pinky_dashboard (웹, http://localhost:8080) ── 로봇마다 rclpy Context 하나: odom·ground_truth·camera·imu 받기, cmd_vel 내기
                ├─► 실행 탭: 로봇 domain 에서 시뮬 · 실물 bringup(SSH) · Nav2(cafe_nav.launch.py) · RViz · serve_tour 를 켜고 끔
                ├─► 관제 탭: 카페 지도 위 두 로봇 (amcl_pose · plan · navigate_to_pose 상태/피드백 · scan · cmd_vel)
                └─► calibration/<serving1|serving2>/pinky_calibration.yaml · camera/front_camera.yaml
```

![평면도 (맵 좌표, 분홍 = 핑키+트레이 자리)](docs/assets/layout.png)

실제 배치용 치수 도면 (가구 · 픽업존 사이 거리 전부 + 트레이 자리, mm) — 좌표 표는 [docs/cafe_build_plan.pdf](docs/cafe_build_plan.pdf) 2쪽, `ros2 run pinky_serving_sim build_plan`으로 다시 만듦:

![치수 도면](docs/assets/cafe_build_plan.png)

> **지금 배치 (2026-12-26, 레이아웃 l): 자유 주행 · 모든 테이블 자리 두 개(가로 · 세로) · 픽업존 가로로 나란히.** 양보존 · 일방통행 루프는 끔(`loop.mode: free`).
> 위 T1 (538, 879) · T2 (939, 883), 아래 T6 (539, 94) · T5 (920, 94), 오른쪽 벽 T3 (1294, 683) · T4 (1285, 304) — **실측 (2026-12-26, 이 자리로 고정)**: 상부 카메라로 테이블 윗면 윤곽을 맞춰 잰 가운데 좌표(±5 mm). 가운데는 비움 — 로봇이 방향을 돌리는 곳.
> 레이아웃 l (사용자 2026-12-26): k에서 T5 ↔ T6 번호 바꿈(아래 왼쪽 = T6), T1 · T6 왼쪽으로 95 mm, 이웃 테이블 의자끼리 **50 mm**(T1–T2 · T6–T5 · T3–T4).
> 자동 검사: T2 · T5 가로 자리는 S자 길이 41°로 가팔라 안 씀(세로만), T1 두 자리 모두 픽업 2 출입을 막고 T6 두 자리 모두 픽업 1을 막음 → 상대가 밖에 있으면 기다림. 이전 k: git 816cf88.
> 픽업 1 (서빙 1, 파랑) · 픽업 2 (서빙 2, 노랑): 왼쪽 벽 두산 팔 아래 · 위에 가로로 나란히, 동쪽을 보고 후진 주차.
> - **자리 두 개**: `serve_T` = 가로(로봇 동서), `serve_T_v` = 세로(로봇 남북). 바닥 분홍 = 트레이 놓이는 자리만.
>   - T1 · T2 · T5 · T6 가로 = 테이블 옆면을 따라 서쪽을 보고 섬(`dock: side`). 통로에서 못 돌아서(회전 지름 320 mm) 가운데 돌 자리(`turn_serve_T`)에서
>     방향을 맞추고 S자 길(`lanes`, 로봇 방향 = 길 방향)로 들어감 — T1 · T5는 동쪽에서 앞으로, T2 · T6은 서쪽에서 후진으로. 세로 = 통로 쪽 면에 수직으로 후진.
>   - T3 · T4 가로 = 서쪽 면에 수직으로 후진(돌 자리에서 완만한 길로), 세로 = 서쪽 면을 따라 북(T3) / 남(T4)을 보고 섬.
> - **같이 못 쓰는 자리 자동 계산** (`clearance.py`, generate가 실행): 서 있는 로봇이 다른 로봇의 돌 자리 · 들어가는 길에서 10 mm(`loop.clearance_margin`) 안이면 그 쌍은 충돌 →
>   `poses.yaml` `free.conflicts`. 가구에 닿거나 S자 길이 35°(`lane_steep_max`)보다 가파른 자리는 `free.bad`(안 씀).
> - **자리 고르기 (대시보드)**: 음료 올림 때 그 테이블 자리를 가로 → 세로 순서로 보고(쓸 수 있는 자리가 둘이면 다른 테이블을 덜 막는 쪽 — T1 · T5는 세로), 상대 로봇이 있거나 가는 중 · 나오는 중인 자리, 상대 픽업 자리와 안 겹치는
>   첫 자리를 `tray/loaded`의 `stop`으로 보냄. 없으면 기다렸다가 비면 출발.
> - 위치 추정: 부딪히거나 걸리면 바퀴 오도메트리가 미끄러져 AMCL 방향이 14°까지 틀어짐 → AMCL `alpha1 0.3 · alpha2 0.2`. Reverse 컨트롤러 lookahead 0.12.
> - **가로 자리 옆 간격 40 mm** (`loop.side_gap`, 20은 S자 길 끝에서 테이블에 닿음). 픽업 자리와는 방향 구분(`free.blocks`): 상대 픽업 로봇이 막는 자리는 안 쓰고, 상대가 밖에 있으면 그 로봇이 돌아올 길을 막는 자리도 안 씀.
> - **시뮬 결과 (2026-12-24, TC-32)**: 로봇마다 T1–T6 12/12, 10 s 차이 두 대 8/8 (옆 테이블에 로봇 → 세로 자리, 막히면 기다렸다 출발). 돌 자리는 위아래 줄에서 35–40 mm 떨어진 넓은 곳.
> - **두 대 전체 조합 (TC-34)**: 먼저 나가는 로봇 2 × 테이블 6 × 10 s 뒤 테이블 6 = **72/72 성공** (`scripts/sim_tests/matrix.py`).
> - **같은 자리 반복 실패 → 먼저 빠져나오기 (TC-37, 2026-12-25)**: 좁은 곳에서 같은 자리(1 cm 안)에서 두 번 실패하면 레인은 8 cm 뒤로, 넓은 곳은 6 cm 앞/뒤로 비킨 뒤 다시 (T2 → T3 241 s). 72쌍 다시: 72/72, 평균 93 s (전 98 s). 남은 것: T5 → T2 느림(서빙 1 T5 세로 도착 55 s), 새 코드 72쌍 48쌍.
> - **옆 테이블 같이 (TC-36, 2026-12-25)**: 대시보드가 비어 있는 자리 중 다른 테이블을 가장 적게 막는 자리를 고름 → T1 · T5는 세로 먼저(T1 가로는 T2 두 자리를 다 막음). T1 → T2 129 s → 62 s. 가로 자리 레인 끝 방향 허용 5.7°(4.6°에서 몇 번 실패 → 복구 90 s).
> - **픽업존 앞 한 대씩 (TC-35, 2026-12-25)**: 두 대가 같이 돌아오면 픽업 앞에서 서로 막혀 T6 → T3가 194–211 s(가끔 6분+) → 먼저 자기 픽업 앞 0.45 m 안에 온 로봇이 쓰고 다른 로봇은 대시보드가 밖에서 세움. T6 → T3 두 순서 × 3번 6/6, 한 쌍 76–81 s.
> - **실패 뒤 복구 (TC-33)**: 구간이 실패하면 비용 지도를 지우고 위치 추정을 다시 맞춘 뒤, 들어온 길(S자 길 · 직선)을 거꾸로 빠져나오거나 넓은 곳이면 돌지 않고 앞/뒤로 10 cm 비켜서
>   다시 시도(한 이동에 3번). **후진 (2026-12-24)**: 빠져나올 때는 제자리에서 돌지 않고 지금 방향 그대로 후진/전진, 가운데를 건널 때도 앞으로 가는 컨트롤러가 거절하면(돌 자리가 없을 때) 같은 경로를 후진 가능한 컨트롤러(`Reverse`)로 따라감. 그래도 테이블에 못 가면 음료를 실은 채 픽업존으로 돌아옴. 픽업존에 못 들어가면 30 s마다 복구해 다시, 대시보드 카드의 **지금 다시 시도**(`/api/service {action: retry}` → `service/retry`)로 바로.

| 항목 | 값 | 근거 |
|---|---|---|
| 바닥 | **1370 × 960 mm** (실제 카페, 2026-12-19), 벽 높이 200 | 사용자 실측 |
| 테이블 | **150 × 150 × 150** 정육면체(막힌 상자) × **6**: 실측(2026-12-26, 고정): 위 T1 (538, 879) · T2 (939, 883), 아래 T6 (539, 94) · T5 (920, 94), 오른쪽 벽 T3 (1294, 683) · T4 (1285, 304) — 가운데는 비움(로봇이 도는 곳). 거리 · 좌표는 [docs/cafe_build_plan.pdf](docs/cafe_build_plan.pdf) | 레이아웃 l, 사용자 2026-12-26 |
| 의자 | 70 × 70 (등받이 높이 150) × **12**, 테이블마다 2개 옆면에 붙임: T1 · T2 · T5 · T6 좌우, T3 · T4 위아래 | 사용자 2026-12-22 |
| 픽업존 | 왼쪽 벽 두산 팔 앞 **가로로 나란히**: 픽업 1 (서빙 1, 파랑) x 15–275 · y 310–450, 픽업 2 (서빙 2, 노랑) y 510–650. 로봇은 **동쪽을 보고** 앞 자리(x 388)에서 200 mm 후진 주차 → 컵 홀더 가운데 (74, 380) · (74, 580) | 바닥 테이프 (`pickup_1` · `pickup_2`) |
| 서빙 자리 | 테이블마다 **둘**: `serve_T` 가로(로봇 동서) · `serve_T_v` 세로(로봇 남북). 트레이 ~ 테이블 면: 가로 47 mm(T1 · T2 · T5 · T6, 몸체 옆면 ~ 테이블 40 = `side_gap`) / 20 mm(T3 · T4), 세로 20 mm(T1 · T2 · T5 · T6) / 47 mm(T3 · T4). 대시보드가 상황에 맞게 고름 | `clearance.py` · `service.py pick_stop` |
| **자유 주행** | 정해진 길 없음: 넓은 곳은 Nav2 navfn + RPP(`Free`, 막히면 같은 길을 `Reverse`로 후진 가능), 테이블 옆 좁은 곳은 미리 만든 **S자 레인**을 따라 들어가고 거꾸로 나옴, 픽업 · 세로 자리는 앞 자리에서 곧게 후진. 실패하면 복구(비용 지도 지움 → 위치 다시 맞춤 → 들어온 길로 빠져나옴 / 앞뒤 10 cm) 뒤 다시 | `serve_tour.service_free` |
| 두 대 (교통 정리) | 같이 출발하지 않음(10 s 차이). 상대 로봇이 쓰는 자리 · 막는 자리는 고르지 않음(`free.conflicts` · `free.blocks`), 길에서는 Nav2가 상대를 장애물로 보고 피함. **픽업존 앞은 한 대씩**: 먼저 자기 픽업 앞 0.45 m 안에 들어온 로봇이 쓰고, 돌아오는 다른 로봇은 대시보드가 그 밖에서 세움(`traffic/hold` `gate`, 최대 120 s). **둘 다 움직일 때 Nav2 경로 앞 1 m가 엇갈리면 먼저 출발한 로봇이 우선**, 나중 로봇이 만나기 전에 **넓은 바닥으로 비켜 줌**(자리가 없으면 그 자리에서 기다림, `yield`), 그래도 10 cm 안이면 멈춤(`near`) | `service.py gate_tick` (TC-35) · `plan_tick` (TC-44) · `near_tick` (TC-43) |
| 픽업존으로 | 명령 탭 서빙 운영: 로봇마다 **픽업존으로**, 위에 **두 대 픽업존으로**(10 s 차이, 이미 픽업존에서 기다리는 로봇은 그대로) — 다른 곳에 놓였거나 정지한 로봇을 자기 픽업 자리로 (서빙 운영을 다시 켬, 음료를 싣고 가는 중에는 안 됨) | `service.home` |
| 길 위의 사람 (장애물) | 움직이는 로봇의 길 앞 0.5 m에 지도에 없는 것(사람 모형 등, 라이다)이 서 있으면 **5 s 멈춤** → 비키면 같은 길로, 그대로면 지금 스캔으로 경로를 다시 짜서 **돌아감** (그 뒤 20 s는 다시 안 멈춤). 다른 로봇이 50 cm 안에 나와 있으면 돌아가지 않고 기다림 (TC-52). 벽 · 테이블 · 의자 · 다른 로봇은 사람으로 안 봄 | `service.py person_tick` (TC-46) |
| 회전 안 되면 후진 | 좁은 곳에서 제자리 회전이 실패하면 바라보는 방향 그대로 뒤로 15 cm 빠져나와 경로를 다시 짬 (구간마다 최대 2번) | `serve_tour.py back_out` (TC-53) |
| 라이다 충돌 모니터 | Nav2 `collision_monitor`(approach): velocity_smoother 출력(`cmd_vel_smoothed`)을 받아, 지금 속도로 1 s 움직였을 때 몸체+트레이(+5 mm)가 라이다 점에 닿으면 닿기 전에 멈추도록 줄여 `cmd_vel`로 보냄. pinky_navigation은 안 고치고 `launch/cafe_bringup.launch.xml` · `cafe_navigation.launch.xml`(복사본 + 모니터)로 띄움. 관제 탭 로봇 카드에 '충돌 감시' 상태 · 개입 횟수 | 경로 간격이 수 cm라 늘 감속하는 구역은 안 씀. 시험: 벽 쪽 후진 명령 3 s(150 mm) → 52 mm만 가고 트레이 ~ 벽 13 mm에서 멈춤 (TC-22). 수동 조종(대시보드)은 모니터를 거치지 않음 |
| 음료 싣고 천천히 | 음료가 쏟아지지 않게 Nav2 속도를 낮춤: 직진 0.2 → 0.12 m/s(velocity_smoother 한도 0.15), 가속 2.5 → 0.3 m/s² · 감속 0.5 m/s², 제자리 회전 1.0 → 0.6 rad/s · 각가속 1.2 rad/s². U턴 0.08 m/s · 후진 0.05 m/s 그대로 (`params/cafe_nav2_params.yaml`) | 실물에서 컵을 올려 흔들림 보고 다시 맞출 것 |
| 핑키 몸체 | 앞 42 · 뒤 −76 · 폭 110 mm (base_footprint 기준) | 실물 모델 [`src/pinky_cafe_description`](src/pinky_cafe_description): base_link x −74.5 ~ 38.7(앞 범퍼 포함 여유), 바퀴 바깥 ±55 |
| 트레이 = 뒤 컵 홀더 v1 | 77 × 96 mm, 몸체 뒤에 붙음(x −76 ~ −153), 높이 93 → 로봇 길이 약 195, **회전 지름 약 320 mm** | `pinky_cafe_description` 컵 홀더 실측(x −152.3 ~ −66.6, 폭 96). URDF에 **CAD 메시 그대로**(컵 홀더 v1 + 볼 캐스터 4 + 앞 범퍼 v1) 붙여 MuJoCo · RViz에 보임(예전 흰 판 임시 트레이 대신, 2026-12-22). 충돌은 컵 홀더 외곽 상자. Nav2 footprint · 충돌 감시 상자는 `generate`가 맞춤 |

**좌표계:** 맵 원점 = 바닥 안쪽 왼쪽 아래 모서리, x 오른쪽 · y 위쪽 (REP 103). 도면 mm ÷ 1000 = 맵 좌표(m).
로봇은 서빙 1 = `pickup_1`, 서빙 2 = `pickup_2`(`config/robots.yaml`의 `start_pose`)에서 동쪽을 보고 시작하고, AMCL 초기 위치도 같은 곳 (대시보드 Nav2가 로봇마다 `start_pose`로 줌).
TF: `map → odom → base_footprint → base_link → …` (pinky_description 그대로).

**서빙 동선 (예전 순환 · 일방통행 배치 기록):** 지금은 위 표의 자유 주행. 테이블까지는 Nav2 최단 경로로 가고(항상 +x로 통로에 들어감), 서빙 뒤에는 회전·후진 없이 그대로 앞으로 가서 오른쪽 끝 세로 통로로 꺾은 뒤 **반대쪽 통로로 나옵니다** (`poses.yaml`의 `routes`, 모서리마다 목표를 하나씩 보내 정해진 곳에서만 돔). 출구 끝점(`loop_west_lo/hi`, x 0.410)은 픽업존 오른쪽 끝 + 회전 반경 + 패딩이라, 거기서 돌아도 픽업존에 서 있는 다른 로봇을 치지 않습니다 (테이블까지 여유 64 mm). 255 mm 통로는 회전 지름 약 320 mm보다 좁아 통로 안에서는 돌 수 없습니다.

**확인 필요 (실물 카페를 만든 뒤 실측으로 확정):** 테이블을 놓은 실제 위치, 두산 팔 위치, 픽업 자리(컵 홀더 ~ 벽 20 mm).
`config/cafe_layout.yaml`만 고치고 다시 만들면 됩니다.

---

## 3. Environment & Dependencies

- Ubuntu 24.04 · ROS 2 Jazzy · MuJoCo 3.6 · Nav2 (apt) · Python: numpy, PyYAML, matplotlib
- `src/pinky_pro/`: 공식 [pinklab-art/pinky_pro](https://github.com/pinklab-art/pinky_pro) @ b1600c3 (git 서브모듈). 직접 수정하지 않는다.
- `src/pinky_serving_sim/`: 이 프로젝트 패키지 (월드·맵·Nav2 파라미터·launch·검증 스크립트)
- `src/pinky_dashboard/`: 웹 대시보드 (Python 표준 라이브러리 HTTP 서버 + rclpy + OpenCV, 추가 설치 없음, [ADR-01](docs/decisions.md))

---

## 4. Installation & Build

Ubuntu 24.04 + [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)(`ros-jazzy-desktop`)이 설치된 PC 기준.

```bash
# 1) 받기 (pinky_pro 서브모듈 포함)
git clone --recurse-submodules https://github.com/ddoyo88/pinky_serving_ws.git
cd pinky_serving_ws
# (이미 받았는데 src/pinky_pro 가 비어 있으면) git submodule update --init

# 2) 의존성 (ros-jazzy-rmw-cyclonedds-cpp 없으면 'librmw_cyclonedds_cpp.so' 오류)
sudo apt update
sudo apt install -y python3-rosdep python3-colcon-common-extensions \
     ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-slam-toolbox \
     python3-opencv python3-matplotlib python3-numpy python3-yaml python3-scipy python3-pil
sudo rosdep init 2>/dev/null; rosdep update
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
pip install --break-system-packages "mujoco==3.6.0" "trimesh>=4,<5" "pycollada>=0.9,<1"   # MuJoCo 시뮬 (pinky_pro 안내와 같음)
sudo apt install -y fonts-noto-cjk          # 평면도 · 가구 자르기 본 PDF 한글 (선택)
sudo apt install -y v4l-utils               # 상부 카메라 확인용 v4l2-ctl (선택). 카메라가 안 열리면: sudo usermod -aG video $USER 후 다시 로그인

# 3) 빌드
colcon build --symlink-install --packages-up-to pinky_mujoco pinky_navigation pinky_serving_sim pinky_dashboard pinky_cafe_description
source install/setup.bash
```

`src/pinky_cafe_description` = 카페용 실물 로봇 모델(Pinky Pro + 앞 범퍼 + 뒤 컵 홀더 v1, Apache-2.0, 공식 pinky_pro에서 복사 — `NOTICE`). 배치의 로봇 치수(`cafe_layout.yaml`의 `robot`)는 여기서 잰 값. RViz로 보기: `ros2 launch pinky_cafe_description view_robot.launch.py show_cup:=true`

DDS는 CycloneDDS를 씁니다. 터미널마다 (또는 `~/.bashrc`에):
```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source scripts/sim_env.sh        # 시뮬만 할 때: 루프백 전용 DDS (와이파이 없어도 됨, 실물 로봇과는 통신 안 됨)
```
실물 로봇 2대의 IP는 `config/dds/cyclonedds_robots.xml`(서빙 1 노랑 **192.168.204.102**, 서빙 2 파랑 **192.168.204.104**, 와이파이 `fastcampus_13F`)와
`config/robots.yaml`의 `ssh`에 있습니다. 실물 모드 대시보드(`--sim` 없이)는 이 파일을 `CYCLONEDDS_URI`로 자동으로 씁니다.
다른 터미널에서 실물 토픽을 볼 때는 `export CYCLONEDDS_URI=file://$PWD/config/dds/cyclonedds_robots.xml`.
**반대 방향도 필요:** 이 PC의 IP가 두 로봇 `~/cyclonedds.xml`의 `<Peer>`에 있어야 로봇이 PC로 보냅니다 (아래 5-3 · 다른 PC에서 쓰기).

### 빠른 시작 (시뮬, 두 대 서빙)
`bash scripts/run.sh`(맨 위 [빠른 실행](#빠른-실행-처음-받은-pc에서-시뮬-띄우기))와 같은 것을 직접 치면:
```bash
source scripts/sim_env.sh                   # ROS · install · 루프백 DDS
ros2 run pinky_dashboard dashboard --sim    # 브라우저 http://localhost:8080 (--sim = 시뮬 도메인 47 · 48)
```
1. **실행** 탭 → **시뮬로 시작**: MuJoCo 카페(2대) → 두 대 Nav2 → 두 대 서빙 운영까지 자동 (약 30 s, 단계가 모두 '완료'가 될 때까지). 서빙 1은 픽업 1, 서빙 2는 픽업 2에서 시작.
2. **명령** 탭 → 서빙 운영 카드에서 로봇의 **음료 올림 → T1…T6** → 대시보드가 고른 자리(가로 / 세로)로 출발. 두 대는 10 s 넘게 차이를 두고 보냄.
3. 테이블에 도착해 컵을 가져가면(상부 카메라 · **음료 가져감**, 시간 제한 없음) → 자기 픽업존으로 돌아옴(픽업존 앞은 한 대씩). 기록 · 통계는 같은 카드 아래.

실물 로봇(서빙 1 = domain 37, 서빙 2 = domain 38)은 `--sim` 없이 `ros2 run pinky_dashboard dashboard` → 실행 탭 **실물로 시작** (`config/robots.yaml`의 `ssh`에 로봇 주소, 키 로그인 필요).

### 다른 PC에서 실물 로봇에 연결하기
PC와 두 로봇이 같은 와이파이(`fastcampus_13F`)에 있어야 합니다. 로봇 와이파이 · 도메인은 Pinky Studio(블루투스, [pinky_desktop](https://github.com/pinklab-art/pinky_desktop/releases) `.deb`)로 바꿉니다.
```bash
git clone --recursive https://github.com/ddoyo88/pinky_serving_ws.git && cd pinky_serving_ws
# (위 '설치'의 apt 패키지 + colcon build)
MYIP=$(hostname -I | awk '{print $1}')          # 이 PC의 IP
ssh-copy-id pinky@192.168.204.102; ssh-copy-id pinky@192.168.204.104   # 로봇 비밀번호는 직접 입력, 한 번만
for r in 102 104; do                              # 로봇 ~/cyclonedds.xml 에 이 PC를 Peer로 추가 (이미 있으면 그대로)
  ssh pinky@192.168.204.$r "grep -q $MYIP ~/cyclonedds.xml || sed -i 's#</Peers>#  <Peer Address=\"$MYIP\"/>\n      </Peers>#' ~/cyclonedds.xml"
done
source /opt/ros/jazzy/setup.bash && source install/setup.bash
bash scripts/run.sh --real                         # 실물 모드, http://localhost:8080 → 실행 탭 '실물로 시작'
```
확인: `ROS_DOMAIN_ID=37 CYCLONEDDS_URI=file://$PWD/config/dds/cyclonedds_robots.xml ros2 topic list` (bringup 뒤 `/odom` · `/scan`; 서빙 2는 38).
로봇 IP가 바뀌면 `config/dds/cyclonedds_robots.xml`과 `config/robots.yaml`의 `ssh`를 같이 고칩니다.

---

## 5. How to Run

### 5-1. Simulation
```bash
ros2 launch pinky_serving_sim cafe_sim.launch.py               # MuJoCo 창 + Nav2 + RViz
ros2 run pinky_serving_sim serve_tour                          # 픽업존에서 테이블마다 Tn → U턴 출구 → 빈 픽업존. 정지 오차 표
ros2 run pinky_serving_sim serve_tour --stops serve_T2 pickup  # 원하는 곳만 (서빙 뒤 U턴 출구는 자동, pickup = 나온 쪽 빈 픽업존)
ros2 run pinky_serving_sim serve_tour --no-exit ...            # U턴 출구 없이
ros2 run pinky_serving_sim serve_tour --load 5                 # 픽업존에서 팔이 싣는 시간(초)
```

| launch 옵션 | 기본값 | 설명 |
|---|---|---|
| `nav` | `true` | Nav2 (AMCL + map_server, `maps/cafe.yaml`) |
| `rviz` / `viewer` / `camera` | `true` | RViz / MuJoCo 창 / 전방 카메라 |
| `tray` | `true` | 몸체 뒤 컵 홀더 v1 + 앞 범퍼 (`pinky_serving_sim/tray.py`, `pinky_cafe_description` 메시, pinky_pro는 안 고침) |
| `spawn` | `pickup_1` | 시작 위치 (`config/poses.yaml` 이름, 항상 +x를 봄) |
| `use_gpu` | `false` | 하드웨어 OpenGL |

배치를 바꿀 때:
```bash
# config/cafe_layout.yaml 수정 후
ros2 run pinky_serving_sim generate     # world · map · poses · 평면도 다시 만들기
```

시연 사진 다시 찍기 (시뮬을 한 번 띄운 뒤, ROS 없이):
```bash
MUJOCO_GL=egl python3 scripts/render_scene.py              # docs/assets/cafe_mujoco.png (2대 장면, 대시보드로 시뮬을 한 번 켠 뒤)
```

SLAM으로 지도를 직접 만들어 보려면 `nav:=false`로 띄우고
`ros2 launch pinky_navigation gz_map_building.launch.xml` (실물 절차 연습용).

### 5-2. 대시보드 (서빙 1 · 서빙 2, 실행 · 관제 · 명령 · 캘리브레이션)
```bash
ros2 launch pinky_serving_sim cafe_sim_two.launch.py   # 한 카페에 2대 (시뮬은 서빙 1 domain 47, 서빙 2 domain 48 = `sim_domain_id`; 서로 라이다에 보이고 부딪힘; nav:=true 로 Nav2도)
ros2 run pinky_dashboard dashboard                     # 브라우저로 http://localhost:8080 (다른 PC: http://<IP>:8080)
```
로봇 2대는 **ROS_DOMAIN_ID로 나눕니다** ([ADR-02](docs/decisions.md), `config/robots.yaml`). 실물 = 축구 프로젝트 때 쓴 핑키 2대: 서빙 1 = pinky1 (LED · 관제 파랑) **domain 37**, 서빙 2 = raspi (LED · 관제 노랑) **domain 38** (로봇 라즈베리파이 `~/.bashrc`의 ROS_DOMAIN_ID, CycloneDDS 유니캐스트 — PC IP가 두 로봇 `~/cyclonedds.xml` `<Peer>`에, 두 로봇 IP가 PC `~/cyclonedds.xml`에). **시뮬은 47 · 48**(`sim_domain_id`)에서만: 대시보드를 `ros2 run pinky_dashboard dashboard --sim`으로 켜면 시뮬 도메인을 쓰고, `--sim` 없이(실물 모드) 켜면 시뮬 시작을 거부함 — 같은 도메인이면 시뮬의 `cmd_vel`로 실물 로봇이 움직이기 때문. `cafe_sim_two` · `multi_sim`도 늘 `sim_domain_id`를 씀.
네 탭(**실행 · 관제 · 명령 · 캘리브레이션**)이 모두 동작합니다. 위쪽에 로봇마다 상태 칸(토픽 Hz · 배터리 · 그 로봇만 **정지**), 오른쪽 위 **전체 비상 정지**(Space)는 두 로봇 모두 시험을 멈추고 cmd_vel 0을 보냅니다. 캘리브레이션은 위의 **서빙 1 / 서빙 2**를 골라 로봇마다 따로 하고, 결과도 로봇별 폴더에 저장됩니다.

| 탭 | 하는 일 | 결과 |
|---|---|---|
| 관제 (2대 한 화면) | **화면 순서(2026-12-22)**: 위 = 서빙 1 · 서빙 2 카드 나란히(상태 · 위치 · 로봇 카메라), 가운데 = 카페 지도, 아래 = 상부 카메라. 로봇 카메라 스트림은 영상이 들어올 때만 엶(브라우저는 같은 주소에 연결 6개까지라, 대시보드 탭 2개에서 빈 스트림이 지도 요청을 막았음). **자유 주행 카페(지금)**: 지도에 테이블 · 의자 · 픽업 1 · 2 · 트레이 자리, 두 로봇 위치 · Nav2 경로 · 서빙 투어 남은 길(`traffic/route`). 픽업존 앞을 한 대가 쓰는 동안 돌아오는 다른 로봇은 대시보드가 세움(`gate`). **예전 일방통행 카페**: 지도에 루프(초록 점선 + 방향 화살표) · 픽업존 · 대기존 · 양보존(들어가고 나가는 길 = 빨강 점선), 교통 정리 = 앞 로봇과 루프 간격(0.36 m 미만이면 뒤 로봇 정지). 아래는 예전 순환 동선(5테이블) 때 설명 — 카페 지도(Nav2 지도 위에 테이블 · 의자 좌석 · 등받이를 실제 크기 윤곽으로 — 1 cm 격자에서 메워지는 15 mm 틈도 보임, `poses.yaml`의 `furniture` — + 픽업 1·2 · U턴 동선(안쪽 실선 · 바깥 점선) · 양보 자리 · 정지 위치 이름)에 두 로봇의 몸체+트레이 모양 · 방향 · 궤적 · Nav2 경로/목표 · 라이다 점, 시뮬이면 실제 위치를 점선으로 겹쳐 추정 오차 표시. 위치 기준은 AMCL(odom 보정) → 시뮬 실제 위치 → 시작 위치+odom. 로봇별 Nav2 상태(멈춤 · 이동 중 · 도착 · 실패), 서빙 투어의 남은 경로(U턴 FollowPath 구간 포함), 남은 거리 · 예상 시간 · 복구 횟수, 속도/명령, 배터리, 진행 중 작업, 카메라. **두 로봇 거리** 0.6 m 미만 주의 · 0.45 m 미만 경고. 로봇 카드의 **픽업존으로 / 취소** 버튼으로 Nav2 목표를 보냄 — 가까운 빈 픽업존, 서빙 투어 중·캘리브레이션 중에는 거부. **교통 정리**(켜고 끄기): 두 로봇의 Nav2 경로 + 서빙 투어의 남은 경로(`traffic/route`)를 비교해 통로에서 마주치면 안쪽 로봇이 벽 쪽 양보 자리(`poses.yaml` `yield`, 바깥 U턴 길)로 들어가 기다렸다가 그대로 앞으로 빠져나감, 열린 곳에서 길이 겹치면 먼 쪽이 제자리 대기. 지나가는 로봇이 양보하던 로봇에서 50 mm 넘게 멀어지고(돌아오는 길이 아니면) 양보하던 로봇도 바로 출발 — 하나씩 끝까지 기다리지 않음. 테이블에서 음료를 기다리며 서 있는 로봇은 장애물로 보고 그쪽으로 가는 로봇을 세움. 두 로봇이 테이블에서 서로 길을 막으면(같은 통로 T1 · T4, 통로 끝 T4 · T5) 한 대가 먼저 후진해 멈추고, 다른 한 대가 바깥 길로 양보 자리에 들어간 뒤, 먼저 로봇이 U턴해 나가면 따라 나감(TC-26). 돌아가는 로봇은 자기 픽업존을 예약하고, 픽업존 앞을 지나는 로봇이 있으면 다른 로봇은 그 앞에 들어가지 않음 (`pinky_dashboard/traffic.py`, 서빙 투어는 `traffic/hold` 동안 멈춤) | 화면만 (저장 없음) |
| 상부 카메라 (관제 탭 아래) | 천장 카메라 1대로 카페 전체. 대시보드 PC에 USB로 꽂으면 OpenCV(V4L2, MJPG 1280×720)로 바로 읽어 관제 탭에 보여 줌 — ROS 필요 없음, 뽑았다 꽂으면 3 s 안에 다시 붙음. 설정 `config/overhead_cameras.yaml`(`device`는 `/dev/v4l/by-id/...` 권장, `rotate`로 거치 방향 보정). 카메라 = Intel RealSense D455f 컬러(YUYV 1280×800, 센서 전체 — 640×480은 좌우가 잘림). **배치 자리 표시**: `ros2 run pinky_dashboard overhead_calib --write`가 화면의 초록 바닥 가장자리(먼 벽 · 왼쪽 · 오른쪽 벽, 바닥 1370×960)로 카메라 위치를 구해 `overhead_cameras.yaml` `pose`에 저장(가까운 벽은 화면에서 바닥 끝을 가려 안 씀) → 관제 화면에 `cafe_layout.yaml`의 테이블 바닥 자리(노란 굵은 선 + 윗면 가는 선) · 픽업존 · 대기존을 겹쳐 그림, 그 선에 테이블 밑변을 맞춰 놓으면 됨. 카메라를 옮기면 다시 실행. 2026-12-19 거치: 카메라 x 662 · y −72(가까운 벽 바로 바깥) · 높이 721 mm, 가장자리 오차 1.9 mm, 마커 8장이 모두 같은 크기(64–70 mm)로 나와 맞음 확인 `fourcc`로 MJPG(웹캠) · YUYV(RealSense) 고름, RealSense는 다시 꽂으면 노드 번호가 바뀌어 `device: name:RealSense`(이름 + fourcc로 찾기). **ArUco 마커**(5×5, `aruco.dict`)를 5 Hz로 찾아 영상 위 초록 테두리 + 번호, 아래에 보이는 마커 목록 ("ArUco 마커 표시" 끄기 가능, `labels`로 번호 → 이름) | `/api/overhead/stream?id=cam1` · `/api/overhead/snapshot?id=cam1` |
| 실행 (로봇별) | 시뮬레이션 · 실물 bringup(robots.yaml 의 `ssh`, 키 로그인만, 저장된 캘리브레이션 값 넣음) · Nav2(초기 위치 = `start_pose`) · RViz · 서빙 투어를 시작/정지, 출력 보기. "두 대 시뮬 시작 / 두 대 Nav2 시작 / 모두 정지". 같은 domain 에 odom 이 이미 있으면 시뮬을 안 켬, 시뮬과 실물 bringup 은 같이 안 켬, 서빙 투어는 Nav2 뒤에만 | 출력 `log/dashboard_sim/` · `log/dashboard_real/<로봇>_<항목>.log` (시뮬 · 실물 대시보드를 같이 켜도 안 섞임). **명령 탭에서 서빙**(2026-12-26): 서빙 지시에서 테이블 하나 → 서빙 시작 = 서빙 운영 '음료 올림'(꺼져 있으면 켜고 픽업존 대기가 되면 출발), 서빙 운영 카드의 음료 올림 버튼도 실물에서 보임(팔이 아직 없어서). 자유 주행 카페에서는 실행 탭에 '서빙 투어'가 안 보임 — 한 대가 음료 하나씩이라 서빙 운영(음료 올림 → 그 테이블)만 씀 (API로 켜도 서빙 운영으로 돎, 정해진 순서 투어는 거부). 대시보드를 끄면 여기서 켠 프로세스도 정지 |
| 실행 · 한 번에 시작 | **시뮬로 시작 / 실물로 시작**: 시뮬(또는 두 로봇 실물 bringup) → odom 확인 → 두 대 Nav2 → AMCL 위치 확인 → 두 대 서빙 운영(픽업존 대기)까지 차례로 켜고 단계별 진행 · 실패를 보여 줌. 이미 켜진 것은 건너뜀, '모두 정지'로 대시보드가 켠 것 모두 끔 (`pinky_dashboard/startup.py`). 실물이면 bringup과 함께 **로봇 카메라**(`scripts/robot/pi_camera_pub.py`)와 **얼굴 화면**(`scripts/robot/pi_face.py`: 앞 LCD = 기다릴 때 happy 얼굴, 테이블로 갈 때 큰 테이블 번호 + '테이블로 가는 중', 도착하면 '음료를 가져가세요', 실패 = sad · 소리(부저) = 테이블 도착 딩동 · 받음 확인 도-미-솔 · 실패 삑 삑 · 후진하는 동안 후진음(엘리제를 위하여), 앞으로 갈 때 주행음(자전거)은 꺼 둠 — `--ride`로 켬 · LED 띠 = `robots.yaml`의 `led` — 서빙 1 파랑, 서빙 2 노랑)도 SSH로 복사해 켬. 한 대가 꺼져 있으면 odom 대기에서 멈추므로 한 대만은 실행 탭에서 따로 | — |
| 받음 (상부 카메라) | 테이블에서 기다리는 동안 상부 카메라로 **트레이**(컵 높이)와 **테이블 윗면**을 도착 직후 모습과 비교 — 트레이가 바뀌고(컵이 떠남) 테이블 윗면에 새 물체가 생기고 화면이 1초 동안 가만하면(손이 움직이는 중이 아님) 자동 '받음' (`pinky_dashboard/cup_watch.py`, 투명 컵은 라이다에 잘 안 잡힘). 관제 상부 카메라 화면에 두 영역을 그림 (주황/하늘 → 초록) | — |
| 명령 · 서빙 운영 | **자유 주행 카페(지금)**: 두 대 다 자기 픽업존에서 시작. 음료 올림 → 테이블을 고르면 대시보드가 가로 / 세로 자리를 고르고(상대가 쓰거나 막는 자리 빼고, 다 막히면 비면 출발) `tray/loaded`로 보냄 → 컵을 가져가면(시간 제한 없음, `--pickup-wait 0`) 자기 픽업존. 실패하면 '실패' 줄 + **지금 다시 시도** 버튼(`service/retry`). **예전 일방통행 카페**: 한 대는 픽업존, 한 대는 대기존에서 시작. 픽업존 로봇에 아무 테이블(T1–T6) 음료나 올리면 루프를 따라 그 테이블 → 음료 가져가면(최대 60 s) 루프를 계속 돌아 대기존('대기존' 상태) → 픽업존이 비면 들어가 다음 음료를 기다림. 통로 규칙 없음. 아래는 예전 순환 동선 때 설명 — **서빙 운영**(위 카드): '두 대 운영 시작' → 각 로봇이 `serve_tour --service`로 픽업존에서 기다림. **음료가 트레이에 올려진 로봇이 바로 그 테이블로 출발**(배정 없음), 음료를 가져갈 때까지(최대 60 s, 예전) 기다렸다 U턴 → 나온 쪽 픽업존으로 후진 주차. 실제 로봇은 팔 · 트레이 센서가 `tray/loaded {"table"}` · `tray/taken`을 보내고, **시뮬에서만** 로봇별 '음료 올림 → T1…T5' · '음료 가져감' 버튼이 그 대신. **자기 통로 음료만**: 픽업 1(아래 통로)에는 T2 · T3 · T5, 픽업 2(위 통로)에는 T1 · T2 · T4 — 로봇이 `service/state`의 `tables`로 알려 주고(실제 팔은 이걸 보고 실음), 대시보드는 그 버튼만 보이며, 건너편 테이블 음료가 오면 로봇은 출발하지 않음. 돌아올 픽업존에 다른 로봇이 서 있으면 대시보드가 그 로봇을 빈 픽업존으로 옮김(`service/move`). 아래 표 = 서빙 기록(가는 시간 · 테이블에서 · 음료 · 돌아온 시간)과 **서빙 통계**(오늘 · 전체 · 테이블별 · 로봇별 평균, 음료 가져간 비율) — 기록은 `service_trips.jsonl`에 저장돼 대시보드를 다시 켜도 남음, '통계 초기화'로 지움. (`pinky_dashboard/service.py`) |
| 명령 (로봇별 카드 2개) | **서빙 지시**: 테이블 T1–T5를 누른 순서대로 → 끝나면 나온 쪽의 빈 픽업존 → `서빙 시작`(서빙 투어와 같음, Nav2 먼저) · `투어 정지`, 진행 상황 한 줄. **이동**: 픽업존으로 · 목표 취소. **수동 조종**: ▲▼⟲⟳ 를 누르고 있는 동안만 움직임(느리게 0.06 m/s · 0.5 rad/s / 보통 0.12 · 1.0, 서버 상한 0.15 · 1.2). 페이지가 0.15 s마다 다시 보내고, 끊기면 0.4 s 안에 cmd_vel 0 (데드맨). Nav2 이동 · 서빙 투어 · 양보 · 캘리브레이션 시험 중에는 막힘. 로봇마다 `이 로봇 정지` | 화면만 |
| 오도메트리 (로봇별) | 직진(odom으로 1 m 재고 정지) → 줄자 실측 mm 입력 → `wheel_radius`, 제자리 회전(720°) → 방향 오차 ° 입력 → `wheel_separation`. 시뮬은 `/ground_truth`, IMU가 있으면 IMU 각이 자동 실측값 | `calibration/<로봇>/pinky_calibration.yaml` + `ROS_DOMAIN_ID=37 ros2 launch pinky_bringup bringup_robot.launch.xml wheel_radius:=… wheel_separation:=…` 명령 |
| 카메라 | pinky_study 절차: 8×6 내부 코너 · 25 mm 체커보드, 실시간 코너 표시 · 커버리지 막대 · 캡처(C) 또는 `calib_img` 폴더 불러오기 → OpenCV 계산, 사진별 오차, 왜곡 보정 미리보기 | `calibration/<로봇>/camera/front_camera.yaml` (ROS camera_info) + `camera_matrix.npy` · `dist_coeffs.npy` |
| IMU | BNO055 정지 측정(자이로 바이어스·노이즈, \|a\|, 기울기), 회전 시험 때 자이로 단위·방향 점검 | yaml의 `imu:` |

pinky_bringup은 시작할 때만 파라미터를 읽으므로 저장 뒤 bringup을 저장된 명령으로 다시 띄웁니다. 캡처 사진(`calibration/*/camera/images/`)은 git에서 제외.

### 5-3. Real robot (두 대 실물)
1. **로봇마다 domain 나누기**: 서빙 1(pinky1, 파랑) 라즈베리파이 `export ROS_DOMAIN_ID=37`, 서빙 2(raspi, 노랑) `export ROS_DOMAIN_ID=38` (+ 위의 CycloneDDS 설정, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`).
2. **대시보드가 bringup을 켜게 하려면** `config/robots.yaml`의 `ssh:`에 `pinky@<로봇 IP>`를 넣고(지금 .102 · .104, 대시보드가 ssh로 ROS 환경 · CycloneDDS · domain을 직접 설정해 `bringup_robot.launch.xml`을 켬) PC에서 `ssh-copy-id pinky@<로봇 IP>` (비밀번호 없이 키로 접속돼야 함). 비워 두면 실행 탭이 로봇에서 칠 명령만 보여 줌.
3. **캘리브레이션 탭**(로봇마다): 오도메트리(직진 1 m 줄자 실측 → `wheel_radius`, 720° 회전 → `wheel_separation`) · 카메라(8×6 체커보드 25 mm) · IMU. 결과는 `calibration/<로봇>/pinky_calibration.yaml` — bringup을 저장된 값으로 다시 켬. 지금 두 대 값 = **축구 프로젝트 때 잰 바퀴 값**(같은 로봇, 반지름 0.027672 · 간격 0.098113 m, 6번씩 반복, 기본값보다 +2.5 % · +2.1 %).
4. **지도**: 실물 카페를 만든 뒤 SLAM(로봇 domain에서 `ros2 launch pinky_navigation map_building.launch.xml`)으로 지도를 만들고 픽업존 · 서빙 위치를 실측해 `cafe_layout.yaml`에 맞춤 (`generate`). 그 전에는 시뮬 지도(`maps/cafe.yaml`)로 시험.
5. **실행** 탭 → **실물로 시작** (bringup → Nav2 → 서빙 운영). 팔 · 트레이 센서가 각 로봇 domain에 `tray/loaded {"table": "T3"}` · `tray/taken`을 보내면 시뮬과 똑같이 움직임 (`service/state`의 `tables` = 그 로봇이 받을 수 있는 테이블).
6. 음료 때문에 속도를 낮춰 둠(직진 0.12 m/s · 가속 0.3 m/s²) — 실제 컵을 올려 보고 `params/cafe_nav2_params.yaml`에서 맞춤.

### 5-4. CafeOS 연동 (팀 공용 `cafe_interfaces`)
팀 공용 통신 패키지 [cafeOS-robotics/cafe_interfaces](https://github.com/cafeOS-robotics/cafe_interfaces)를 서브모듈 `src/cafe_interfaces`로 받음(고치지 않음, 바꿀 점은 그 레포 이슈로). 핑키 담당 = 액션 `/cafe/serving/task`(`GO_PICKUP` · `DELIVER`) + 상태 `/cafe/serving/status`.

```bash
git submodule update --init src/cafe_interfaces          # 처음 받은 PC
colcon build --symlink-install --packages-select cafe_interfaces cafe_common pinky_dashboard && source install/setup.bash
# 1) 가짜만으로 확인 (주문이 DONE까지 가면 정상)
ros2 launch cafe_common fake.launch.py
ros2 run cafe_common fake_kiosk --ros-args -p menu:=RCP-COLDBREW -p options:=OPT-NO-ICE:1
# 2) 핑키 담당 시험: 가짜 핑키를 끄고 cafe_bridge를 켬 (대시보드가 서빙 운영 중이어야 함, 로봇이 실제로 움직임)
ros2 launch cafe_common fake.launch.py serving:=false
ros2 run pinky_dashboard cafe_bridge --ros-args -p url:=http://localhost:8081    # 시뮬은 8080
```

| CafeOS 작업 | `cafe_bridge`가 하는 일 | 성공으로 답하는 때 | 실패 코드 |
|---|---|---|---|
| `GO_PICKUP` | 자기 픽업 자리에 서 있는(idle) 로봇 중 오래 쉰 쪽을 그 주문에 묶음. 서빙 운영이 꺼져 있으면 켜고 기다림 | 로봇이 픽업 자리에 서 있음 (결과 `detail` = `serving1 pickup_1`) | `NO_ROBOT`(300 s) · `DASHBOARD_NOT_FOUND` |
| `DELIVER` | 묶인 로봇에 음료 올림(`loaded`, `TABLE-03` → `T3`) | 테이블 도착 + 받음(상부 카메라 · 버튼) 뒤 돌아가기 시작 | `NAV_FAILED` · `NOT_TAKEN`(받음 없이 돌아옴 — 지금은 시간 제한이 없어 거의 없음) · `DELIVER_TIMEOUT`(600 s) |

- `cafe_bridge`는 **CafeOS와 같은 ROS_DOMAIN_ID**에서 켬. 로봇(37 · 38)과는 대시보드 HTTP로만 말해서 domain이 섞이지 않음.
- 여러 명이 같은 네트워크에서 시험하면 섞이니 각자 다른 domain(예: `ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`).
- 실패하면 약속대로 `ERROR`가 되어 다음 작업을 받지 않음 → 로봇을 확인한 뒤 `cafe_bridge`를 다시 켬.

---

## 6. Troubleshooting & Key Issues

- **실물 서빙 2가 Nav2 목표마다 거절 (2026-12-26):** `FollowPath called with goal_checker name  in parameter 'current_goal_checker'`
  → 도착 판정이 3개라 기본 NavigateToPose BT(FollowPath에 이름 없음)가 늘 실패 (대시보드 '이동' 버튼 · 기본 투어).
  `behavior_trees/navigate_to_pose.xml`(general_goal_checker 지정)을 `cafe_nav.launch.py`가 기본 BT로 넣음.
  한 버튼 시작은 두 대를 다 기다리므로 서빙 1이 꺼져 있으면 'odom 90 s 안에 안 옴: 서빙 1'로 멈춤 — 한 대만은 실행 탭에서 따로 켬.
- **투명 컵이 라이다에 잡혔다 안 잡혔다 함 (2026-12-26, [ADR-05](docs/decisions.md)):** 라이다는 몸체 낮은 곳의 한 줄 → 컵을 믿고 쓸 수 없음.
  받음은 상부 카메라로: 트레이에서 컵이 사라지고 테이블 윗면에 생기면 자동 받음 (`cup_watch.py`, TC-38).
- **테이블별 자리 고정 (2026-12-26 사용자):** T2 · T5 = 뒤로(세로 자리, 곧게 후진), T3 · T4 = 옆으로(옆면 자리), T1 · T6 = 대시보드가 상황 따라 가로/세로. `cafe_layout.yaml` 테이블에 `use: alt` → generate가 `free.fixed` → 대시보드 `stops_of`가 그 자리만. 겹치면 한쪽이 가로: 고정 자리가 상대 로봇과 겹치면 가로 자리로 — T2 + T4 → T4 가로, T3 + T5 → T3 가로, T3 + T4는 둘 다 가로일 때만 같이 섬(먼저 간 로봇이 옆면에 있으면 두 번째는 기다림), T2 + T5는 T2 · T5 가로가 너무 가팔라 한 대가 기다림.
- 실행 탭 '서빙 투어'로 두 대를 돌리니 서빙 1이 노랑 자리에 주차, 서빙 2는 가운데서 '자리 비기를 기다림' (2026-12-26): 옛 정해진 순서 투어는 아무 빈 픽업에나 세우고 gate · 받음 · 테이블 대기가 없음 → 자유 주행 카페에서는 '서빙 투어' = 서빙 운영, 정지 위치 목록은 거부. 같은 원인 찾기를 어렵게 한 것: 시뮬(8080) · 실물(8081) 대시보드가 같은 로그 파일에 씀 → `log/dashboard_sim` · `log/dashboard_real`.
- 서빙 2가 파랑 픽업(pickup_1)으로 들어감 (2026-12-26): 자유 주행 서빙 운영은 켜질 때 **가장 가까운** 픽업을 자기 자리로 삼았음 — 실행 탭 기본 투어가 서빙 2를 pickup_1에 세워 둔 채 서빙 운영을 켜서. → 대시보드가 `robots.yaml` `start_pose`를 `serve_tour --home`으로 넘김(서빙 1 = pickup_1 파랑, 서빙 2 = pickup_2 노랑), 다른 데 서 있으면 먼저 자기 자리로 감.
- 뒤 LED가 파랑으로 남아 있던 것: 축구 때 `pinky_display.py`가 LED 띠(pinkylib, 8칸)에 팀 색을 켜 둔 것. 공식 `pinky_lamp_control`(GPIO 19)은
  이 로봇에서 보이는 LED가 없음 → 얼굴 화면(`pi_face.py`)이 LED 띠도 맡음 (`robots.yaml` `led`).
- 재부팅 뒤 '픽업존으로 이동'이 바로 "도착"으로 끝나고 안 움직임: '실물로 시작'은 AMCL을 각 로봇의 픽업 자리(`start_pose`)에서 시작하는데 로봇은 T6 옆에 있었음(0.3 m 어긋남, 라이다로 안 돌아옴). → **상부 카메라로 위치 잡기** (`marker_pose.py`): 로봇 위 ArUco 마커(`robots.yaml` `marker`: 서빙 1 = 20, 서빙 2 = 21)를 상부 카메라로 읽어 `/initialpose`로 넣음. '실물로 시작'이 AMCL 뒤 자동으로 하고, 명령 탭 서빙 운영 칸에 '두 대 위치 잡기' · 로봇별 '위치 잡기'. 처음 한 번 **마커 맞추기**가 필요함: 로봇을 픽업 자리에 놓고 시작한 뒤(또는 서빙 뒤 Nav2 위치가 맞을 때) 누름 → `calibration/markers.yaml`(마커 높이 · 로봇 안 위치 · 방향, 0.3 m 넘게 떨어진 곳 두 군데 이상이면 높이까지 맞춤).
- 두 대가 돌아오다 픽업 앞에서 막힘 (72쌍 T3 → T6 실패): T6 자리가 픽업 1 앞 회전 공간에, T1 자리가 픽업 2 앞에 걸림. 예전 '한 대씩'은 T6에 선 로봇을 세워 버림 → 돌 자리에 다른 로봇이 있으면 돌아오던 로봇이 밖에서 기다리고 막는 로봇이 먼저 들어감 (`service.dock_blocker`, TC-42).
- 실물 두 대가 둘 다 움직이다 부딪힘 (서빙 1 → T4 옆 길 위 · 서빙 2 → T5 앞 회전): 자리 겹침 표는 서 있는 로봇만 봄 → 둘 다 움직이며 10 cm 안으로 가까워지면 **나중에 출발한 로봇이 멈추고 먼저 출발한 로봇이 먼저 감**, 15 s 넘게 붙어 있으면 한 번 바꿈. 먼저 간 로봇이 픽업 gate에 서 있으면 나중 로봇이 감 (안 그러면 서로 기다림) (`service.near_tick`, TC-43).
- 그래도 또 부딪힘 (거리로 세우면 7–8 cm에서야 걸림) → 두 대의 Nav2 경로 앞 1 m를 비교해 엇갈리거나 마주 오면 **만나기 전에** 나중에 출발한 로봇이 기다리고, 길이 비키면 바로 다시 감. 안 겹치면 둘 다 같이 움직임 (`service.plan_tick`, TC-44). 실물 2대가 부자연스러움 (T5 들어가기 102 s · 출발 때 '정지 (invalid source)' · 기다림이 1–2 s마다 바뀜) → T4 세로 × T5 세로를 **둘 다 움직일 때만** 같이 못 쓰는 쌍으로(`moving_conflicts`, 한 대가 서 있으면 감 — TC-51), collision_monitor `transform_tolerance` 0.5 s (로봇 시계 0.25 s 앞섬), 길이 1 s 비어야 출발 · 출발 뒤 3 s 안 세움 (TC-47). 나가던 로봇을 픽업 '한 대씩'이 길 가운데 세워 다른 로봇이 부딪힘 → 돌 자리 막힘은 돌아오는 로봇만, 둘 다 나가면 먼저 출발한 로봇 차례, 길 위에 서 있는 로봇 앞에서는 늘 기다림 (TC-48). 프리 주행은 Nav2 'navigating' 경로가 없어 serve_tour의 `traffic/route`로 비교.
- 받음을 못 봄 (서빙 1 T4): 로봇이 서는 순간 상부 카메라가 끊기고 그사이 컵을 가져감 → 끊기기 전 기준 그림을 두고 다시 멈춘 그림과 비교, 못 보면 이유를 로그에 남김 (`cup_watch`, TC-45).
- 의자 실측 (2026-12-26): 테이블마다 의자 간격이 달라 `cafe_layout.yaml` `chair_gaps: [의자 0, 의자 1]`(mm, 상부 카메라를 좌판 높이에서 펴서 잼, ±10 mm). 서빙 자리 · 겹침은 그대로(가장 가까운 건 테이블 · 벽). 관제 '배치 자리 표시'에 의자도 그림.
- 재부팅 직후 '실물로 시작'에서 얼굴 화면이 안 나옴: `pi_face.py`가 LCD를 켜다 `lgpio.error: 'GPIO not allocated'`로 꺼짐(부팅 1분 안, bringup과 같이 켤 때). 1분 뒤 다시 켜니 정상 → LCD 켜기를 3 s 간격 10번까지 다시 시도. 그래도 안 나오면 실행 탭에서 '얼굴 화면'을 다시 켬.
- **자유 주행 경우의 수 (2026-12-22, 진행 중):** 찾아서 고친 것
  - Nav2 도착 판정이 여러 개면 FollowPath에 `goal_checker_id`를 꼭 줘야 함(빈 이름은 전부 거절) → serve_tour 모든 호출에 이름 지정.
  - 곧은 구간 끝에 각도 오차 14°까지 '도착' → 비뚤게 선 채 회전하다 트레이 모서리가 옆 픽업존 로봇에 닿아 충돌 감시가 멈춤
    → `line_goal_checker`(2 cm) · `align_goal_checker`(3°) 추가, 곧은 구간 앞뒤 제자리 정렬.
  - 가운데 구간: Nav2는 5 cm 안에서 '도착'인데 serve_tour는 4 cm를 요구해 같은 시도를 15번 반복 → 가운데 구간도 2 cm 판정.
  - 앞 구간의 도착 상태가 남아 다음 목표를 일찍 끝냄 → `stateful: false`. 후진 구간의 RPP 충돌 검사(남은 라이다 자국에 헛 충돌) 끔
    — 실제 스캔은 collision_monitor가 지킴.
  - 충돌 감시 영역 · 시뮬의 상대 로봇 상자가 몸체+트레이의 바깥 사각형(뒤쪽 폭 120)이라 실제(트레이 폭 96)보다 커서 옆 로봇과
    헛 충돌 → 실제 모양(+5 mm)으로 (`generate.py`, `multi_sim.py`).
  - 픽업존 두 곳을 50 mm 더 띄움(로봇 간격 40 → 90 mm).
  - 라이다(`rplidar_link`)는 로봇 앞뒤가 180° 돌아 있음 — 스캔 각도를 읽을 때 주의 (가까운 점은 헛것이 아니라 옆 로봇이었음).
  - 2026-12-23 경우의 수 (배치 f): 한 대씩 1~3번 성공. 두 대(한 대씩 출발) 4~8번 실패 — 가운데 통로에서 마주침, 같은 자리(T3 · T4) 예약 없음,
    서 있는 로봇이 픽업 출구 막음, 후진으로 들어갈 때 ~15° 틀어짐. → 가운데를 비운 배치 j로 바꿈. 남은 것: 자리 예약 · 막힘 규칙 ·
    가운데 한 대씩, 후진 각도, 실패 뒤 복구, 배치 j로 경우의 수 다시.
  - 대시보드 테스트: 일방통행 전제 5개는 고정 자료(`test/fixtures/poses_oneway.yaml`)로 옮김 — 34개 모두 통과.
- 노드가 `wlp0s20f3: does not match an available interface` / `failed to create domain`으로 죽음
  → `~/cyclonedds.xml`이 없는 네트워크 장치 이름을 가리킴 (와이파이 이름이 `wlo1`로 바뀜).
  `~/cyclonedds.xml`을 `<NetworkInterface autodetermine="true"/>`로 고쳐 해결 (`config/dds/cyclonedds_robots.example.xml`처럼).
  와이파이 없이 시뮬만 할 때는 터미널마다 `source scripts/sim_env.sh` (루프백 전용, 실물 로봇과는 통신 안 됨).
- 2대 시뮬은 `multi_sim.py`가 pinky_mujoco의 모델 생성기로 로봇을 2번 넣은 **한 카페**입니다 (pinky_pro는 안 고침). 로봇마다 보이지 않는 몸체+트레이 상자(geom group 3)가 있어 상대 라이다에 잡히고 서로 부딪힘. 시뮬은 두 로봇 공용이라 실행 탭에서 켜고 끄면 둘 다 켜지고 꺼짐.
- upstream `dev/multi` 브랜치(namespace 방식)는 `wheel_radius`·`wheel_separation` 파라미터를 없애 로봇별 캘리브레이션을 넣을 수 없어서 domain 분리를 택함 ([ADR-02](docs/decisions.md)).
- **일방통행 6테이블 (TC-30):** 대기존에 막 도착한 로봇이 바로 출발하면 컨트롤러가 'collision ahead'로 거절 → 멈춘 뒤 1.5 s 기다리고, 거절되면 로컬 코스트맵을 지우고 다시(최대 5번), 로컬 코스트맵은 2D ObstacleLayer로, `UTurn` 컨트롤러 자체 충돌 검사는 끄고 라이다 충돌 감시에 맡김. 정지점은 serve_tour가 지나는 순간 직접 멈춤(목표 허용 5 cm를 놓치면 지나쳐 되돌아 돌았음). 시뮬은 로봇을 시작 위치 방향(남쪽)으로 놓음.
- **예전 5테이블 순환 배치 (TC-29):** 로봇 치수를 실물(컵 홀더 포함 약 195 × 110, 회전 지름 약 320)로 바꾸니 지금 동선(U턴 두 길 · 양보 자리 · 픽업 2곳)이 그대로 들어감. 예전 임시 트레이(120 × 155, 회전 지름 430)로는 안 들어갔음. 바뀐 것: 의자 없앰(`chair_seat` 없으면 의자 없음), 충돌 감시 상자도 `generate`가 맞춤(예전 값이 커서 벽에 닿은 것으로 보고 픽업존에서 못 나갔음), 교통 정리 거리 기준을 실물 크기에 맞게 줄임(`CONFLICT_D` 0.40 → 0.30 등 — 두 통로 줄이 0.405 m라 나란히 가는 두 대를 교차로 봤음). 시뮬 두 대 동시 7가지 중 6가지 통과, **T5 + T1 동시 출발은 아직 실패** (조사 중, [docs/vnv.md](docs/vnv.md) TC-29).
- **예전 1800 × 1200 배치의 한계 (TC-13, 기록):** 가구는 줄었지만 로봇(트레이 포함 242 × 155, 회전 지름 약 430)은 실물 크기 그대로라 여유가 거의 없음 — 통로 313(로봇 폭 155 + 패딩 60 = 215는 지나가지만 안에서 회전 불가, 두 대 교행 불가), 순환 꺾는 점 여유 49 mm. 양보 자리 `yield_T2`/`yield_T4`는 x 1650(`loop.yield_x`, 꺾는 점보다 오른쪽)에 두고 벽 안으로 맞췄지만, 꺾는 점 회전 원과는 겹침 (여유 부족). 교통 정리 단위 시험은 위치를 `poses.yaml`에서 읽어 배치를 따라감 (20개 통과). **시뮬 주행 (2026-12-17):** 서빙 1 혼자 `serve_T3 waiting_1` → T3 서빙(79 mm · 5.6°)과 순환 출구는 OK, 출구 끝점(0.507, 0.83)에서 대기 1로 돌아가다 실패 — 그 자리는 T1·T5 왼쪽 의자와 약 190 mm라 제자리 회전(패딩 포함 지름 약 490)을 못 함(Nav2 "collision ahead"). 의자 왼쪽 벽 쪽 열(435 mm)도 회전 지름보다 좁고 대기존이 차지함 → 대기·픽업으로 돌아가는 동선은 배치를 손봐야 함.
- 교통 정리 규칙: 통로에서 마주치면 양보 자리(벽 쪽) 입구에 더 가까운 로봇이 들어가 비켜 줌 (TC-12 · TC-15, 시뮬 주행 검증 전).
- 서빙 2처럼 `start_pose` 의 yaw 가 0 이 아닌 곳(loop_west_hi = 3.142)에서 시뮬은 항상 +x 를 보고 시작 → Nav2 를 pose yaw 로 띄우면 AMCL 이 180° 틀림. 대시보드는 시뮬일 때 `cafe_nav.launch.py yaw:=0.0` 을 넘김.
- Nav2 를 정지하면 `component_container_isolated` 가 종료 중에 SIGSEGV 를 냄 (Nav2 쪽 종료 문제, 동작에는 영향 없음).
- 대시보드가 SIGTERM에 안 꺼지던 문제 → rclpy 신호 처리기를 끄고(`SignalHandlerOptions.NO`) 서버가 직접 처리.
- `pinky_imu_bno055`가 자이로를 **deg/s**로 내보냄(원시값 ÷ 16), `sensor_msgs/Imu` 규약은 rad/s. 서브모듈은 안 고치고 대시보드 IMU 탭에서 확인만 함. robot_localization 등에 넣을 때 주의.
- pinky_pro에는 캘리브레이션 코드가 없음. 카메라 절차는 [pinky_study](https://github.com/pinklab-art/pinky_study/blob/main/1_pinky_blue/part3/01_calibration.md)(Pinky Blue, pinkylib — 소스 비공개)를 OpenCV로 다시 구현.
- 서빙 정지 방향 오차가 12–16° → Nav2 기본 `yaw_goal_tolerance` 0.25 rad(14°) 때문. 아직 조정 안 함 ([docs/vnv.md](docs/vnv.md)).

---

**카페 배치 실측용 (2쪽):** `docs/cafe_build_plan.pdf` — 1쪽 치수 도면(벽 · 테이블 · 의자 · 픽업존 사이 거리 전부, 트레이 자리 분홍; 그림 `docs/assets/cafe_build_plan.png`, 위 §2), 2쪽 좌표 표(테이블 · 의자 · 픽업존 테이프 · 트레이 자리 14곳의 x · y 범위, 로봇 중심 · 바라보는 쪽). 원점 = 바닥 안쪽 왼쪽 아래 모서리. `cafe_layout.yaml`을 바꾸고 generate 한 뒤 `ros2 run pinky_serving_sim build_plan`으로 다시 만듦.

**가구 자르기 본 (A4, 1:1):** `docs/cut_templates.pdf` — 테이블(의자가 있으면 의자 좌석 · 등받이도)의 면을 실제 크기로, 부품별 개수 표와 100 mm 확인 눈금. `cafe_layout.yaml`을 바꾸면 `ros2 run pinky_serving_sim cut_templates`로 다시 만듦. 실제 크기(100 %)로 인쇄.

## 7. 더 자세한 문서
- [docs/README.md](docs/README.md): 문서 색인
- [docs/vnv.md](docs/vnv.md): 시험 기록
- [docs/decisions.md](docs/decisions.md): 결정 기록 (ADR)
