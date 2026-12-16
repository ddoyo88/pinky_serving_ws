# pinky_serving_ws — 핑키로봇 서빙

> 이 README는 로보틱스 실전 프로젝트 문서화 가이드의 6대 목차(요약·시연 → 아키텍처 → 환경 → 설치 → 실행 → 문제 해결) 순서로 정리되어 있습니다. 기획·설계·검증 기록은 [docs/README.md](docs/README.md)에서 찾을 수 있습니다.

## 1. 한 줄 요약 & 시연

![MuJoCo 카페 장면: 테이블 6 (3줄 × 2열) · 의자 12 · 픽업존(파랑) · 대기 위치(노랑) · 서빙 정지 위치(분홍) · 오른쪽 끝 회전 지점(회색 원) · T6 서빙 위치의 핑키+트레이](docs/assets/cafe_mujoco.png)

Pinky Pro가 트레이에 음료를 싣고 카페 테이블 6곳에 서빙하는 프로젝트. 지금 단계는 **실물 카페를 만들기 전에 도면 그대로 시뮬레이션 환경을 만들고 Nav2로 갈 수 있는지 확인**한 것까지입니다.

---

## 2. System Architecture

```
config/cafe_layout.yaml (도면, mm)
        │  generate.py
        ├─► worlds/cafe.world   ── pinky_mujoco bridge ──► /scan /odom /tf /camera /ground_truth
        ├─► maps/cafe.yaml/pgm  ── Nav2 map_server + AMCL
        ├─► config/poses.yaml   ── 서빙 정지·픽업·대기 좌표 ──► serve_tour (Nav2 목표)
        └─► docs/assets/layout.png (평면도 미리보기)
```

![평면도 (맵 좌표, 분홍 = 핑키+트레이 자리)](docs/assets/layout.png)

| 항목 | 값 | 근거 |
|---|---|---|
| 경기장 | 2400 × 1800 mm, 벽 높이 200 | 축구 경기장 그대로 사용 |
| 테이블 | 220³ 막힌 박스 × 6 (3줄 × 2열, 열 x 850 · 1650), 위·아래 줄은 벽에서 100 | 통로 2개, 각 (1800 − 3×220 − 2×100) / 2 = **470** |
| 의자 | 좌석 120×120×140 + 등받이 22×120×230 × 12, 테이블 옆 20 | 라이다 125 mm 위로 막힌 면 |
| 픽업존 / 대기 위치 | 350×400 (왼쪽 벽 가운데) / 330×300 (그 아래) | 바닥 표시만, 라이다에 안 보임 |
| 서빙 정지 | 트레이 중심 = 테이블 x, 트레이 옆 끝 ~ 테이블 면 60 mm. 가운데 줄(T5·T6)은 아래 통로에서 | 도면 "60" |
| 순환 동선 | 가운데 줄 오른쪽 의자 ~ 오른쪽 벽 세로 통로, 꺾는 점 x 2081 = 벽 쪽 회전 여유와 의자 쪽 통과 여유의 가운데 (각 74 mm, 패딩 제외) | 통로 안에서는 직진만 |
| 핑키 몸체 | 앞 42 · 뒤 −76 · 폭 154 mm (base_footprint 기준) | pinky_description 메시에서 잰 값 |
| 트레이 | 120×155 mm, 몸체 뒤 4 mm, 윗면 높이 120, 테두리 10 → 회전 지름 약 430 mm | 임시 크기. URDF에 붙여 MuJoCo·RViz에 보임, Nav2 footprint는 `generate`가 맞춤 |

**좌표계:** 맵 원점 = 경기장 안쪽 왼쪽 아래 모서리, x 오른쪽 · y 위쪽 (REP 103). 도면 mm ÷ 1000 = 맵 좌표(m).
로봇은 대기 위치에서 +x를 보고 시작하고, AMCL 초기 위치도 같은 곳 (`params/cafe_nav2_params.yaml`).
TF: `map → odom → base_footprint → base_link → …` (pinky_description 그대로).

**서빙 동선 (순환):** 테이블까지는 Nav2 최단 경로로 가고(항상 +x로 통로에 들어감), 서빙 뒤에는 회전·후진 없이 그대로 앞으로 가서 오른쪽 끝 세로 통로로 꺾은 뒤 **반대쪽 통로로 나옵니다** (`poses.yaml`의 `routes`, 모서리마다 목표를 하나씩 보내 정해진 곳에서만 돔). 470 mm 통로는 회전 지름 430 mm에 여유가 20 mm뿐이라 통로 안에서 돌지 않게 한 것이고, 후진하지 않으니 트레이에 가려지는 뒤쪽을 볼 필요도 없습니다.

**확인 필요 (실물 카페를 만든 뒤 실측으로 확정):** 테이블·의자 정확한 위치, 의자 등받이 위치(전개도는 좌석 바깥면에 접착, 시뮬 모델은 좌석 안쪽 22 mm 겹침), 픽업 위치(벽 ~ 트레이 20 mm로는 회전이 벽과 겹쳐 느림, TC-04), 대기 위치 자리, 트레이 방향.
`config/cafe_layout.yaml`만 고치고 다시 만들면 됩니다.

---

## 3. Environment & Dependencies

- Ubuntu 24.04 · ROS 2 Jazzy · MuJoCo 3.6 · Nav2 (apt) · Python: numpy, PyYAML, matplotlib
- `src/pinky_pro/`: 공식 [pinklab-art/pinky_pro](https://github.com/pinklab-art/pinky_pro) @ b1600c3 (git 서브모듈). 직접 수정하지 않는다.
- `src/pinky_serving_sim/`: 이 프로젝트 패키지 (월드·맵·Nav2 파라미터·launch·검증 스크립트)

---

## 4. Installation & Build

```bash
git clone --recurse-submodules <이 저장소 URL> pinky_serving_ws
cd pinky_serving_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to pinky_mujoco pinky_navigation pinky_serving_sim
source install/setup.bash
```

---

## 5. How to Run

### 5-1. Simulation
```bash
ros2 launch pinky_serving_sim cafe_sim.launch.py               # MuJoCo 창 + Nav2 + RViz
ros2 run pinky_serving_sim serve_tour                          # 테이블마다 픽업 → Tn → 순환 출구, 마지막 대기. 정지 오차 표
ros2 run pinky_serving_sim serve_tour --stops pickup serve_T2 waiting # 원하는 곳만 (서빙 뒤 순환 출구는 자동)
ros2 run pinky_serving_sim serve_tour --no-loop ...            # 순환 출구 없이
```

| launch 옵션 | 기본값 | 설명 |
|---|---|---|
| `nav` | `true` | Nav2 (AMCL + map_server, `maps/cafe.yaml`) |
| `rviz` / `viewer` / `camera` | `true` | RViz / MuJoCo 창 / 전방 카메라 |
| `tray` | `true` | 몸체 뒤 서빙 트레이 (`pinky_serving_sim/tray.py`, pinky_pro는 안 고침) |
| `spawn` | `waiting` | 시작 위치 (`config/poses.yaml` 이름, 항상 +x를 봄) |
| `use_gpu` | `false` | 하드웨어 OpenGL |

배치를 바꿀 때:
```bash
# config/cafe_layout.yaml 수정 후
ros2 run pinky_serving_sim generate     # world · map · poses · 평면도 다시 만들기
```

시연 사진 다시 찍기 (시뮬을 한 번 띄운 뒤, ROS 없이):
```bash
MUJOCO_GL=egl python3 scripts/render_scene.py              # docs/assets/cafe_mujoco.png, 로봇은 serve_T6
```

SLAM으로 지도를 직접 만들어 보려면 `nav:=false`로 띄우고
`ros2 launch pinky_navigation gz_map_building.launch.xml` (실물 절차 연습용).

### 5-2. Real robot
아직 없음. 실물 카페를 만든 뒤 SLAM 지도와 서빙 좌표를 다시 찍는다.

---

## 6. Troubleshooting & Key Issues

- 노드가 `wlp0s20f3: does not match an available interface` / `failed to create domain`으로 죽음
  → `~/cyclonedds.xml`이 없는 네트워크 장치 이름을 가리킴 (와이파이 이름이 `wlo1`로 바뀜).
  `~/cyclonedds.xml`을 `<NetworkInterface autodetermine="true"/>`로 고쳐 해결 (원본: `~/cyclonedds.xml.bak-20261216`).
  와이파이 없이 시뮬만 할 때는 터미널마다 `source scripts/sim_env.sh` (루프백 전용, 실물 로봇과는 통신 안 됨).
- 서빙 정지 방향 오차가 12–16° → Nav2 기본 `yaw_goal_tolerance` 0.25 rad(14°) 때문. 아직 조정 안 함 ([docs/vnv.md](docs/vnv.md)).

---

## 7. 더 자세한 문서
- [docs/README.md](docs/README.md): 문서 색인
- [docs/vnv.md](docs/vnv.md): 시험 기록
