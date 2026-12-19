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
- pinky_mujoco 는 로봇 1대만 시뮬하므로 시뮬에서는 두 로봇이 각자 다른 카페에 있어 서로 안 보임.
  두 로봇이 길을 비켜야 하는 시험은 한 월드에 2대를 넣는 시뮬이 따로 필요함 (아직 없음).
