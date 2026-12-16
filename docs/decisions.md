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
