# V&V 시험 기록

| TC ID | 시험 조건 | 통과 기준 | 실측 결과 | 판정 / 증빙 |
|---|---|---|---|---|
| TC-01 | MuJoCo 카페, Nav2 기본 파라미터 + 트레이 footprint · 목표 허용 5 cm. 대기 → 픽업 → T1 → T2 → T4 → T3 → 대기 (1회) | 6곳 모두 Nav2 SUCCEEDED | 6/6 도착, 위치 오차 24–50 mm, 방향 오차 12–16° | PASS (도달성만) · `serve_tour` 출력 아래 |
| TC-02 | TC-01과 같은 순서, 트레이를 URDF에 붙이고(120×155, 높이 120) 실측 몸체 치수로 footprint 갱신 | 6곳 모두 Nav2 SUCCEEDED | 6/6 도착, 위치 오차 16–72 mm, 방향 오차 3–15° | PASS (도달성만) · 아래 |
| TC-03 | 테이블 6개(3줄 × 2열, 열 x 900 · 1700), 순환 동선. 테이블마다 픽업 → Tn(최단 경로) → 출구(오른쪽 끝 x 2146에서 꺾어 반대 통로) | 모든 구간 SUCCEEDED | 서빙 도착 T1–T4 OK, 출구는 T1만 OK. T2 출구부터 오른쪽 끝에서 막혀 이후 연쇄 실패 | **FAIL** · 아래 |
| TC-04 | TC-03 수정: 열 x 850 · 1650, 꺾는 점 x 2081(벽·의자 여유 각 74 mm), 출구 경유점을 순차 목표로 | 모든 구간 SUCCEEDED | 순환 출구 5/5 OK (T1·T2·T3·T4·T6, 30–45 s). 실패는 픽업 2회 시간 초과와 그 뒤 T5 | **FAIL** (순환은 통과, 픽업 문제) · 아래 |
| TC-05 | 대시보드 오도메트리 캘리브레이션, MuJoCo 카페(대기 위치), 현재 값 27.0 / 96.1 mm. 직진 1 m 앞·뒤, 회전 720° 왼·오 각 1회, 실측 = `/ground_truth` | 시험 4개 자동 정지·측정, 같은 종류 추정값 차이 < 0.1% | 직진 odom 1000.9 / 1001.5 mm vs 실측 1000.2 / 1000.9 mm, 회전 720.04 / 720.34° vs 718.06 / 718.24°. r 26.981 ± 0.001 mm, sep 96.306 ± 0.010 mm | PASS · 아래 |
| TC-08 | 대시보드 실행 탭: 서빙 1·2 시뮬 시작 → Nav2 둘 다 시작(서빙 2 start_pose loop_west_hi) → 서빙 2 서빙 투어 `serve_T1`. 막힘 확인(같은 시뮬 두 번, Nav2 없이 투어, 시뮬 중 bringup), 대시보드 SIGTERM | 모두 대시보드에서 실행/정지, 막힘 3개 모두 거부, 대시보드 종료 시 자식 프로세스 0개 | 시뮬 2개 50 Hz, Nav2 2개 active, 서빙 2 serve_T1 OK 8.4 s · 61 mm, exit_T1 OK 42.6 s · 6 mm, 종료 코드 0 (서빙 1은 안 움직임). 막힘 3/3 거부. SIGTERM 5 s 안에 3개 프로세스 정지, 남은 프로세스 없음. 처음 서빙 2 Nav2 초기 yaw 가 3.142(시뮬은 0)였던 것 고침 | PASS |
| TC-07 | 2대: `cafe_sim_two`(서빙 1 domain 11 · waiting, 서빙 2 domain 12 · loop_west_hi) + 대시보드 1개. 동시에 서빙 1 직진 1 m, 서빙 2 회전 720°, 이어서 서빙 2만 정지 → 전체 정지 | 각 로봇이 자기 명령에만 움직임, 개별 정지는 그 로봇만, 전체 정지는 둘 다 | 서빙 1 직진 odom 1003.9 / 실측 1003.2 mm 동안 서빙 2는 제자리 회전 719.93 / 717.95°(위치 변화 4 mm). 서빙 2 정지 때 서빙 1 계속 주행, 전체 정지 뒤 둘 다 속도 0. 로봇별 bringup 명령에 ROS_DOMAIN_ID 포함 | PASS |
| TC-06 | 카메라 캘리브레이션 파이프라인: 알려진 카메라(fx 480, fy 482, cx 322, cy 178, k1 −0.12, k2 0.05)로 그린 8×6 · 25 mm 체커보드 8장을 폴더로 불러와 계산 | 8장 모두 코너 검출, RMS < 0.5 px, fx 오차 < 2% | 8/8 검출, RMS 0.061 px, fx 479.2 · fy 481.3 · cx 321.7 · cy 178.0, k1 −0.119 | PASS · `src/pinky_dashboard/test/` |

## TC-05 상세 (2026-12-16)

- 시뮬 odom은 MuJoCo 모델 자체 바퀴 치수(반지름 28.0 mm, 간격 97.1 mm)로 적분하므로 비율이 1에 가깝게 나오는 것이 정상. 회전에서 odom이 0.28% 더 크게 나오는 것은 제자리 회전 때 바퀴 미끄러짐.
- 정지 정밀도: 목표 대비 직진 +0.9 / +1.5 mm, 회전 +0.04 / +0.34° (램프 감속 + 1 s 안정화 뒤 측정).
- 직접 입력(직진 1005 mm, 회전 −2.5°)이 ground truth보다 우선 적용되는 것과 결과 저장(`calibration/pinky_calibration.yaml` + bringup 명령)도 확인.
- **실물에서 다시 해야 함**: 줄자 실측으로 직진·회전 각 2–3회. 이 시뮬 결과는 저장하지 않음.

## TC-04 상세 (2026-12-16)

| leg | result | time (s) | position error (mm) | heading error (°) |
|---|---|---|---|---|
| pickup | OK | 53.9 | 25 | 11.7 |
| serve_T1 | OK | 25.8 | 63 | 10.7 |
| exit_T1 | OK | 39.9 | 33 | 10.7 |
| pickup | OK | 69.9 | 19 | 24.4 |
| serve_T2 | OK | 30.4 | 54 | 14.7 |
| exit_T2 | OK | 29.7 | 26 | 13.5 |
| pickup | OK | 65.6 | 36 | 19.2 |
| serve_T3 | OK | 13.8 | 71 | 13.8 |
| exit_T3 | OK | 45.0 | 39 | 7.3 |
| pickup | OK | 75.4 | 52 | 28.9 |
| serve_T4 | OK | 31.9 | 51 | 15.2 |
| exit_T4 | OK | 32.0 | 35 | 4.8 |
| pickup | CANCELED | 90.1 | 76 | 66.6 |
| serve_T5 | FAILED | 26.2 | 864 | 63.4 |
| exit_T5 | CANCELED | 90.1 | 287 | 2.5 |
| pickup | CANCELED | 90.1 | 70 | 47.8 |
| serve_T6 | OK | 13.0 | 69 | 12.9 |
| exit_T6 | OK | 35.9 | 30 | 3.4 |
| waiting | OK | 12.4 | 28 | 7.9 |

- 순환 출구(오른쪽 끝에서 꺾어 반대 통로로)는 시도한 5번 모두 성공. TC-03의 오른쪽 끝 막힘은 해결.
- 픽업이 54–75 s로 느리고 2번은 90 s 제한에 걸림. 픽업 직후 T5 실패(864 mm)는 픽업을 못 마친 위치에서 출발해서임.
  원인 추정: 트레이 뒤 끝을 벽에서 20 mm(`wall_gap`)에 대야 해서, 서쪽에서 들어와 +x로 돌아서는 회전이 비용 지도상 벽과 겹침.
- 의자 등받이가 시뮬 모델에서는 좌석 안쪽으로 22 mm 겹쳐 있음(전개도는 바깥면에 접착). 실물 기준 의자 쪽 여유는 약 52 mm.

## TC-03 상세 (2026-12-16)

| leg | result | time (s) | position error (mm) | heading error (°) |
|---|---|---|---|---|
| pickup | OK | 59.0 | 37 | 17.8 |
| serve_T1 | OK | 10.8 | 51 | 14.5 |
| exit_T1 | OK | 30.3 | 40 | 2.3 |
| pickup | OK | 28.6 | 24 | 13.8 |
| serve_T2 | OK | 24.5 | 19 | 13.3 |
| exit_T2 | CANCELED (90 s 제한) | 90.0 | 1725 | 166.7 |
| pickup | CANCELED | 90.0 | 40 | 38.4 |
| serve_T3 | OK | 13.9 | 45 | 14.0 |
| exit_T3 | FAILED | 25.2 | 1076 | 166.6 |
| pickup | CANCELED | 90.1 | 934 | 19.6 |
| serve_T4 | OK | 77.8 | 45 | 18.9 |
| exit_T4 | CANCELED | 90.0 | 1807 | 171.4 |
| pickup | FAILED | 82.4 | 1766 | 9.6 |
| serve_T5 | CANCELED | 90.0 | 907 | 11.0 |
| exit_T5 | FAILED | 62.9 | 1500 | 163.1 |
| pickup / serve_T6 / exit_T6 / waiting | FAILED | ≤ 11 | — | — |

- 원인(추정): 오른쪽 끝 꺾는 점 x 2146에서 벽까지 254 mm, 회전 반경 215 + footprint 패딩 30 = 245 → 여유 9 mm. 컨트롤러가 `RegulatedPurePursuitController detected collision ahead!` / `Failed to make progress`를 반복.
- 같은 배치에서 두 열 사이(x 1300, 통로 가운데)는 회전 여유 68 mm (의자 모서리 기준) → 꺾는 점보다 넓음.
- 픽업이 59 s로 느림: 트레이 뒤 끝을 벽에서 20 mm에 대야 해서 픽업 자리에서 제자리 회전이 비용 지도상 벽과 겹침. 따로 볼 것.

## TC-02 상세 (2026-12-16)

| stop | result | time (s) | position error (mm) | heading error (°) |
|---|---|---|---|---|
| pickup | OK | 24.9 | 16 | 13.0 |
| serve_T1 | OK | 9.7 | 54 | 9.7 |
| serve_T2 | OK | 7.9 | 72 | 2.8 |
| serve_T4 | OK | 25.4 | 19 | 14.8 |
| serve_T3 | OK | 23.9 | 58 | 12.2 |
| waiting | OK | 16.5 | 33 | 5.2 |

- 트레이 TF `base_footprint → tray_link` = (−0.140, 0, 0.120) 확인. 트레이는 라이다(/scan)에 안 잡힘.
- 픽업 시간 34.2 → 24.9 s: footprint가 작아져(회전 Ø455 → Ø430) 벽 쪽 막힘이 줄어듦.
- 위치 오차 최대 72 mm(T2)로 5 cm 허용보다 큼: Nav2 goal checker는 AMCL 추정 기준이라 정답 위치와 차이가 남. 서빙 정밀도 SR 정할 때 같이 볼 것.

## TC-01 상세 (2026-12-15)

위치 오차는 시뮬레이터 정답 위치(`/ground_truth`) 기준.

| stop | result | time (s) | position error (mm) | heading error (°) |
|---|---|---|---|---|
| pickup | OK | 34.2 | 32 | 16.4 |
| serve_T1 | OK | 9.6 | 39 | 12.5 |
| serve_T2 | OK | 26.6 | 33 | 14.4 |
| serve_T4 | OK | 20.5 | 24 | 12.4 |
| serve_T3 | OK | 22.4 | 50 | 14.5 |
| waiting | OK | 17.0 | 35 | 15.5 |

- 가운데 통로 1160 mm에서 트레이 포함 footprint로 전 구간 경로가 나옴 → 배치는 주행 가능.
- 픽업은 벽 쪽으로 붙어야 해서 진행 막힘(`Failed to make progress`)과 복구 동작이 여러 번 나와 34 s 걸림.
- 방향 오차는 Nav2 기본 `yaw_goal_tolerance` 0.25 rad 안. 서빙 정밀도(SR)를 정한 뒤 조정할 것.
