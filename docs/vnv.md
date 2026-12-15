# V&V 시험 기록

| TC ID | 시험 조건 | 통과 기준 | 실측 결과 | 판정 / 증빙 |
|---|---|---|---|---|
| TC-01 | MuJoCo 카페, Nav2 기본 파라미터 + 트레이 footprint · 목표 허용 5 cm. 대기 → 픽업 → T1 → T2 → T4 → T3 → 대기 (1회) | 6곳 모두 Nav2 SUCCEEDED | 6/6 도착, 위치 오차 24–50 mm, 방향 오차 12–16° | PASS (도달성만) · `serve_tour` 출력 아래 |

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
