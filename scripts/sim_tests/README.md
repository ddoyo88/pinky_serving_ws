# 시뮬 시나리오 도구 (자유 주행, 2026-12-24)

대시보드(`bash scripts/run.sh --start`, 시뮬)가 떠 있을 때 씁니다. 모두 `http://localhost:8080` API로만 움직입니다.

| 파일 | 하는 일 |
|---|---|
| `scen.py ready` | 두 로봇 serve_tour 가 픽업존에서 idle 이 될 때까지 기다림 |
| `scen.py single serving1 T1 T2 …` | 한 대가 테이블을 차례로 (도착하면 바로 음료 가져감) |
| `scen.py pair serving1 T2 serving2 T3 10` | 첫 로봇 출발, 10 s 뒤 두 번째 로봇 출발, 둘 다 돌아올 때까지 |
| `matrix.py serving1 serving2` | 6 × 6 × 먼저 나가는 로봇 2 = 72가지 `pair`, 결과 `matrix.jsonl` (이미 한 것은 건너뜀, 실패하면 시뮬 다시 띄움) |
| `restart.sh` | 시뮬 · Nav2 · serve_tour 다시 띄우고 준비될 때까지 |
| `force.sh` | 복구 시험: 서빙 1 → T2, 서빙 2 를 대시보드 규칙 무시하고 막힌 `serve_T3` 로 |
| `drive.py serving2 fwd x '>=' 0.36` · `turn -90` | 수동 조종 (실제 위치 보고 멈춤, serve_tour 꺼진 로봇만) |

`results/matrix_2026-12-24.jsonl` — 72가지 중 29가지 (서빙 1 먼저, T1–T5 줄), 28 성공 · 1 실패 (T2 → T5).
