# 문서 색인 — 핑키로봇 서빙

가이드의 기록 체계(기획 → 설계 → 결정 기록 → 기술 검증 → V&V)에 맞춰 분류합니다. (2026-12-25 갱신)

| 분류 | 문서 | 상태 |
|---|---|---|
| 기획 (PRD · UR → SR) | (예정) `prd.md` | 아직 없음 — 요구는 README §1 · §3과 V&V 표에 흩어져 있음 |
| 설계 (배치 · 좌표계 · TF) | [../README.md §2](../README.md#2-system-architecture), `src/pinky_serving_sim/config/cafe_layout.yaml` (원본, mm) | 레이아웃 l (자유 주행, 테이블 6 · 의자 12 · 픽업 2, 2026-12-26) |
| 실측 배치 | [cafe_build_plan.pdf](cafe_build_plan.pdf) — 1쪽 치수 도면, 2쪽 좌표 표 (테이블 · 의자 · 픽업존 · 트레이 자리 14곳) | `ros2 run pinky_serving_sim build_plan` |
| 가구 자르기 본 | [cut_templates.pdf](cut_templates.pdf) — 테이블 · 의자 면을 A4 1:1로 | `ros2 run pinky_serving_sim cut_templates` |
| 결정 기록 (ADR) | [decisions.md](decisions.md) | ADR-01 – ADR-06 |
| V&V 시험 기록 | [vnv.md](vnv.md) | TC-01 – TC-39 (최근 것이 위) |
| 그림 | `assets/layout.png` (평면도, generate), `assets/cafe_build_plan.png` (치수 도면, build_plan), `assets/cafe_mujoco.png` (MuJoCo 장면, `scripts/render_scene.py`) | 모두 레이아웃 l |
| 시뮬 시험 도구 | [../scripts/sim_tests/README.md](../scripts/sim_tests/README.md) — 한 대 · 두 대 시나리오, 72쌍 전체 조합 | |
