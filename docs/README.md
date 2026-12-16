# 문서 색인 — 핑키로봇 서빙

가이드의 기록 체계(기획 → 설계 → 결정 기록 → 기술 검증 → V&V)에 맞춰 분류합니다.

| 분류 | 문서 | 상태 |
|---|---|---|
| 기획 (PRD · UR → SR) | (예정) `prd.md` | 아직 없음 |
| 설계 (배치 · 좌표계 · TF) | [../README.md §2](../README.md#2-system-architecture), `src/pinky_serving_sim/config/cafe_layout.yaml` | 시뮬 환경 완료 |
| 결정 기록 (ADR) | [decisions.md](decisions.md) | ADR-01 · ADR-02 (2대 = ROS_DOMAIN_ID 분리) |
| V&V 시험 기록 | [vnv.md](vnv.md) | TC-01 – TC-08 |
| 그림 | `assets/layout.png` (평면도), `assets/cafe_mujoco.png` (MuJoCo 장면, `scripts/render_scene.py`로 다시 찍음) | |
