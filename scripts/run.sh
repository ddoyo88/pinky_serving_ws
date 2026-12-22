#!/usr/bin/env bash
# bash scripts/run.sh          — 시뮬 대시보드 (도메인 47 · 48, 루프백 DDS) → http://localhost:8080 에서 '시뮬로 시작'
# bash scripts/run.sh --start  — 위 + 시뮬로 시작 버튼까지 자동으로 누름 (MuJoCo 2대 → Nav2 → 서빙 운영)
# bash scripts/run.sh --real   — 실물 모드 (로봇 2대, config/dds/cyclonedds_robots.xml) → '실물로 시작'
# 끄기: 이 터미널에서 Ctrl+C (대시보드가 켠 시뮬 · Nav2도 같이 꺼짐)
ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; cd "$ws"
[ -f install/setup.bash ] || { echo "먼저 빌드: bash scripts/setup.sh"; exit 1; }
mode=sim; start=0; label='시뮬로 시작'
for a in "$@"; do case "$a" in --real) mode=real; label='실물로 시작' ;; --start) start=1 ;; *) echo "모르는 옵션: $a"; exit 1 ;; esac; done
if [ "$mode" = sim ]; then source scripts/sim_env.sh; args=--sim
else source /opt/ros/jazzy/setup.bash; source install/setup.bash; args=; fi
if [ "$start" = 1 ]; then
  ( for _ in $(seq 60); do curl -s -m 2 localhost:8080/ >/dev/null && break; sleep 1; done
    curl -s -m 10 -X POST -H 'Content-Type: application/json' -d "{\"action\": \"start\", \"mode\": \"$mode\"}" \
         localhost:8080/api/startup >/dev/null && echo "[run] '$label'을 눌렀습니다 — 실행 탭에서 단계 확인" ) &
fi
echo "[run] 브라우저: http://localhost:8080  ($mode 모드, 끄기 Ctrl+C)"
exec ros2 run pinky_dashboard dashboard $args
