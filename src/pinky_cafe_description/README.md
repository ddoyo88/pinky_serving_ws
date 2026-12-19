# pinky_cafe_description

카페 서빙 로봇용 Pinky Pro 로봇 모델(URDF/xacro)입니다.
Pinky Pro 본체와 카페 서빙용 액세서리를 담고 있습니다.

> 액세서리: **앞 범퍼 v1**(`bumper_enabled`)과 **뒤 컵 홀더 v1**(`cup_holder_enabled`, 아래 "컵 홀더 v1").
> 둘 다 기본으로 켜져 있어, 그대로 실행하면 카페 로봇 조립 상태가 나옵니다.
>
> 두 액세서리 모두 나사 없이 육각 기둥에 갈고리로 끼우는 **스냅훅 방식**입니다.
> 새 액세서리도 같은 방식으로 만들 수 있습니다. 아래 "스냅훅 장착 방식"을 참고하세요.

**이 폴더 하나만 있으면 됩니다.** 공식 `pinky_description`이나 다른 프로젝트 패키지를
설치하지 않아도 되고, 필요한 것은 ROS 2 Jazzy 기본 패키지뿐입니다
(`xacro`, `robot_state_publisher`, `joint_state_publisher(_gui)`, `rviz2`).

## 빠른 시작

```bash
# 1. 아무 워크스페이스의 src/ 에 이 폴더를 복사
cp -r pinky_cafe_description ~/ros2_ws/src/

# 2. 빌드
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pinky_cafe_description
source install/setup.bash

# 3. RViz에서 보기 (관절 슬라이더 포함, 범퍼 + 컵 홀더)
ros2 launch pinky_cafe_description view_robot.launch.py

# 컵까지 꽂힌 모습
ros2 launch pinky_cafe_description view_robot.launch.py show_cup:=true

# 액세서리 없는 공식 본체
ros2 launch pinky_cafe_description view_robot.launch.py bumper_enabled:=false cup_holder_enabled:=false
```

기본 패키지가 없으면 설치합니다:
`sudo apt install ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2`

## 실행 파일

| launch | 하는 일 | 인자 (기본값) |
|---|---|---|
| `view_robot.launch.py` | robot_state_publisher + 관절 슬라이더 GUI + RViz | `cam_tilt_deg` (8), `bumper_enabled` (true), `cup_holder_enabled` (true), `show_cup` (false) |
| `description.launch.py` | robot_state_publisher + joint_state_publisher (GUI 없음). 실제 로봇·다른 launch에 포함할 때 | `namespace` (""), `use_sim_time` (false), `cam_tilt_deg` (8), `bumper_enabled` (true), `cup_holder_enabled` (true), `show_cup` (false) |

`namespace:=robot1`이면 토픽은 `/robot1/...`, TF 프레임은 `robot1/base_link`처럼 앞에 붙고
관절 이름도 `robot1/l_wheel_joint`가 됩니다 (공식 패키지와 같은 규칙).

URDF만 필요하면:

```bash
xacro $(ros2 pkg prefix pinky_cafe_description)/share/pinky_cafe_description/urdf/robot.urdf.xacro \
      cam_tilt_deg:=8 > pinky.urdf
```

### xacro 인자

| 인자 | 기본값 | 설명 |
|---|---|---|
| `namespace` | `""` | 관절 이름 앞에 붙는 문자열. 직접 쓸 때는 끝에 `/`를 포함 (`robot1/`) |
| `cam_tilt_deg` | `8` | 앞 카메라가 아래로 숙인 각도(도). 실물이 약 8° 숙어 있음 |
| `screen_tilt_deg` | `-25` | 화면 기울기(도) |
| `bumper_enabled` | `true` | 앞 범퍼 v1 |
| `bumper_params_file` | `config/accessories/bumper_v1.yaml` | 범퍼 치수·질량·메시 설정 |
| `cup_holder_enabled` | `true` | 뒤 컵 홀더 + 볼캐스터 4개 |
| `show_cup` | `false` | 홀더에 꽂힌 PET 컵 표시 (보기 전용, 충돌·질량 없음) |
| `cup_holder_params_file` | `config/accessories/cup_holder_v1.yaml` | 컵 홀더 질량·관성·메시·캐스터 위치 (생성 파일) |

## 폴더 구조

```
pinky_cafe_description/
├── urdf/
│   ├── robot.urdf.xacro              # 최상위: 본체 + 액세서리 켜고 끄기
│   ├── pinky/                        # Pinky Pro 본체 (공식 모델 복사본)
│   │   ├── pinky.urdf.xacro
│   │   └── insert_inertia.urdf.xacro
│   └── accessories/
│       ├── bumper.urdf.xacro         # 범퍼 매크로 insert_bumper
│       └── cup_holder.urdf.xacro     # 컵 홀더 매크로 insert_cup_holder
├── config/accessories/
│   ├── bumper_v1.yaml                # 범퍼 치수·질량·관성·메시 경로
│   └── cup_holder_v1.yaml            # 컵 홀더 (build_cup_holder.py가 생성)
├── meshes/
│   ├── pinky/{visual,collision}/     # 공식 메시 (수정 없음)
│   └── accessories/{bumper,cup_holder}/  # 액세서리 메시 (컵 홀더·볼캐스터·컵)
├── cad/bumper/                       # 범퍼 제작 자료 (빌드·실행에는 안 쓰임)
│   ├── bumper_v1.yaml                # 범퍼 설계 치수 + 로봇 실측 기준 (장착부 치수 포함)
│   ├── bumper_v1.step                # CAD 편집용 정확한 B-rep (mm, base_link 기준)
│   ├── bumper_v1_print.stl           # 3D 프린팅용
│   └── export_step.py                # YAML → STEP 생성 스크립트 (CadQuery)
├── cad/cup_holder/                   # 컵 홀더 제작 자료
│   ├── cup_holder_v1.yaml            # 설계 치수 (원본)
│   ├── build_cup_holder.py           # YAML → STEP/STL/URDF 설정 생성 (CadQuery)
│   ├── cup_holder_v1.step            # 정확한 B-rep (mm, base_link 기준)
│   └── cup_holder_v1_print.stl       # 3D 프린팅용 (세워서 출력하는 자세)
├── cad/reference/                    # 사용 부품 원본 STEP (볼캐스터, PET 컵) + 실측값
├── launch/  rviz/
└── LICENSE  NOTICE
```

## 로봇 구성

- 본체: 차동구동 바퀴 2개(`l_wheel_joint`, `r_wheel_joint`), 캐스터, 램프, RPLiDAR C1,
  앞 카메라, 화면, 초음파·IR·IMU 프레임. 링크·관절·치수·질량은 공식 모델과 같습니다.
- 뒤 컵 홀더 `cup_holder_link` (기본 켜짐): `base_link`에 고정. 볼캐스터
  `cup_holder_caster_{0..3}_link`(충돌은 공 반지름 5 mm 구), 선택 `cup_link`(보기 전용).
- 앞 범퍼 `bumper_link` (기본 켜짐): `base_link`에 고정. 섀시 앞을 감싸는 U자,
  앞 기둥에 갈고리로 끼우는 스냅훅 방식. 폭 77 mm, PLA 약 16 g.

## 컵 홀더 v1 (뒤)

로봇 **뒤쪽**에 붙는 컵 홀더입니다. 범퍼와 같은 스냅훅으로 **뒤 육각 기둥** (−70.5, ±36)에
걸고, 바닥은 볼캐스터 4개가 받칩니다. 설계 원본은 `cad/cup_holder/cup_holder_v1.yaml`,
모든 치수는 `base_link` 기준 mm(지면 z = −28)이며 공식 메시에서 잰 값입니다.

| 항목 | 값 |
|---|---|
| 몸체 | x −152.3 ~ −66.6, 폭 96 (\|y\| ≤ 48, 바퀴 바깥 55 안쪽), z −16.5 ~ 65 (지면에서 11.5 ~ 93) |
| 컵 홈 | 컵 몸통 기울기(반각 6.418°)를 그대로 따른 원뿔, 반지름 여유 0.4. 깊이 74, 입구 Ø70.8 + 45° 모따기, 바닥 배수구 Ø6 |
| 컵 위치 | 축 x −113.4, 컵 바닥 z −9 (지면 19). 컵 높이 110 중 74가 홈 안 |
| 볼캐스터 | 4개, 2×2 대칭 (긴 축이 y 방향). 중심 (−91.5, ±24.05), (−136.75, ±24.05) |
| 캐스터 높이 | 캐스터 장착면(홈 천장) z −15 = 지면 −28 + 캐스터 높이 13 (STEP 값). 공 끝이 정확히 지면에 닿음 |
| 캐스터 자리 홈 | 볼캐스터 STEP의 플랜지 외곽 + 0.3 오프셋, 깊이 1.5 (플랜지 두께 2.7 중 1.2는 아래로 나옴) |
| 테이프 자리 | 캐스터 중심 Ø25, 깊이 1 (양면 테이프용) |
| 나사 구멍 | Ø2.0 (M2 나사를 출력물에 직접 체결. 세로 구멍은 출력 시 0.1 ~ 0.2 작아져 약 Ø1.8 ~ 1.9), 장착면에서 깊이 20. 단, 안쪽 4개는 컵 홈 바로 아래라 홈 바닥 1.5 mm 전에서 멈춤 (깊이 4.5) |
| 갈고리 | 범퍼 v1 갈고리를 x 방향으로 뒤집음 (두께 2, wrap 75°, 끝 반원, 높이 34.6 = z −14.8 ~ 19.8, 판과 위아래 0.2). 기둥 양쪽이 둥글게 감쌈: 로봇 쪽은 갈고리 원호, 홀더 쪽은 같은 두께 2의 원호 받침(기둥 원 r 2.45를 따라 −90° → 180°, 끝 반원, 홀더 면과 0.3 띄워 팔만 휨). 팔 아랫면은 평평하고, 앞쪽 캐스터의 테이프 원 자리만 파냄 |
| 힘 받는 곳 | 홀더 앞면이 세 판의 뒤 가장자리(x −74.5)와 뒤 가운데 부품 면에 닿음. 무게는 캐스터가 받음 |
| 질량 | PLA 채움 35 % 가정 약 159 g (+ 캐스터 4개, 개당 9 g 추정) |

피하는 곳(간섭 검사: 공식 메시 표면 표본 중 홀더 안쪽 0, 닿는 곳은 판 가장자리뿐):
- 로봇 자체 캐스터: 홀더 앞 아래 홈(`caster_notch`)으로 회전해도 1.9 mm 이상, 홀더 캐스터와는 5 mm 이상.
- 배터리(둥근 부품): 공식 메시상으로는 갈고리 끝과 최대 1.0 mm 겹칩니다(z 2 ~ 14). 실물에서
  갈고리가 들어가는 것을 사용자가 확인해(2026-12-18) 범퍼 갈고리를 그대로 씁니다.
- 뒤 가운데 부품(|y| ≤ 12.5): 판 가장자리와 같은 면(x −74.5)이라 홀더 앞면이 함께 닿습니다.
- 끼울 때 갈고리 팔이 약 1.3 mm 안쪽으로 휘며, 이때 |y| 30의 상자 모서리와 약 0.25 mm 거리.

**출력**: `cup_holder_v1_print.stl`을 세운 자세(컵 입구가 위) 그대로 출력합니다. 팔 틈 지붕은 45°입니다. 45°보다 눕는 곳은 캐스터 홈 천장(폭 28.0 브리지), 테이프 원
천장(Ø25 브리지), 나사 구멍 끝, 그리고 **갈고리·팔 아랫면**(바닥에서 1.7 mm, 한쪽 약 15 × 2 mm)입니다.
갈고리·팔 아랫면만 작은 서포트가 필요합니다 (슬라이서에서 "build plate only"
서포트로 충분). 브리지 천장이 처지면 캐스터 높이가 그만큼 달라지므로 출력 후 확인하세요.

**주의 (실물 확인 필요)**
- 지면 높이는 URDF 바퀴 반지름 28 mm 기준입니다. 실물 바퀴 보정(2026-11-23) 유효 반지름은
  27.67 mm라 실제 지면이 약 0.3 mm 높을 수 있고, 그만큼 캐스터가 로봇 뒤를 들어 올립니다.
  필요하면 `holder.ground_z`를 고치고 다시 생성하세요. 캐스터 높이 13 mm도 실측하세요.
- 테이프가 1 mm보다 두꺼우면 캐스터가 그만큼 내려옵니다.
- 컵 입구가 지면 약 129 mm로 LiDAR 높이(지면 약 125 mm)보다 높아, 뒤쪽 약 ±23° 범위의
  스캔을 컵이 가립니다. 위치 추정에 쓰면 해당 각도를 걸러야 합니다.
- 로봇 전체 길이가 약 191 mm가 됩니다.

다시 만들기 (YAML을 고친 뒤):

```bash
pip install cadquery pyyaml           # 별도 venv 권장
python3 cad/cup_holder/build_cup_holder.py   # STEP/STL/메시/config 모두 다시 생성
```

## 스냅훅 장착 방식 (새 액세서리 설계 기준)

범퍼는 나사 없이 로봇 **앞쪽 육각 기둥 두 개**에 갈고리를 걸어 고정합니다.
새 액세서리도 같은 기둥에 같은 갈고리를 쓰면 됩니다. 치수는 모두 `base_link` 기준 mm
(x 앞, y 왼쪽, z 위, 지면 z = −28)이며, 공식 메시에서 잰 값입니다.
**출력 전에 실물을 재세요** (판·기둥·3D 프린팅 모두 공차가 있음).

| 로봇 쪽 기준 | 값 |
|---|---|
| 앞 기둥 (육각, 맞변 4.0) | 중심 (16.5, ±36), 외접 반지름 2.30 |
| 아래 판 | z −19 ~ −15, 앞 가장자리 x 20.5, 옆 가장자리 \|y\| 40 |
| 중간 판 | z 20 ~ 23, 앞 가장자리 x 20.5 → 두 판 사이 간격 35 (z −15 ~ 20) |
| IR 센서 기판 | 아래 판 위, x 12.5 ~ 36.5, \|y\| ≤ 30 (갈고리가 휠 때 닿으면 안 됨) |
| 초음파 센서 | 원통 r 8.5, y ±11.5, z 9, 앞면 x 38.7 |
| 바퀴 안쪽 면 | \|y\| 40.55 (x −28 ~ 28) |

| 갈고리 쪽 설계 (v1, `cad/bumper/bumper_v1.yaml`의 `hooks`) | 값 |
|---|---|
| 기둥 감싸는 안쪽 원 | 외접원 r 2.30 + 여유 0.15 (실물 육각 방향을 몰라 원으로 감쌈) |
| 갈고리·팔·옆벽 두께 | 2.0 |
| 기둥 뒤 감싸는 각도 `wrap_deg` | 75° (80° 이상이면 끼울 때 IR 기판에 닿음) |
| 갈고리 높이 | 두 판 간격 35 − 0.4 = 34.6 (위아래 0.2씩 여유) |
| 갈고리 끝 | 완전한 반원 (r 1.0) |
| 힘 받는 곳 | 옆벽 꺾임부 뒷면(x 20.5)이 두 판 앞 가장자리에 닿음 |
| 휨 | 끼울 때 옆벽이 안쪽으로 최대 1.3 mm 휨 (PLA, 휘는 뿌리에 R2 필렛) |

끼우기: 로봇 정면에서 수평으로 뒤로 밀면 옆벽이 휘며 갈고리가 기둥을 넘어 걸립니다.
빼기: 바퀴 앞쪽(x 28 ~ 37)에서 양 옆벽을 안쪽으로 누른 채 앞으로 당깁니다.

새 액세서리를 만들 때는 `cad/bumper/bumper_v1.yaml`을 복사해 `hooks`·`side_walls`는
그대로 두고 앞쪽 형상을 바꾸는 것부터 시작하면 됩니다. `export_step.py`로 정확한 STEP을
만들 수 있습니다 (평면은 면 하나, 둥근 곳은 원호, 필렛은 접선 연결):

```bash
pip install cadquery pyyaml     # ROS Python과 섞이지 않게 별도 venv 권장
cd cad/bumper && python3 export_step.py bumper_v1.yaml   # -> bumper_v1.step
```

단, 이 스크립트는 범퍼 형상(앞판·옆벽·꺾임부·갈고리·초음파 구멍) 전용이므로 앞쪽 모양이
크게 다르면 `build()` 함수를 고쳐야 합니다. 갈고리 부분은 그대로 재사용할 수 있습니다.

## 액세서리 추가하기

예: 트레이(`tray`)를 추가한다면

1. `meshes/accessories/tray/`에 메시(`.stl`/`.dae`)를 넣습니다.
2. `config/accessories/tray.yaml`에 위치·질량 등 값을 적습니다.
   메시 경로는 `package://pinky_cafe_description/meshes/accessories/tray/...`로 씁니다.
3. `urdf/accessories/tray.urdf.xacro`에 매크로 `insert_tray`를 만듭니다.
   `bumper.urdf.xacro`를 본떠 링크 이름에는 namespace를 붙이지 않고, 관절 이름에만
   `${namespace}`를 붙입니다. 부모 링크는 보통 `base_link`입니다.
4. `urdf/robot.urdf.xacro`에 include, `tray_enabled` 인자, `xacro:if` 블록을 추가합니다.
5. 필요하면 launch 파일에 `tray_enabled` 인자를 추가합니다.
6. 확인: `colcon build` 후 `view_robot.launch.py`로 위치를 봅니다.

**주의**: 이 패키지 밖의 파일을 `$(find 다른패키지)`나 `package://다른패키지`로 참조하지
마세요. 그러면 이 폴더만으로 쓸 수 없게 됩니다.

## 공식 모델과 다른 점

- 모든 경로가 이 패키지를 가리킵니다 (`pinky_description` → `pinky_cafe_description`).
- **Gazebo 플러그인(`is_sim`)을 뺐습니다.** 공식 모델의 램프 플러그인이 외부 패키지
  `pinky_gz_sim`을 필요로 하기 때문입니다. Gazebo 시뮬레이션이 필요하면 공식 패키지를
  쓰거나, 플러그인 블록을 별도 xacro로 추가해야 합니다.
- 액세서리를 모두 끄면(`bumper_enabled:=false cup_holder_enabled:=false`) 공식 `robot.urdf.xacro`(`is_sim:=false`)와 경로 외에
  같은 URDF가 나옵니다. 범퍼를 켜면 Pinky Soccer 프로젝트의 범퍼 모델과 같습니다
  (2026-12-18, 펼친 URDF를 XML 단위로 비교해 확인).

## 출처·라이선스

Pinky Pro 본체 파일(`meshes/pinky`, `urdf/pinky`, `rviz`)은 PinkLAB의
[pinky_pro](https://github.com/pinklab-art/pinky_pro) (commit `014a09f`)에서 복사했으며
Apache License 2.0을 따릅니다. 복사한 파일과 수정 내용은 `NOTICE`에 있습니다.
이 폴더를 전달할 때 `LICENSE`와 `NOTICE`를 함께 전달하세요.

공식 모델이 바뀌면 `meshes/pinky`와 `urdf/pinky`를 다시 복사하고, 위 "공식 모델과 다른 점"의
수정을 다시 적용합니다.
