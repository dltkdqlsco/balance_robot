# 바퀴형 이족 로봇 균형 제어 프로젝트

바퀴형 이족 로봇의 CAD 모델을 바탕으로 MuJoCo와 Gazebo에서 관절과 바퀴의 동작을 시험합니다. 현재는 개별 구동기 시험과 Octave의 LQR 계산 예제까지 포함합니다. 지면에서 로봇이 스스로 균형을 잡는 제어기는 아직 없습니다.

## MuJoCo로 모델 확인하기

Windows PowerShell에서 저장소 루트를 기준으로 실행합니다. Python 3.11과 MuJoCo 4.1.0을 기준으로 작성했습니다.

```powershell
py -3.11 -m venv mujoco-ws\.venv
$python = ".\mujoco-ws\.venv\Scripts\python.exe"
& $python -m pip install mujoco==4.1.0
& $python .\mujoco-ws\scripts\02_inspect_model.py
```

출력의 BODY 목록에 `base_link`와 `left_wheel` 등이 보이면 모델을 불러온 것입니다. 같은 창에서 다음 명령으로 뷰어를 엽니다.

```powershell
& $python .\mujoco-ws\scripts\01_load_model.py
```

뷰어를 닫은 뒤 위 명령의 파일명을 바꿔 각 시험을 실행할 수 있습니다. 모든 스크립트는 [동일한 MuJoCo 모델](mujoco-ws/models/wheeled_biped/biped_stand.xml)을 사용합니다.

| 스크립트 | 시험 내용 |
| --- | --- |
| `03_left_wheel_test.py` | 왼쪽 바퀴에 토크 적용 |
| `04_dual_wheel_test.py` | 양쪽 바퀴에 각각 토크 적용 |
| `05_servo_position_test.py` | 좌우 서보에 목표 위치 지정 |

## Gazebo에서 고정 시험과 지면 시험 실행하기

[Pixi 환경](gz-ws/pixi.toml)은 Windows 64비트와 Gazebo Sim 10을 대상으로 합니다. Pixi를 설치한 뒤 저장소 루트에서 실행합니다.

```powershell
cd gz-ws
pixi install --locked
$env:GZ_SIM_RESOURCE_PATH = "$PWD\models\wheeled_biped;$env:GZ_SIM_RESOURCE_PATH"
pixi run gz sim -r models/wheeled_biped/stand.sdf
```

`stand.sdf`는 본체를 고정합니다. Gazebo를 닫고 같은 창에서 아래 명령을 실행하면 고정을 해제한 상태로 시험합니다. 균형 제어기가 없어 로봇이 넘어질 수 있습니다.

```powershell
pixi run gz sim -r models/wheeled_biped/free.sdf
```

**알려진 문제** — 두 SDF 모두 `gz sdf -k` 검사에서 지면 링크의 `collision`과 `visual`이 같은 이름(`ground`)을 사용해 `Non-unique names` 오류가 발생합니다. Windows에서 플러그인과 폐루프 관절의 실제 동작은 아직 검증하지 않았습니다.

[Gazebo 모델 설명](gz-ws/models/wheeled_biped/README.ko.md)에서 제어 토픽, 좌표계, URDF와 SDF의 차이, 물성치의 근사 범위를 확인할 수 있습니다.

## Octave에서 LQR 계산하기

GNU Octave에 `control` 패키지가 설치되어 있으면 저장소 루트에서 다음 명령을 실행합니다.

```powershell
octave octave/test1.m
```

[계산 예제](octave/test1.m)는 2상태 선형 시스템의 LQR 이득, 리카티 방정식의 해, 폐루프 극점을 출력합니다. 이 예제의 행렬은 로봇 모델과 연동되지 않습니다.

## 모델 파일 위치

- [CAD 조립체](cad/WheeledBipedalRobot_Assembly.step) — 로봇 전체의 STEP 파일
- [MuJoCo 모델](mujoco-ws/models/wheeled_biped/) — MJCF와 STL 메시
- [Gazebo 모델](gz-ws/models/wheeled_biped/) — SDF, URDF와 STL 메시
