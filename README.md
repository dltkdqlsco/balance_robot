# 바퀴형 이족 로봇 균형 제어 프로젝트

바퀴형 이족 로봇의 CAD 모델을 바탕으로 MuJoCo에서 구동기, 센서, 상태 추정과 제어 루프를 검증하는 프로젝트입니다. GNU Octave와 Control 패키지는 LQR 제어기 계산에 사용합니다.

현재는 바퀴·서보 구동, IMU·엔코더 센서 확인, 상보 필터 기반 상태 추정과 제어 루프 구성까지 포함합니다. 지면에서 로봇이 스스로 균형을 잡는 LQR 폐루프 제어기는 아직 구현하지 않았습니다.

## 개발 환경

| 도구 | 버전 | 용도 |
| --- | --- | --- |
| Python | 3.11.7 | 시뮬레이션 및 제어 스크립트 실행 |
| MuJoCo | 4.1.0 | 로봇 물리 시뮬레이션과 뷰어 |
| NumPy | 2.2.6 | 센서·상태 벡터 수치 연산 |
| GNU Octave | 11.3.0 | 행렬 연산과 LQR 계산 |
| Octave Control Package | 4.3.0 | `lqr` 등 제어기 설계 함수 |

Python 3.11.7, Octave 11.3.0, Control 4.3.0은 현재 macOS에서 확인한 버전입니다. 기존 Windows 환경에는 Control 4.2.1이 설치되어 있었습니다. 해당 환경을 재현할 때는 4.2.1을 사용합니다. MuJoCo와 NumPy는 [`requirements.txt`](requirements.txt)에 고정한 설치 버전입니다.

의존성은 다음 파일로 관리합니다.

- [`.python-version`](.python-version): Python 인터프리터 버전 지정. pyenv 등에서 사용합니다.
- [`requirements.txt`](requirements.txt): pip로 설치할 Python 라이브러리와 버전 지정.
- 이 README: Python, Octave와 Control 패키지의 설치 및 실행 방법 안내.

Python과 Octave는 별도로 설치해야 합니다. `.python-version` 파일만으로 Python이 설치되지는 않습니다. 가상환경 도구인 `venv`는 Python 표준 라이브러리에 포함되어 있습니다.

## Python 환경 설치와 MuJoCo 실행

저장소를 clone한 뒤 저장소 루트에서 명령을 실행합니다. 먼저 Python 3.11.7을 설치합니다.

### macOS

```bash
python3.11 --version
python3.11 -m venv mujoco-ws/.venv
source mujoco-ws/.venv/bin/activate
python -m pip install -r requirements.txt
python mujoco-ws/scripts/02_inspect_model.py
```

`python3.11 --version`의 출력이 `Python 3.11.7`인지 확인합니다. 모델 정보가 정상적으로 출력되면 뷰어를 엽니다.

```bash
mjpython mujoco-ws/scripts/01_load_model.py
```

macOS에서는 수동으로 시뮬레이션을 진행하는 `launch_passive` 뷰어 실행에 MuJoCo가 제공하는 `mjpython`을 사용합니다. 이후 시험 스크립트도 활성화한 가상환경에서 다음과 같이 실행합니다.

```bash
mjpython mujoco-ws/scripts/12_control_loop_test.py
```

### Windows PowerShell

```powershell
py -3.11 -m venv mujoco-ws\.venv
$python = ".\mujoco-ws\.venv\Scripts\python.exe"
& $python --version
& $python -m pip install -r requirements.txt
& $python .\mujoco-ws\scripts\02_inspect_model.py
```

`py -3.11`은 설치된 Python 3.11을 선택하므로 출력이 `Python 3.11.7`인지 확인합니다. 모델 정보가 정상적으로 출력되면 같은 창에서 뷰어를 엽니다.

```powershell
& $python .\mujoco-ws\scripts\01_load_model.py
```

다른 시험을 실행할 때는 파일명을 바꿉니다.

```powershell
& $python .\mujoco-ws\scripts\12_control_loop_test.py
```

MuJoCo의 뷰어 등 하위 의존성은 pip가 자동으로 설치합니다.

## MuJoCo 시험 스크립트

스크립트는 [`mujoco-ws/scripts`](mujoco-ws/scripts/)에 있습니다. 실행한 뷰어를 닫은 뒤 다음 시험을 실행합니다.

| 스크립트 | 시험 내용 |
| --- | --- |
| `01_load_model.py` | 모델과 뷰어 실행 |
| `02_inspect_model.py` | 바디·관절 등 모델 정보 확인 |
| `03_left_wheel_test.py` | 왼쪽 바퀴에 토크 적용 |
| `04_dual_wheel_test.py` | 양쪽 바퀴에 각각 토크 적용 |
| `05_servo_position_test.py` | 좌우 서보에 목표 위치 지정 |
| `06_closed_loop_test.py` | 관절 폐루프 제어 시험 |
| `07_imu_sensor_test.py` | IMU 센서 확인 |
| `08_encoder_sensor_test.py` | 엔코더 센서 확인 |
| `09_state_vector_test.py` | 상태 벡터 구성 |
| `10_complementary_filter_test.py` | 상보 필터 시험 |
| `11_free_body_test.py` | 본체 고정을 해제한 모델 시험 |
| `11_2_contact_test.py` | 접촉 상태 확인 |
| `11_3_odometry_test.py` | 오도메트리 계산 |
| `11_4_complementary_filter_test.py` | 자유 본체의 상보 필터 시험 |
| `11_5_adaptive_filter_test.py` | 적응형 필터 시험 |
| `12_control_loop_test.py` | 물리 루프와 제어 루프 통합 |
| `12_motor_spec_test.py` | 모터 사양에 따른 토크 제한 시험 |

01~10번 스크립트는 본체를 고정한 `biped_stand.xml`을 사용하고, 11~12번 스크립트는 고정을 해제한 `biped_free.xml`을 사용합니다. 각 스크립트의 `MODEL_PATH`에서 실제 사용하는 모델을 확인할 수 있습니다.

## Octave와 Control 패키지 설치

[GNU Octave 공식 다운로드](https://octave.org/download)에서 11.3.0을 설치합니다. 설치 후 Octave 명령 창에서 버전과 Control 패키지를 확인합니다.

```octave
version
pkg list control
```

Control 패키지가 없으면 [공식 Control 패키지 페이지](https://gnu-octave.github.io/packages/control/)에서 `control-4.3.0.tar.gz`를 내려받습니다. Octave의 현재 폴더를 파일이 있는 위치로 옮긴 뒤 설치합니다.

```octave
pkg install control-4.3.0.tar.gz
pkg load control
pkg list control
which lqr
```

기존 Windows 환경을 재현할 때는 `control-4.2.1.tar.gz`를 내려받아 설치 명령의 파일명도 바꿉니다. 배포판에 Control 패키지가 이미 포함되어 있다면 설치된 버전을 먼저 확인합니다.

패키지 설치 방법은 [Octave 공식 문서](https://docs.octave.org/latest/Installing-and-Removing-Packages.html)를 참고합니다. 소스 패키지를 빌드하는 환경에는 Octave 개발 도구와 C/C++ 및 Fortran 컴파일러가 필요합니다.

## Octave에서 LQR 계산하기

설치가 끝나면 터미널에서 저장소 루트를 기준으로 실행합니다.

```bash
octave octave/test1.m
```

[계산 예제](octave/test1.m)는 `pkg load control`로 패키지를 불러온 뒤, 2상태 선형 시스템의 LQR 이득, 리카티 방정식의 해, 폐루프 극점을 출력합니다. 이 예제의 행렬은 로봇 모델과 연동되지 않습니다.

## 주요 파일 위치

- [CAD 조립체](cad/WheeledBipedalRobot_Assembly.step): 로봇 전체의 STEP 파일
- [MuJoCo 모델](mujoco-ws/models/wheeled_biped/): MJCF 모델과 STL 메시
- [MuJoCo 스크립트](mujoco-ws/scripts/): 구동기·센서·상태 추정·제어 루프 시험
- [Octave 예제](octave/test1.m): LQR 계산 예제
