import time
import math
import numpy as np
import mujoco
import mujoco.viewer
from pathlib import Path

# 1. 로봇 모델 불러오기
MODEL_PATH = (
    Path(__file__).resolve().parent.parent
    / "models"
    / "wheeled_biped"
    / "biped_stand.xml"
)

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

# 2. 바퀴 반지름 설정 (임시값)
WHEEL_RADIUS = 0.0725

# 3. 좌우 모터 ID 확인
left_motor_id = model.actuator("left_wheel_motor").id
right_motor_id = model.actuator("right_wheel_motor").id


# 4. 센서 데이터 수집 함수
def read_sensor(name):

    sensor_id = model.sensor(name).id

    address = model.sensor_adr[sensor_id]
    dimension = model.sensor_dim[sensor_id]

    return data.sensordata[address : address + dimension].copy()


# 5. 상태 벡터 생성 함수
def get_state():

    # Encoder 데이터 수집
    left_angle = read_sensor("left_encoder_pos")[0]
    right_angle = read_sensor("right_encoder_pos")[0]

    left_velocity = read_sensor("left_encoder_vel")[0]
    right_velocity = read_sensor("right_encoder_vel")[0]

    # IMU 데이터 수집
    accel = read_sensor("imu_accel")
    gyro = read_sensor("imu_gyro")

    ax, ay, az = accel

    # 수평 위치 추정
    position = WHEEL_RADIUS * (left_angle + right_angle) / 2.0

    # 수평 속도 추정
    velocity = WHEEL_RADIUS * (left_velocity + right_velocity) / 2.0

    # 몸체 기울기 추정
    pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2))

    # 몸체 각속도
    pitch_rate = gyro[1]

    # 상태 벡터 생성
    state = np.array([position, velocity, pitch, pitch_rate])

    return state


# 6. 테스트 토크 설정
LEFT_TORQUE = 0.1
RIGHT_TORQUE = 0.1

# -1.0으로 초기화한 이유
# 뒤에 작성된 조건문이 data.time - last_print_time >= 0.5 이므로,
# 처음부터 데이터를 확인하기 위해 -1.0으로 초기화한 것이야.
last_print_time = -1.0

# 7. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        # 의미 : 현실 세계에서 측정한 시간
        # 사용 목적 : 실행 시간 측정, 실행 속도 조절
        step_start = time.perf_counter()

        # ===== mujoco 실행시키기 위한 핵심 코드 =====
        # 8. 모터 토크 전달
        data.ctrl[left_motor_id] = LEFT_TORQUE
        data.ctrl[right_motor_id] = RIGHT_TORQUE

        # 9. 물리 시뮬레이션 계산
        mujoco.mj_step(model, data)

        # 10. 상태 벡터 생성
        state = get_state()
        # ======================================

        # 11. 상태 벡터 출력
        # data.time : 시뮬레이션 시간
        # 사용 목적 : 일정 시간 간격으로 상태 벡터 출력
        if data.time - last_print_time >= 0.5:

            print(f"\nTime: {data.time:.2f}s")

            print(f"Position Estimate : {state[0]:.3f} m")
            print(f"Velocity Estimate : {state[1]:.3f} m/s")
            print(f"Pitch             : {state[2]:.3f} rad")
            print(f"Pitch Rate        : {state[3]:.3f} rad/s")

            print("State Vector:", state)

            last_print_time = data.time

        # 12. GUI 업데이트
        viewer.sync()

        # 13. 실행 속도 조절
        elapsed = time.perf_counter() - step_start
        remaining = model.opt.timestep - elapsed

        if remaining > 0:
            time.sleep(remaining)
