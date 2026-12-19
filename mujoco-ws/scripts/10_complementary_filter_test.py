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

# 2. 물리 및 필터 파라미터 설정
WHEEL_RADIUS = 0.0725
ALPHA = 0.98
DT = model.opt.timestep

# 3. 좌우 모터 ID 확인
# mujoco를 실행시킬 때 모터 토크를 전달하기 위해 actuator ID를 확인해야 함
left_motor_id = model.actuator("left_wheel_motor").id
right_motor_id = model.actuator("right_wheel_motor").id


# 4. 센서 데이터 수집 함수
def read_sensor(name):

    sensor_id = model.sensor(name).id

    address = model.sensor_adr[sensor_id]
    dimension = model.sensor_dim[sensor_id]

    return data.sensordata[address : address + dimension].copy()


# 5. 상보 필터 클래스
class ComplementaryFilter:

    def __init__(self, alpha):

        self.alpha = alpha
        self.angle = None
        self.gyro_angle = None

    def update(self, accel, gyro, dt):

        ax, ay, az = accel

        # 가속도계 기반 각도 계산
        accel_angle = math.atan2(-ax, math.sqrt(ay**2 + az**2))

        # Y축 각속도
        gyro_rate = gyro[1]

        # 첫 번째 측정값으로 초기 각도 설정
        if self.angle is None:

            self.angle = accel_angle
            self.gyro_angle = accel_angle

            # 초기 각도가 다 같은 값인 이유?
            # 자이로스코프는 각속도를 측정하는 센서이기 때문에 처음 로봇이 얼마나 기울어져 있는지 알 수 없다
            # 따라서 처음에는 가속도계 기반 각도를 초기 각도로 설정하고, 이후에는 자이로스코프 데이터를 적분하여 각도를 추정한다
            return self.angle, accel_angle, self.gyro_angle

        # 자이로스코프 단독 각도 적분
        self.gyro_angle += gyro_rate * dt

        # 이전 필터 각도를 기반으로 현재 각도 예측
        predicted_angle = self.angle + gyro_rate * dt

        # 상보 필터 적용
        self.angle = self.alpha * predicted_angle + (1.0 - self.alpha) * accel_angle

        return self.angle, accel_angle, self.gyro_angle


# 6. 상보 필터 객체 생성
pitch_filter = ComplementaryFilter(ALPHA)


# 7. 상태 벡터 생성 함수
def get_state():

    # Encoder 데이터 수집
    left_angle = read_sensor("left_encoder_pos")[0]
    right_angle = read_sensor("right_encoder_pos")[0]

    left_velocity = read_sensor("left_encoder_vel")[0]
    right_velocity = read_sensor("right_encoder_vel")[0]

    # IMU 데이터 수집
    accel = read_sensor("imu_accel")
    gyro = read_sensor("imu_gyro")

    # 수평 위치 및 속도 추정
    position = WHEEL_RADIUS * (left_angle + right_angle) / 2.0

    velocity = WHEEL_RADIUS * (left_velocity + right_velocity) / 2.0

    # 상보 필터를 활용한 기울기 추정
    pitch, accel_angle, gyro_angle = pitch_filter.update(accel, gyro, DT)

    # 몸체 각속도
    pitch_rate = gyro[1]

    # 상태 벡터 생성
    state = np.array([position, velocity, pitch, pitch_rate])

    return state, accel_angle, gyro_angle


# 8. 테스트 토크 설정
LEFT_TORQUE = 0.1
RIGHT_TORQUE = 0.1

last_print_time = -1.0

# 9. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        step_start = time.perf_counter()

        # 모터 토크 전달
        data.ctrl[left_motor_id] = LEFT_TORQUE
        data.ctrl[right_motor_id] = RIGHT_TORQUE

        # 물리 시뮬레이션 계산
        mujoco.mj_step(model, data)

        # 상태 벡터 및 필터 데이터 수집
        state, accel_angle, gyro_angle = get_state()

        # 0.5초마다 결과 출력
        if data.time - last_print_time >= 0.5:

            print(f"\nTime: {data.time:.2f}s")

            print(f"Accel Angle    : " f"{math.degrees(accel_angle):.4f} deg")

            print(f"Gyro Angle     : " f"{math.degrees(gyro_angle):.4f} deg")

            print(f"Filtered Angle : " f"{math.degrees(state[2]):.4f} deg")

            print(f"Position       : {state[0]:.3f} m")
            print(f"Velocity       : {state[1]:.3f} m/s")
            print(f"Pitch Rate     : {state[3]:.3f} rad/s")

            print("State Vector:", state)

            last_print_time = data.time

        # GUI 업데이트
        viewer.sync()

        # 실행 속도 조절
        elapsed = time.perf_counter() - step_start
        remaining = DT - elapsed

        if remaining > 0:
            time.sleep(remaining)
