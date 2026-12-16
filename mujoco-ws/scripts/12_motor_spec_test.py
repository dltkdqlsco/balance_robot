import time
import math
import numpy as np
import mujoco
import mujoco.viewer
from pathlib import Path

from motor_limits import RATED_TORQUE, limit_motor_torque

# ==========================================
# 1. 로봇 모델 불러오기
# ==========================================

MODEL_PATH = (
    Path(__file__).resolve().parent.parent
    / "models"
    / "wheeled_biped"
    / "biped_free.xml"
)

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)


# ==========================================
# 2. 제어 파라미터 설정
# ==========================================

PHYSICS_DT = float(model.opt.timestep)

CONTROL_DT = 0.005

CONTROL_STEPS = round(CONTROL_DT / PHYSICS_DT)

if CONTROL_STEPS < 1 or not math.isclose(CONTROL_STEPS * PHYSICS_DT, CONTROL_DT):
    raise ValueError("Control period must be a multiple of physics timestep")

WHEEL_RADIUS = 0.0725

ALPHA = 0.98 ** (CONTROL_DT / 0.001)

GRAVITY = 9.81
ACCEL_THRESHOLD = 1.0

TORQUE_LIMIT = 2.0

TEST_DURATION = 1.0

# 테스트용 제어 입력
BALANCE_TORQUE = 6.0
YAW_TORQUE = 0.0


# ==========================================
# 3. Body 및 Actuator ID
# ==========================================

base_id = model.body("base_link").id

left_motor_id = model.actuator("left_wheel_motor").id

right_motor_id = model.actuator("right_wheel_motor").id

left_servo_id = model.actuator("left_hip_servo").id

right_servo_id = model.actuator("right_hip_servo").id


# ==========================================
# 4. 센서 데이터 수집
# ==========================================


def read_sensor(name):

    sensor_id = model.sensor(name).id

    address = model.sensor_adr[sensor_id]
    dimension = model.sensor_dim[sensor_id]

    return data.sensordata[address : address + dimension].copy()


# ==========================================
# 5. Adaptive Complementary Filter
# ==========================================


class ComplementaryFilter:

    def __init__(self, alpha, initial_angle=0.0):

        self.alpha = alpha
        self.angle = initial_angle
        self.effective_alpha = alpha

    def update(self, accel, gyro, dt):

        ax, ay, az = accel

        accel_angle = math.atan2(-ax, math.sqrt(ay**2 + az**2))

        accel_norm = np.linalg.norm(accel)

        gravity_diff = abs(accel_norm - GRAVITY)

        if gravity_diff <= ACCEL_THRESHOLD:

            self.effective_alpha = self.alpha

        else:

            self.effective_alpha = 1.0

        gyro_rate = gyro[1]

        predicted_angle = self.angle + gyro_rate * dt

        self.angle = (
            self.effective_alpha * predicted_angle
            + (1.0 - self.effective_alpha) * accel_angle
        )

        return self.angle


# 초기 몸체 자세는 XML 기준 0도
imu_filter = ComplementaryFilter(ALPHA, initial_angle=0.0)


# ==========================================
# 6. 초기 상태 계산
# ==========================================

mujoco.mj_forward(model, data)

initial_left_angle = read_sensor("left_encoder_pos")[0]

initial_right_angle = read_sensor("right_encoder_pos")[0]


# ==========================================
# 7. 상태 벡터 구성
# ==========================================


def get_state(dt):

    # 엔코더 데이터
    left_angle = read_sensor("left_encoder_pos")[0] - initial_left_angle

    right_angle = read_sensor("right_encoder_pos")[0] - initial_right_angle

    left_velocity = read_sensor("left_encoder_vel")[0]

    right_velocity = read_sensor("right_encoder_vel")[0]

    # 엔코더 기반 위치 추정
    position = WHEEL_RADIUS * (left_angle + right_angle) / 2.0

    # 엔코더 기반 속도 추정
    velocity = WHEEL_RADIUS * (left_velocity + right_velocity) / 2.0

    # IMU 데이터
    accel = read_sensor("imu_accel")
    gyro = read_sensor("imu_gyro")

    # 상보 필터 적용
    pitch = imu_filter.update(accel, gyro, dt)

    pitch_rate = gyro[1]

    # LQR 상태 벡터
    state = np.array([position, velocity, pitch, pitch_rate])

    return state


# ==========================================
# 8. Controller
# ==========================================


class Controller:

    def __init__(self):

        self.reference = np.zeros(4)

    def compute(self, state):

        # 목표 상태와 현재 상태의 차이
        error = state - self.reference

        # Phase 3에서 LQR 적용 예정
        # u_balance = -K @ error

        # 현재는 제어 구조 검증용 고정 입력
        u_balance = BALANCE_TORQUE
        u_yaw = YAW_TORQUE

        return u_balance, u_yaw


controller = Controller()


# ==========================================
# 9. 모터 출력 함수
# ==========================================


def set_motor_torque(u_balance, u_yaw):

    # 좌우 토크 분배
    left_torque = u_balance / 2.0 - u_yaw
    right_torque = u_balance / 2.0 + u_yaw

    # 모터 출력축 각속도 확인
    left_omega = read_sensor("left_encoder_vel")[0]
    right_omega = read_sensor("right_encoder_vel")[0]

    # 모터 사양 기반 토크 제한
    left_torque = limit_motor_torque(left_torque, left_omega)

    right_torque = limit_motor_torque(right_torque, right_omega)

    # 바퀴 모터 명령 전달
    data.ctrl[left_motor_id] = left_torque
    data.ctrl[right_motor_id] = right_torque

    # 다리 서보 위치 유지
    data.ctrl[left_servo_id] = 0.0
    data.ctrl[right_servo_id] = 0.0

    return left_torque, right_torque


# ==========================================
# 10. 실제 몸체 기울기 확인
# ==========================================


def get_true_pitch():

    rotation = data.xmat[base_id].reshape(3, 3)

    return math.atan2(-rotation[2, 0], math.hypot(rotation[0, 0], rotation[1, 0]))


# ==========================================
# 11. 실행 정보 출력
# ==========================================

print("===== CONTROL LOOP CONFIG =====")

print(f"Physics DT   : {PHYSICS_DT:.3f}s")
print(f"Control DT   : {CONTROL_DT:.3f}s")

print(f"Physics Hz   : {1 / PHYSICS_DT:.1f}")
print(f"Control Hz   : {1 / CONTROL_DT:.1f}")

print(f"Control Steps: {CONTROL_STEPS}")
print(f"Filter Alpha : {ALPHA:.6f}")

print(f"Torque Limit : {TORQUE_LIMIT:.1f} Nm")

print("================================")


# ==========================================
# 12. 제어 루프 실행
# ==========================================

physics_count = 0
control_count = 0

max_physics_steps = round(TEST_DURATION / PHYSICS_DT)

with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running() and physics_count < max_physics_steps:

        step_start = time.perf_counter()

        # ----------------------------------
        # Control Loop: 200Hz
        # ----------------------------------

        if physics_count % CONTROL_STEPS == 0:

            # 현재 상태 및 센서 데이터 갱신
            mujoco.mj_forward(model, data)

            # 첫 제어 시점에는 경과 시간이 0
            filter_dt = 0.0 if control_count == 0 else CONTROL_DT

            # 1. 센서 기반 상태 추정
            state = get_state(filter_dt)

            # 2. 제어 입력 계산
            u_balance, u_yaw = controller.compute(state)

            # 3. 모터 제어 명령 전달
            left_torque, right_torque = set_motor_torque(u_balance, u_yaw)

            control_count += 1

            # 0.1초마다 결과 출력
            if (control_count - 1) % 20 == 0:

                true_pitch = get_true_pitch()

                print(f"\n===== Time: " f"{data.time:.3f}s =====")

                print("[LOOP COUNT]")
                print(f"Physics: {physics_count}")
                print(f"Control: {control_count}")

                print("\n[STATE VECTOR]")
                print(f"p         : {state[0]:.4f} m")
                print(f"p_dot     : {state[1]:.4f} m/s")
                print(f"theta     : {state[2]:.4f} rad")
                print(f"theta_dot : {state[3]:.4f} rad/s")

                print("\n[PITCH]")
                print(f"True Pitch     : " f"{math.degrees(true_pitch):.3f} deg")
                print(f"Estimated Pitch: " f"{math.degrees(state[2]):.3f} deg")
                print(f"Effective Alpha: " f"{imu_filter.effective_alpha:.6f}")

                print("\n[CONTROL INPUT]")
                print(f"Balance: {u_balance:.3f} Nm")
                print(f"Yaw    : {u_yaw:.3f} Nm")

                print("\n[MOTOR OUTPUT]")
                print(f"Left Torque : {left_torque:.3f} Nm")
                print(f"Right Torque: {right_torque:.3f} Nm")

        # ----------------------------------
        # Physics Loop: 1000Hz
        # ----------------------------------

        mujoco.mj_step(model, data)

        physics_count += 1

        # GUI 갱신
        if physics_count % 20 == 0:
            viewer.sync()

        # 시뮬레이션 실행 속도 조절
        elapsed = time.perf_counter() - step_start

        remaining = PHYSICS_DT - elapsed

        if remaining > 0:

            time.sleep(remaining)


# ==========================================
# 13. 최종 실행 결과
# ==========================================

print("\n===== FINAL RESULT =====")

print(f"Simulation Time: {data.time:.3f}s")
print(f"Physics Count  : {physics_count}")
print(f"Control Count  : {control_count}")

if data.time > 0:

    print(f"Physics Rate   : " f"{physics_count / data.time:.1f} Hz")

    print(f"Control Rate   : " f"{control_count / data.time:.1f} Hz")

print("========================")
