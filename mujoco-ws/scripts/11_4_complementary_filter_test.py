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
    / "biped_free.xml"
)

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

DT = model.opt.timestep
ALPHA = 0.98
GRAVITY = 9.81

# 2. Body 및 Actuator ID 확인
base_id = model.body("base_link").id

left_motor_id = model.actuator("left_wheel_motor").id
right_motor_id = model.actuator("right_wheel_motor").id


# 3. 센서 데이터 수집 함수
def read_sensor(name):

    sensor_id = model.sensor(name).id

    address = model.sensor_adr[sensor_id]
    dimension = model.sensor_dim[sensor_id]

    return data.sensordata[address : address + dimension].copy()


# 4. 물리 엔진의 실제 Pitch 계산
def get_true_pitch():

    rotation = data.xmat[base_id].reshape(3, 3)

    pitch = math.atan2(-rotation[2, 0], math.hypot(rotation[0, 0], rotation[1, 0]))

    return pitch


# 5. 상보 필터 클래스
class ComplementaryFilter:

    def __init__(self, alpha, initial_angle=0.0):

        self.alpha = alpha

        self.angle = initial_angle
        self.gyro_angle = initial_angle

    def update(self, accel, gyro, dt):

        ax, ay, az = accel

        # 가속도계 기반 기울기
        accel_angle = math.atan2(-ax, math.sqrt(ay**2 + az**2))

        # Y축 회전 각속도
        gyro_rate = gyro[1]

        # 자이로스코프 단독 적분
        self.gyro_angle += gyro_rate * dt

        # 이전 필터 각도에 자이로 변화량 반영
        predicted_angle = self.angle + gyro_rate * dt

        # 상보 필터 계산
        self.angle = self.alpha * predicted_angle + (1.0 - self.alpha) * accel_angle

        return (accel_angle, self.gyro_angle, self.angle)


# 6. 상보 필터 객체 생성
# XML의 초기 몸체 자세가 0도라는 조건 사용
complementary_filter = ComplementaryFilter(ALPHA, initial_angle=0.0)

# 7. 모터 토크 설정
LEFT_TORQUE = 0.0
RIGHT_TORQUE = 0.0

last_print_time = -1.0

mujoco.mj_forward(model, data)


# 8. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        step_start = time.perf_counter()

        # 모터 토크 전달
        data.ctrl[left_motor_id] = LEFT_TORQUE
        data.ctrl[right_motor_id] = RIGHT_TORQUE

        # 물리 연산
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)

        # 9. IMU 데이터 수집
        accel = read_sensor("imu_accel")
        gyro = read_sensor("imu_gyro")

        # 10. 실제 기울기
        true_pitch = get_true_pitch()

        # 11. 상보 필터 계산
        accel_pitch, gyro_pitch, filtered_pitch = complementary_filter.update(
            accel, gyro, DT
        )

        # 12. 가속도 벡터의 크기
        accel_norm = np.linalg.norm(accel)

        # 13. 각도 추정 오차 계산
        accel_error = accel_pitch - true_pitch
        gyro_error = gyro_pitch - true_pitch
        filter_error = filtered_pitch - true_pitch

        # 14. 결과 출력
        if data.time - last_print_time >= 0.1:

            print(f"\n===== Time: {data.time:.3f}s =====")

            print("[PITCH ANGLE]")

            print(f"True Pitch    : " f"{math.degrees(true_pitch):.3f} deg")

            print(f"Accel Pitch   : " f"{math.degrees(accel_pitch):.3f} deg")

            print(f"Gyro Pitch    : " f"{math.degrees(gyro_pitch):.3f} deg")

            print(f"Filtered Pitch: " f"{math.degrees(filtered_pitch):.3f} deg")

            print("\n[ERROR]")

            print(f"Accel Error   : " f"{math.degrees(accel_error):.3f} deg")

            print(f"Gyro Error    : " f"{math.degrees(gyro_error):.3f} deg")

            print(f"Filter Error  : " f"{math.degrees(filter_error):.3f} deg")

            print("\n[IMU DATA]")

            print(
                f"Acceleration : "
                f"X={accel[0]:.3f}, "
                f"Y={accel[1]:.3f}, "
                f"Z={accel[2]:.3f} m/s^2"
            )

            print(f"Accel Norm   : " f"{accel_norm:.3f} m/s^2")

            print(f"Gravity Diff : " f"{abs(accel_norm - GRAVITY):.3f} m/s^2")

            print(f"Gyro Y       : " f"{gyro[1]:.3f} rad/s")

            print("Contact Count:", data.ncon)

            last_print_time = data.time

        # 15. GUI 업데이트
        viewer.sync()

        # 16. 실행 속도 조절
        elapsed = time.perf_counter() - step_start
        remaining = DT - elapsed

        if remaining > 0:
            time.sleep(remaining)
