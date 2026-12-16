import time
import math
import mujoco
import mujoco.viewer
from pathlib import Path

# 1. 자유 운동 모델 불러오기
MODEL_PATH = (
    Path(__file__).resolve().parent.parent
    / "models"
    / "wheeled_biped"
    / "biped_free.xml"
)

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

# 2. 로봇 몸체 ID 확인
base_id = model.body("base_link").id

# 3. 좌우 모터 ID 확인
left_motor_id = model.actuator("left_wheel_motor").id
right_motor_id = model.actuator("right_wheel_motor").id


# 4. 센서 데이터 수집 함수
def read_sensor(name):

    sensor_id = model.sensor(name).id

    address = model.sensor_adr[sensor_id]
    dimension = model.sensor_dim[sensor_id]

    return data.sensordata[address : address + dimension].copy()


# 5. 물리 환경 정보 확인
print("===== PHYSICS =====")
print("Gravity:", model.opt.gravity)
print("Timestep:", model.opt.timestep)
print("Body Count:", model.nbody)
print("Joint Count:", model.njnt)
print("Actuator Count:", model.nu)
print("Sensor Count:", model.nsensor)
print("NQ:", model.nq)
print("NV:", model.nv)

# 초기 상태 계산
mujoco.mj_forward(model, data)

initial_position = data.xpos[base_id].copy()

print("Initial Position:", initial_position)

# 6. 모터 토크 설정
LEFT_TORQUE = 0.0
RIGHT_TORQUE = 0.0

last_print_time = -1.0

# 7. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        step_start = time.perf_counter()

        # 8. 바퀴 모터 토크 전달
        data.ctrl[left_motor_id] = LEFT_TORQUE
        data.ctrl[right_motor_id] = RIGHT_TORQUE

        # 9. 물리 시뮬레이션 계산
        mujoco.mj_step(model, data)

        # 현재 상태 기준 물리 및 센서 정보 갱신
        mujoco.mj_forward(model, data)

        # 10. 실제 몸체 위치 확인
        position = data.xpos[base_id].copy()

        # 초기 위치 대비 이동량
        displacement = position - initial_position

        # 11. 몸체 회전 행렬 확인
        rotation = data.xmat[base_id].reshape(3, 3)

        # 실제 몸체 Pitch 각도 계산
        pitch_true = math.atan2(
            -rotation[2, 0], math.hypot(rotation[0, 0], rotation[1, 0])
        )

        # 12. IMU 데이터 수집
        accel = read_sensor("imu_accel")
        gyro = read_sensor("imu_gyro")

        ax, ay, az = accel

        pitch_accel = math.atan2(-ax, math.sqrt(ay**2 + az**2))

        # 13. 결과 출력
        if data.time - last_print_time >= 0.1:

            print(f"\nTime: {data.time:.2f}s")

            print(
                f"Body Position: "
                f"X={position[0]:.3f}, "
                f"Y={position[1]:.3f}, "
                f"Z={position[2]:.3f} m"
            )

            print(f"Displacement X: " f"{displacement[0]:.3f} m")

            print(f"True Pitch: " f"{math.degrees(pitch_true):.3f} deg")

            print(f"Accel Pitch: " f"{math.degrees(pitch_accel):.3f} deg")

            print(f"Gyro Y: {gyro[1]:.3f} rad/s")

            print("Contact Count:", data.ncon)

            last_print_time = data.time

        # 14. GUI 업데이트
        viewer.sync()

        # 15. 실행 속도 조절
        elapsed = time.perf_counter() - step_start
        remaining = model.opt.timestep - elapsed

        if remaining > 0:
            time.sleep(remaining)
