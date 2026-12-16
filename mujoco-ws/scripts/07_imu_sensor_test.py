import time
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

# 2. 센서 ID 확인
accel_id = model.sensor("imu_accel").id
gyro_id = model.sensor("imu_gyro").id

# 3. 센서 데이터 시작 위치 확인
accel_adr = model.sensor_adr[accel_id]
gyro_adr = model.sensor_adr[gyro_id]

# 4. 센서 데이터 개수 확인
accel_dim = model.sensor_dim[accel_id]
gyro_dim = model.sensor_dim[gyro_id]

print("Accelerometer ID:", accel_id)
print("Gyroscope ID:", gyro_id)

last_print_time = -1.0

# 5. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        step_start = time.perf_counter()

        # 6. 물리 시뮬레이션 계산
        mujoco.mj_step(model, data)

        # 7. 가속도계 데이터 수집
        accel = data.sensordata[accel_adr : accel_adr + accel_dim]

        # 8. 자이로스코프 데이터 수집
        gyro = data.sensordata[gyro_adr : gyro_adr + gyro_dim]

        # 9. 센서값 출력
        if data.time - last_print_time >= 0.5:

            print(f"\nTime: {data.time:.2f}s")

            print(
                f"ACCEL | "
                f"X: {accel[0]:7.3f} | "
                f"Y: {accel[1]:7.3f} | "
                f"Z: {accel[2]:7.3f} m/s^2"
            )

            print(
                f"GYRO  | "
                f"X: {gyro[0]:7.3f} | "
                f"Y: {gyro[1]:7.3f} | "
                f"Z: {gyro[2]:7.3f} rad/s"
            )

            last_print_time = data.time

        # 10. GUI 업데이트
        viewer.sync()

        # 11. 실행 속도 조절
        elapsed = time.perf_counter() - step_start
        remaining = model.opt.timestep - elapsed

        if remaining > 0:
            time.sleep(remaining)
