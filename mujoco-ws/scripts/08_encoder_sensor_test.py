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

# 2. 좌우 모터 ID 확인
left_motor_id = model.actuator("left_wheel_motor").id
right_motor_id = model.actuator("right_wheel_motor").id

# 3. 엔코더 센서 ID 확인
left_pos_id = model.sensor("left_encoder_pos").id
left_vel_id = model.sensor("left_encoder_vel").id

right_pos_id = model.sensor("right_encoder_pos").id
right_vel_id = model.sensor("right_encoder_vel").id

# 4. 센서 데이터 저장 위치 확인
left_pos_adr = model.sensor_adr[left_pos_id]
left_vel_adr = model.sensor_adr[left_vel_id]

right_pos_adr = model.sensor_adr[right_pos_id]
right_vel_adr = model.sensor_adr[right_vel_id]

# 5. 모터 토크 설정
LEFT_TORQUE = 0.1
RIGHT_TORQUE = 0.1

last_print_time = -1.0

# 6. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        step_start = time.perf_counter()

        # 7. 좌우 모터에 토크 전달
        data.ctrl[left_motor_id] = LEFT_TORQUE
        data.ctrl[right_motor_id] = RIGHT_TORQUE

        # 8. 물리 시뮬레이션 계산
        mujoco.mj_step(model, data)

        # 9. 엔코더 데이터 수집
        left_angle = data.sensordata[left_pos_adr]
        left_velocity = data.sensordata[left_vel_adr]

        right_angle = data.sensordata[right_pos_adr]
        right_velocity = data.sensordata[right_vel_adr]

        # 10. 센서 데이터 출력
        if data.time - last_print_time >= 0.5:

            print(f"\nTime: {data.time:.2f}s")

            print(
                f"LEFT  | "
                f"Angle: {left_angle:.3f} rad | "
                f"Velocity: {left_velocity:.3f} rad/s"
            )

            print(
                f"RIGHT | "
                f"Angle: {right_angle:.3f} rad | "
                f"Velocity: {right_velocity:.3f} rad/s"
            )

            last_print_time = data.time

        # 11. GUI 업데이트
        viewer.sync()

        # 12. 실행 속도 조절
        elapsed = time.perf_counter() - step_start
        remaining = model.opt.timestep - elapsed

        if remaining > 0:
            time.sleep(remaining)
