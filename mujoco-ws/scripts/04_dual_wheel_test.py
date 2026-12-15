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

# 3. 좌우 관절 ID 확인
left_joint_id = model.joint("left_wheel_joint").id
right_joint_id = model.joint("right_wheel_joint").id

# 4. 관절 각도 데이터 위치 확인
left_qpos_id = model.jnt_qposadr[left_joint_id]
right_qpos_id = model.jnt_qposadr[right_joint_id]

# 5. 관절 각속도 데이터 위치 확인
left_qvel_id = model.jnt_dofadr[left_joint_id]
right_qvel_id = model.jnt_dofadr[right_joint_id]

# 6. 좌우 모터 토크 설정
LEFT_TORQUE = -0.1
RIGHT_TORQUE = 0.1

last_print_time = -1.0

# 7. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        step_start = time.perf_counter()

        # 8. 좌우 모터에 토크 전달
        data.ctrl[left_motor_id] = LEFT_TORQUE
        data.ctrl[right_motor_id] = RIGHT_TORQUE

        # 9. 물리 시뮬레이션 계산
        mujoco.mj_step(model, data)

        # 10. 좌우 관절 상태 출력
        if data.time - last_print_time >= 0.5:

            left_angle = data.qpos[left_qpos_id]
            right_angle = data.qpos[right_qpos_id]

            left_velocity = data.qvel[left_qvel_id]
            right_velocity = data.qvel[right_qvel_id]

            print(f"\nTime: {data.time:.2f}s")

            print(
                f"LEFT  | "
                f"Torque: {LEFT_TORQUE:.2f} Nm | "
                f"Angle: {left_angle:.3f} rad | "
                f"Velocity: {left_velocity:.3f} rad/s"
            )

            print(
                f"RIGHT | "
                f"Torque: {RIGHT_TORQUE:.2f} Nm | "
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