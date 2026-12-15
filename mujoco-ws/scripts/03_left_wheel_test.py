import time
import mujoco
import mujoco.viewer
from pathlib import Path

# 1. 로봇 모델 경로 설정
MODEL_PATH = (
    Path(__file__).resolve().parent.parent
    / "models"
    / "wheeled_biped"
    / "biped_stand.xml"
)

# 2. 모델 및 시뮬레이션 데이터 생성
model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

# 3. 왼쪽 바퀴 모터 ID 확인
motor_id = model.actuator("left_wheel_motor").id

# 4. 왼쪽 바퀴 관절 ID 확인
joint_id = model.joint("left_wheel_joint").id

# 관절 각도와 각속도의 데이터 위치
qpos_id = model.jnt_qposadr[joint_id]
qvel_id = model.jnt_dofadr[joint_id]

print("Motor ID:", motor_id)
print("Joint ID:", joint_id)

# 5. 제어 토크 설정
TORQUE = 0.2

last_print_time = -1.0

# 6. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    # 7. 시뮬레이션 반복 실행
    while viewer.is_running():

        step_start = time.perf_counter()

        # 8. 왼쪽 바퀴 토크 전달
        data.ctrl[motor_id] = TORQUE

        # 9. 물리 시뮬레이션 계산
        mujoco.mj_step(model, data)

        # 10. 관절 상태 출력 (0.5초마다)
        if data.time - last_print_time >= 0.5:

            angle = data.qpos[qpos_id]
            velocity = data.qvel[qvel_id]

            print(
                f"Time: {data.time:.2f}s | "
                f"Angle: {angle:.3f} rad | "
                f"Velocity: {velocity:.3f} rad/s"
            )

            last_print_time = data.time

        # 11. GUI 화면 업데이트
        viewer.sync()

        # 12. 시뮬레이션 실행 속도 조절
        elapsed = time.perf_counter() - step_start

        remaining = model.opt.timestep - elapsed

        if remaining > 0:
            time.sleep(remaining)