import time
import math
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

# 2. 서보모터 ID 확인
left_servo_id = model.actuator("left_hip_servo").id
right_servo_id = model.actuator("right_hip_servo").id

# 3. 측정할 관절 이름 설정
joint_names = [
    "left_hip",
    "left_knee",
    "left_follower",
    "right_hip",
    "right_knee",
    "right_follower"
]

# 4. 관절 각도 및 각속도 데이터 위치 저장
joint_addresses = {}

for name in joint_names:

    joint_id = model.joint(name).id

    joint_addresses[name] = {
        "qpos": model.jnt_qposadr[joint_id],
        "qvel": model.jnt_dofadr[joint_id]
    }

# 5. 폐루프 제약조건 확인
print("===== EQUALITY CONSTRAINT =====")

for i in range(model.neq):
    print(f"ID: {i}, Name: {model.equality(i).name}")

# 6. 출력 시간 초기화
last_print_time = -1.0

# 7. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        step_start = time.perf_counter()

        # 8. 시간에 따라 목표 각도 변경
        cycle_time = data.time % 8.0

        if cycle_time < 2.0:
            target = 0.0

        elif cycle_time < 4.0:
            target = 0.2

        elif cycle_time < 6.0:
            target = 0.0

        else:
            target = -0.2

        # 9. 서보모터에만 제어 명령 전달
        data.ctrl[left_servo_id] = target
        data.ctrl[right_servo_id] = target

        # 10. 물리 시뮬레이션 계산
        mujoco.mj_step(model, data)

        # 11. 모든 측정 대상 관절의 상태 출력
        if data.time - last_print_time >= 0.5:

            print(f"\nTime: {data.time:.2f}s")
            print(f"Target: {target:.3f} rad")

            for name, address in joint_addresses.items():

                angle = data.qpos[address["qpos"]]
                velocity = data.qvel[address["qvel"]]

                print(
                    f"{name:16s} | "
                    f"Angle: {angle:7.3f} rad | "
                    f"Degree: {math.degrees(angle):7.2f} deg | "
                    f"Velocity: {velocity:7.3f} rad/s"
                )

            last_print_time = data.time

        # 12. GUI 업데이트
        viewer.sync()

        # 13. 시뮬레이션 실행 속도 조절
        elapsed = time.perf_counter() - step_start
        remaining = model.opt.timestep - elapsed

        if remaining > 0:
            time.sleep(remaining)