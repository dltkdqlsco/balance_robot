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

# 2. 좌우 모터 ID 확인
left_motor_id = model.actuator("left_wheel_motor").id
right_motor_id = model.actuator("right_wheel_motor").id

# 3. 충돌 형상 ID 확인
floor_id = model.geom("floor").id
left_wheel_id = model.geom("left_wheel_c0").id
right_wheel_id = model.geom("right_wheel_c0").id

# 4. 모터 토크 설정
LEFT_TORQUE = 0.1
RIGHT_TORQUE = 0.1

# 접촉력 데이터를 저장할 배열
# 접촉력(Contact Force) 데이터를 구하는 이유는
# 바퀴와 지면 사이에 실제로 어떤 힘이 얼마나 작용하고 있는지 확인하기 위해서야.
contact_force = np.zeros(6)

last_print_time = -1.0


# 5. 접촉 정보 확인 함수
def inspect_contacts():

    left_normal = 0.0
    right_normal = 0.0

    left_friction = 0.0
    right_friction = 0.0

    print("Contact Count:", data.ncon)

    for i in range(data.ncon):

        # 접촉 정보 가져오기
        contact = data.contact[i]

        # 접촉한 두 Geom의 ID
        geom1_id = contact.geom1
        geom2_id = contact.geom2

        # Geom 이름 확인
        geom1_name = model.geom(geom1_id).name
        geom2_name = model.geom(geom2_id).name

        # 접촉력 계산 결과 가져오기
        mujoco.mj_contactForce(model, data, i, contact_force)

        # 수직항력
        normal_force = contact_force[0]

        # 접선 방향 마찰력
        # math.hypot는 여러 성분을 합쳐 벡터의 크기(길이)를 구하는 Python 수학 함수
        # 예를 들어, 2차원에서 벡터 (x, y)의 크기는 sqrt(x^2 + y^2)로 계산되는데, math.hypot(x, y)는 이 계산을 수행해 줌
        # sqrt를 안쓰고 hypot를 쓰는 이유는, hypot는 오버플로우나 언더플로우를 방지하면서 더 안정적으로 계산할 수 있기 때문이야.
        friction_force = math.hypot(contact_force[1], contact_force[2])

        print(f"Contact {i} | " f"{geom1_name} <-> {geom2_name}")

        print(f"  Normal Force   : " f"{normal_force:.3f} N")

        print(f"  Friction Force : " f"{friction_force:.3f} N")

        print(f"  Contact Distance: " f"{contact.dist:.6f} m")

        # 왼쪽 바퀴와 바닥의 접촉
        if {geom1_id, geom2_id} == {floor_id, left_wheel_id}:
            left_normal += normal_force
            left_friction += friction_force

        # 오른쪽 바퀴와 바닥의 접촉
        if {geom1_id, geom2_id} == {floor_id, right_wheel_id}:
            right_normal += normal_force
            right_friction += friction_force

    print("\n===== WHEEL CONTACT SUMMARY =====")

    print(f"Left Normal Force   : {left_normal:.3f} N")
    print(f"Right Normal Force  : {right_normal:.3f} N")

    print(f"Left Friction Sum   : {left_friction:.3f} N")
    print(f"Right Friction Sum  : {right_friction:.3f} N")

    print(f"Total Wheel Normal  : " f"{left_normal + right_normal:.3f} N")


# 6. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        step_start = time.perf_counter()

        # 7. 모터 토크 전달
        data.ctrl[left_motor_id] = LEFT_TORQUE
        data.ctrl[right_motor_id] = RIGHT_TORQUE

        # 8. 물리 시뮬레이션 계산
        mujoco.mj_step(model, data)

        # 9. 0.1초마다 접촉 정보 출력
        if data.time - last_print_time >= 0.1:

            # 현재 상태에 맞춰 접촉 정보 갱신
            mujoco.mj_forward(model, data)

            print(f"\n===== Time: {data.time:.3f}s =====")

            inspect_contacts()

            last_print_time = data.time

        # 10. GUI 업데이트
        viewer.sync()

        # 11. 실행 속도 조절
        elapsed = time.perf_counter() - step_start
        remaining = model.opt.timestep - elapsed

        if remaining > 0:
            time.sleep(remaining)
