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

WHEEL_RADIUS = 0.0725
DT = model.opt.timestep

# 2. 모터 ID 확인
left_motor_id = model.actuator("left_wheel_motor").id
right_motor_id = model.actuator("right_wheel_motor").id

# 3. Body ID 확인
base_id = model.body("base_link").id
left_wheel_id = model.body("left_wheel").id
right_wheel_id = model.body("right_wheel").id

# 4. Geom ID 확인
floor_geom_id = model.geom("floor").id
left_geom_id = model.geom("left_wheel_c0").id
right_geom_id = model.geom("right_wheel_c0").id


# 5. 센서 데이터 수집 함수
def read_sensor(name):

    sensor_id = model.sensor(name).id
    address = model.sensor_adr[sensor_id]
    dimension = model.sensor_dim[sensor_id]

    return data.sensordata[address : address + dimension].copy()


# 6. Body 속도 측정 함수
def get_body_velocity(body_id):

    velocity = np.zeros(6)

    mujoco.mj_objectVelocity(
        model, data, mujoco.mjtObj.mjOBJ_XBODY, body_id, velocity, 0
    )

    return velocity[3:6]


# 7. 바퀴 중심의 평균 위치
def get_wheel_center():

    left_position = data.xpos[left_wheel_id]
    right_position = data.xpos[right_wheel_id]

    return (left_position + right_position) / 2.0


# 8. 바퀴 중심의 평균 속도
def get_wheel_velocity():

    left_velocity = get_body_velocity(left_wheel_id)
    right_velocity = get_body_velocity(right_wheel_id)

    return (left_velocity + right_velocity) / 2.0


# 9. 접촉점 미끄러짐 측정
def get_wheel_slip(geom_id):

    slip_values = []

    for i in range(data.ncon):

        contact = data.contact[i]

        if {contact.geom1, contact.geom2} != {floor_geom_id, geom_id}:
            continue

        # 실제 힘이 작용하는 접촉만 확인
        if contact.efc_address < 0:
            continue

        body_id = model.geom_bodyid[geom_id]

        jacp = np.zeros((3, model.nv))

        # 접촉점의 위치 자코비안 계산
        mujoco.mj_jac(model, data, jacp, None, contact.pos, body_id)

        # 접촉점의 월드 좌표계 기준 속도
        point_velocity = jacp @ data.qvel

        # 접촉면의 법선 벡터
        normal = contact.frame.reshape(3, 3)[0]

        # 법선 방향 속도를 제외한 접선 속도
        tangent_velocity = point_velocity - np.dot(point_velocity, normal) * normal

        slip_values.append(np.linalg.norm(tangent_velocity))

    if not slip_values:
        return None

    return max(slip_values)


# 10. 초기 상태 계산
mujoco.mj_forward(model, data)

initial_base_position = data.xpos[base_id].copy()
initial_wheel_center = get_wheel_center().copy()

initial_left_angle = read_sensor("left_encoder_pos")[0]
initial_right_angle = read_sensor("right_encoder_pos")[0]


# 11. 엔코더 기반 이동 추정
def get_odometry():

    left_angle = read_sensor("left_encoder_pos")[0] - initial_left_angle

    right_angle = read_sensor("right_encoder_pos")[0] - initial_right_angle

    left_velocity = read_sensor("left_encoder_vel")[0]
    right_velocity = read_sensor("right_encoder_vel")[0]

    position = WHEEL_RADIUS * (left_angle + right_angle) / 2.0

    velocity = WHEEL_RADIUS * (left_velocity + right_velocity) / 2.0

    return position, velocity


# 12. 테스트 토크 설정
LEFT_TORQUE = 0.1
RIGHT_TORQUE = 0.1

last_print_time = -1.0

# 13. MuJoCo GUI 실행
with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        step_start = time.perf_counter()

        # 모터 토크 전달
        data.ctrl[left_motor_id] = LEFT_TORQUE
        data.ctrl[right_motor_id] = RIGHT_TORQUE

        # 물리 연산
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)

        # 엔코더 기반 추정값
        encoder_pos, encoder_vel = get_odometry()

        # 실제 몸체 위치 및 속도
        base_pos = data.xpos[base_id][0] - initial_base_position[0]

        base_vel = get_body_velocity(base_id)[0]

        # 실제 바퀴 중심 위치 및 속도
        wheel_pos = get_wheel_center()[0] - initial_wheel_center[0]

        wheel_vel = get_wheel_velocity()[0]

        # 추정 오차 계산
        position_error = encoder_pos - wheel_pos
        velocity_error = encoder_vel - wheel_vel

        # 0.1초마다 출력
        if data.time - last_print_time >= 0.1:

            left_slip = get_wheel_slip(left_geom_id)
            right_slip = get_wheel_slip(right_geom_id)

            print(f"\n===== Time: {data.time:.3f}s =====")

            print("[POSITION]")
            print(f"Encoder Estimate : {encoder_pos:.4f} m")
            print(f"True Base        : {base_pos:.4f} m")
            print(f"True Wheel Center: {wheel_pos:.4f} m")
            print(f"Position Error   : {position_error:.4f} m")

            print("\n[VELOCITY]")
            print(f"Encoder Estimate : {encoder_vel:.4f} m/s")
            print(f"True Base        : {base_vel:.4f} m/s")
            print(f"True Wheel Center: {wheel_vel:.4f} m/s")
            print(f"Velocity Error   : {velocity_error:.4f} m/s")

            print("\n[WHEEL SLIP]")

            if left_slip is None:
                print("Left Slip  : No active contact")
            else:
                print(f"Left Slip  : {left_slip:.4f} m/s")

            if right_slip is None:
                print("Right Slip : No active contact")
            else:
                print(f"Right Slip : {right_slip:.4f} m/s")

            print("Contact Count:", data.ncon)

            last_print_time = data.time

        # GUI 업데이트
        viewer.sync()

        # 실행 속도 조절
        elapsed = time.perf_counter() - step_start
        remaining = DT - elapsed

        if remaining > 0:
            time.sleep(remaining)
