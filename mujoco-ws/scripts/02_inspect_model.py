import mujoco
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

# 2. Body 정보 확인
print("\n===== BODY =====")

for i in range(model.nbody):
    name = model.body(i).name
    print(f"ID: {i}, Name: {name}")

# 3. Joint 정보 확인
print("\n===== JOINT =====")

for i in range(model.njnt):
    name = model.joint(i).name
    print(f"ID: {i}, Name: {name}")

# 4. Actuator 정보 확인
print("\n===== ACTUATOR =====")

for i in range(model.nu):
    name = model.actuator(i).name
    print(f"ID: {i}, Name: {name}")

    print("  Control Range:", model.actuator_ctrlrange[i])
    print("  Control Limited:", model.actuator_ctrllimited[i])

# 5. Equality Constraint 확인
print("\n===== EQUALITY CONSTRAINT =====")

print("Constraint 개수:", model.neq)

for i in range(model.neq):
    print(f"ID: {i}, Name: {model.equality(i).name}")