import mujoco
import mujoco.viewer
from pathlib import Path

# commit test
# 1. 로봇 모델 파일 경로
MODEL_PATH = (
    Path(__file__).resolve().parent.parent
    / "models"
    / "wheeled_biped"
    / "biped_stand.xml"
)

# 2. 로봇 모델 불러오기
model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))

# 3. 시뮬레이션 데이터 생성
data = mujoco.MjData(model)

# 4. 모델 정보 출력
print("모델 로딩 성공")
print("Body 개수:", model.nbody)
print("Joint 개수:", model.njnt)
print("Actuator 개수:", model.nu)
print("Sensor 개수:", model.nsensor)
print("물리 연산 주기:", model.opt.timestep)

# 5. MuJoCo GUI 실행
mujoco.viewer.launch(model, data)