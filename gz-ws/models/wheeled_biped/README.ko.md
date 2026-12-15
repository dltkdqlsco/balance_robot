# Wheeled Biped · Windows
ZIP 전체를 풀고 stand.sdf가 있는 폴더에서 Gazebo가 설치된 PowerShell을 엽니다.
```powershell
$env:GZ_SIM_RESOURCE_PATH = "$PWD;$env:GZ_SIM_RESOURCE_PATH"
gz sdf -k stand.sdf
gz sim -r stand.sdf
```
본체 고정 시험 후 종료하고 지면 시험은 gz sim -r free.sdf 로 실행합니다. 균형 제어기가 없어 넘어질 수 있습니다.
Gazebo Jetty Windows에서 플러그인 및 폐루프 동작은 미검증입니다.
좌우 바퀴 속도(rad/s)는 /biped/left_wheel 및 /biped/right_wheel, 고관절 목표각(rad)은 /biped/left_hip 및 /biped/right_hip 에 gz.msgs.Double로 전달합니다.
biped.urdf는 4절 링크의 수동 링크와 종아리 사이를 개방한 트리이고 locked.urdf는 다리를 고정한 버전입니다. SDF에는 양쪽 폐루프 관절을 포함합니다.
+Y 왼쪽, +Z 위쪽. 휠 반경 72.5 mm, 윤거 246 mm. 추정 질량은 본체 1.15 kg, 한쪽당 구동 링크 45 g, 수동 링크 35 g, 종아리 190 g, 휠 105 g입니다. 축은 CAD에서 추정했고 관성, 충돌 형상, 모터와 제어기 설정은 근사치입니다. 본체 메시를 경량화했고 변환 중 삼각분할되지 않은 면 26개가 생략됐습니다.
