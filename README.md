<p align="center">
  <img src="docs/images/hero.jpg" alt="해 질 녘 고속도로, 사고 차량 뒤에 선 세이프티 비콘과 다가오는 차량" width="100%">
</p>

<h1 align="center">BeaconSim</h1>

<p align="center">
  고속도로 2차 사고를 막는 세이프티 비콘 로봇을 위한 센서·교통 시뮬레이터
</p>

<p align="center">
  <a href="https://github.com/oosuiw/BeaconSim/releases/latest"><img src="https://img.shields.io/github/v/release/oosuiw/BeaconSim?label=release&color=2ea44f" alt="release"></a>
  <img src="https://img.shields.io/badge/status-stable-2ea44f" alt="status: stable">
  <img src="https://img.shields.io/badge/platform-Linux%20x86__64-555" alt="platform">
  <img src="https://img.shields.io/badge/ROS%202-Humble-22314E" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Godot-4.7-478CBF" alt="Godot 4.7">
  <img src="https://img.shields.io/badge/lidar-RGL%20(CUDA)-76B900" alt="RGL">
  <img src="https://img.shields.io/badge/license-all%20rights%20reserved-lightgrey" alt="license">
</p>

---

고속도로에서 사고가 나면 뒤따라오는 차가 사고 차량을 늦게 보고 추돌하는 2차 사고가 발생할 수 있습니다.
세이프티 비콘은 사고 차량 뒤에 서서 경광등과 서치라이트로 다가오는 차에 미리 알리는 로봇이고, BeaconSim은 그 로봇을 실차 없이 개발하고 시험하는 시뮬레이터입니다.

비콘에 달린 센서 일곱 가지가 보는 것을 **실제 드라이버와 같은 형식의 ROS 2 토픽**으로 내보내서, 실기에서 쓰는 인지·측위·제어 스택을 고치지 않고 그대로 붙일 수 있습니다.
도로와 교통, 날씨는 시드 하나로 매번 새로 만들어지고, 같은 시드를 주면 같은 장면이 다시 나옵니다.

<p align="center">
  <img src="docs/images/demo.webp" alt="밤 터널 구간에서 비콘이 센서타워를 펴고 주행하는 화면: 라이다 점군, 카메라 창, GNSS 상태" width="100%">
</p>

## 화면

<table>
  <tr>
    <td width="50%"><img src="docs/images/night.jpg" alt="밤, 서치라이트와 경광등"><br><sub>밤. 서치라이트(18 W COB, 6000 K, 90°×40°)와 적·청 경광등</sub></td>
    <td width="50%"><img src="docs/images/lidar.jpg" alt="라이다·레이더 표시"><br><sub>Pandar40P·Tele-15 점군과 ARS408 레이더 감지</sub></td>
  </tr>
  <tr>
    <td><img src="docs/images/rain.jpg" alt="비 오는 낮"><br><sub>비. 젖은 노면 반사, 라이다 근거리 허위점, 인지 거리 감소</sub></td>
    <td><img src="docs/images/fog.jpg" alt="안개 낀 황혼"><br><sub>안개 낀 황혼. 가시거리가 운전자 인지 거리의 상한이 됨</sub></td>
  </tr>
  <tr>
    <td><img src="docs/images/snow.jpg" alt="눈"><br><sub>눈</sub></td>
    <td><img src="docs/images/curve.jpg" alt="굽고 오르내리는 도로"><br><sub>곡선·고저차. 곡률, 최소 반경, 지형 기복을 조절</sub></td>
  </tr>
  <tr>
    <td colspan="2"><img src="docs/images/camera.jpg" alt="카메라 영상과 차선 정답"><br><sub>비콘 카메라 영상(왼쪽)과 차선 정답(오른쪽)</sub></td>
  </tr>
  <tr>
    <td colspan="2"><img src="docs/images/ui.jpg" alt="설정 사이드바와 상태 패널"><br><sub>설정 사이드바, 비콘·교통 상태 패널, 카메라 창</sub></td>
  </tr>
</table>

## 바로 실행

[릴리스](https://github.com/oosuiw/BeaconSim/releases/latest)에서 AppImage를 받습니다. Ubuntu 22.04, NVIDIA RTX GPU (드라이버 515 이상), Vulkan이 필요합니다.

```bash
chmod +x BeaconSim-*-x86_64.AppImage
./BeaconSim-*-x86_64.AppImage                                # 시뮬레이터 (처음 실행 때 비콘 CAD STL 선택)
./BeaconSim-*-x86_64.AppImage scenarios [YAML|폴더] [--ros]   # 회귀 시험
./BeaconSim-*-x86_64.AppImage export-map --seed 7 ~/maps/s7   # Autoware 맵 세트 (Lanelet2 + PCD)
./BeaconSim-*-x86_64.AppImage legacy                         # Vulkan이 안 되는 PC용 예전 화면
```

ROS 2 Humble이 깔려 있으면 토픽을 바로 내보내고 `/cmd_vel`을 받습니다. 끄려면 `BEACONSIM_NO_ROS=1`.
다른 PC에서 영상·점군을 받는다면 받는 쪽에서 한 번 `sudo tools/setup_ros_network.sh`를 실행하세요 ([이유](docs/DEVELOPMENT.md#수신-쪽-영상점군이-빠질-때-dds-버퍼)).

## 센서

라이다와 레이더는 [RGL](https://github.com/RobotecAI/RobotecGPULidar)로 GPU 광선 추적을 하고, 카메라는 Godot 4가 그린 화면에 렌즈 왜곡과 센서 처리를 입힙니다.
값은 데이터시트와 실기 bag 측정에서 가져왔고, 장착 위치는 비콘 CAD에서 잰 값을 TF와 함께 씁니다.

| 센서 | 토픽 형식 | 주기 | 무엇을 흉내 내나 |
|---|---|---|---|
| **Hesai Pandar40P** | nebula `PointXYZIRCAEDT` | 10 Hz | 40채널, 방위 0.2°, 0.3~200 m, 거리 잡음. 실기 bag 7개에서 잰 노면·도색·배리어 밝기 분포와 거리 감쇠, 개체마다 다른 밝기. 비·눈 근거리 허위점, 대기 감쇠 |
| **Livox Tele-15** | livox_ros_driver2 | 10 Hz | 실제 비반복 스캔 패턴(초당 24만 점), 최대 500 m |
| **Continental ARS408** | `RadarScan`, `RadarTracks` | 14 Hz | 원거리 ±4.5°·250 m, 근거리 ±30°·70 m 두 빔. 거리·방위 해상도와 잡음, 도플러 속도, 클러스터와 객체 |
| **Arducam B0495** | `Image` + `CameraInfo` | 10 Hz | 1920×1200, 실측 캘리브레이션(K, 왜곡 D). 자동 노출·화이트밸런스, 비네팅, 렌즈·움직임 번짐, 센서 잡음, YUYV 색 압축 |
| **u-blox ZED-F9P** | `NavSatFix` | 10 Hz | RTK FIX 1.5 cm → FLOAT 30 cm → SINGLE 1.5 m. 터널에서 끊기고 나와서 10~60초 재수렴. 다중경로 튐, 바이어스, 지연 |
| **IMU** | `Imu` | 100 Hz | 각속도·가속도 잡음과 바이어스 드리프트 |
| **휠 엔코더** | `Odometry`, `JointState` | 50 Hz | 좌우 모터 스키드 스티어, 미끄럼, 엔코더 카운트 |

센서마다 켜고 끌 수 있고, 시험 중 특정 구간에 고장(출력 없음)을 넣을 수 있습니다.

## 노이즈와 열화

실제 환경은 시뮬레이터보다 지저분합니다. 아래 항목은 사이드바에서 바로 바꾸거나, 맵·실행마다 범위 안에서 무작위로 뽑게 할 수 있습니다.

| 대상 | 조절 항목 |
|---|---|
| 라이다 | 거리 잡음, 센서·도로 개체차(노면 밝기 곡선, 도색 밝기 꼬리), 비·눈 허위점, 대기 감쇠 |
| 카메라 | 노출 목표·하한·상한(밤 밝기), 화이트밸런스 세기, 대비, 채도, 번짐, 비네팅, 잡음, JPEG 압축 |
| GNSS | 표준편차 배율, FIX 끊김 빈도, 다중경로 튐 빈도·크기, 고정 오프셋, 출력 지연 |
| 차선 | 마모 구간 비율과 유형(희미함·끊김·드문드문), 선마다 도색 밝기 편차, 중앙선이 흰색인 도로 |
| 노면 | 굴곡(ISO 8608 등급), 바퀴 자국 깊이, 보수 패치, 균열·실링 자국, 포장 이음매, 도로표지병, 콘크리트 포장 |

## 도로와 환경

**도로**는 실제 고속도로 설계 규칙으로 만듭니다.
직선 → 클로소이드 → 원곡선이 이어지는 평면선형, 설계속도별 최소 곡선반경, 종단 경사와 편경사, 갱문이 있는 터널, 갠트리, 가드레일·콘크리트 방호벽, 측구와 연석, 방음벽, 도로 밖 수풀까지 들어갑니다.
방향별 차로는 1~6개, 폭은 2.5~4.0 m이고, 곡률과 지형 기복도 정할 수 있습니다.
만든 도로는 Autoware가 바로 읽는 Lanelet2 맵과 PCD 점군 지도로 내보낼 수 있습니다 (MGRS 좌표).

**환경**은 낮·황혼·밤, 맑음·비·안개·눈과 그 강도를 고릅니다.
해 높이에 따라 빛의 색이 바뀌고, 밤에는 달빛, 도시 불빛, 가로등 종류(나트륨 2000 K, LED 3000 K·4500 K), 가로등이 있는 구간과 고장 난 가로등까지 정합니다.
비콘의 서치라이트와 경광등은 실제 제품 사양으로 노면과 차량을 비추고, 경광등 점멸 주기와 패턴도 바꿀 수 있습니다.

## 교통과 운전자

다가오는 차 20종(승용차, SUV, 트럭, 버스, 꺾이는 세미 트레일러)이 IDM 차량 추종 모델로 달립니다.

- **운전자 인지**: 비콘을 알아보는 거리는 60~250 m에서 시간대와 날씨에 따라 줄고, 안개 속 가시거리를 넘지 못합니다. 운전자 눈에서 비콘으로 광선을 쏴서, 앞의 대형차나 곡선부 지형, 터널 벽에 가리면 보지 못합니다.
- **반응**: 알아본 운전자는 차로를 바꾸거나 감속하고, 끝까지 못 보면 추돌합니다. 비율은 조절할 수 있습니다.
- **SCC(적응형 순항)**: 일부 차는 상용 SCC 범위에서 성능을 무작위로 받습니다. 차간 시간 1.0~2.2 s, 최대 감속 2.5~3.5 m/s² (일부 5.0), 레이더 인식 150~250 m, 새 대상 인식 지연 0.3~1.5 s. 상용차처럼 정지한 비콘은 무시하거나 저속에서만 반응하고, 비콘이 차선 쪽으로 붙으면 옆 차로 차가 앞차로 잘못 잡기도 합니다.
- **비콘 충돌**: 비콘이 차나 방호벽에 닿으면 멈추고, 차에 받히면 밀려나 파손됩니다.
- **차량 직접 투입**: 개발 모드에서 차종, 차로, 거리, 속도를 골라 차를 보내 SCC 감속 반응을 시험할 수 있습니다 (1대 또는 2대 나란히·앞뒤로).

## 개발, 시험, 회귀

| 모드 | 용도 |
|---|---|
| **개발** | 센서, TF, 상위 제어기를 붙여 디버깅. 조건을 바꾸면 바로 다시 시작 |
| **시험** | 조건 하나로 평가해 PASS/FAIL 리포트. 조건은 잠기고, 결과에는 랜덤 항목을 실제 값으로 고정한 `scenario.yaml`이 남아 그대로 재현 가능 |
| **회귀** | `scenarios/`의 YAML을 한 번에 실행. 실패가 하나라도 있으면 종료 코드 1 (CI용) |

기본 시나리오는 10종입니다: 개활지 기준선, 차선 마모, 터널 입구·내부·출구, 대형차 가림, 센서 고장, 밤+비, SCC 차량 앞 후진, 차량 없는 기능 검증.
지표는 추돌, 최소 TTC, 비콘 차로 최소 간격, 운전자 인지 거리, 차로 변경·감속 비율, 비콘 파손·이동 거리, GNSS FIX 비율과 재수렴 시간이고, 측위나 차선 검출 토픽을 연결하면 그 오차와 정밀도·재현율도 함께 냅니다.

## 정답 데이터

센서와 같은 순간의 정답을 같이 내보내서 인지 모델 학습과 평가에 바로 쓸 수 있습니다.

- 라이다 점마다 16종 라벨 (노면, 차선 흰색·황색, 가드레일, 방호벽, 차량, 트럭, 버스, 사고 차량, 보행자 …)
- 카메라 차선 라벨 영상 (가려진 곳 제외)
- 차선 3D 중심선 (종류, 점선 빈칸, 마모 상태 포함)과 주행 차량 3D 박스, 비콘 정답 위치

학습 데이터를 한꺼번에 만드는 도구도 있습니다. `tools/gen_lidar_lane_dataset.py`는 라이다 차선 데이터를, `tools/run_lane_collect.py`는 비콘을 차로 가운데로 몰면서 카메라 차선 데이터(TuSimple 형식)를 맵·날씨·시간대를 바꿔 가며 모읍니다.

## 비콘 로봇

비콘은 접이식 센서타워를 가진 로봇이고, 접힌 채 시작해서 `/beacon/deploy`로 폅니다.
주행은 상위 제어기가 `/cmd_vel`로 하고, 서치라이트와 경광등은 `/beacon/searchlight`, `/beacon/warning_light`로 켜고 끕니다.
로봇 CAD는 공개 저장소에 없습니다. 처음 실행할 때 STL을 고르면 그 모양으로 충돌과 센서 가림을 계산합니다.

## 주요 토픽

| 토픽 | 내용 |
|---|---|
| `/sensing/lidar/pandar/pointcloud_raw_ex` | Pandar40P |
| `/sensing/lidar/livox/points` | Tele-15 |
| `/sensing/radar/ars408/{clusters,scan,objects}` | ARS408 |
| `/sensing/camera/arducam/{image_raw,camera_info}` | 카메라 |
| `/sensing/gnss/fix` | GNSS (RTK 상태는 `status`로) |
| `/sensing/imu/imu_raw`, `/beacon/wheel_odom`, `/joint_states` | IMU, 휠 오도메트리, 바퀴·센서타워 관절 |
| `/ground_truth/{odom,objects,lanes}`, `.../pandar/labels`, `.../arducam/labels` | 정답 |
| `/sim/{scenario,traffic,events}` | 시나리오 정보, 교통, 이벤트(감속·차로 변경·추돌) |
| `/cmd_vel`, `/beacon/{deploy,searchlight,warning_light}` (받음) | 비콘 주행과 장치 명령 |

전체 목록과 메시지 형식은 [개발 문서](docs/DEVELOPMENT.md#토픽)에 있습니다.

## 소스에서 실행

```bash
git clone https://github.com/oosuiw/BeaconSim.git && cd BeaconSim
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -r requirements.txt
./run_godot.sh                    # 시뮬레이터
./run_sim.sh                      # 화면 없이 ROS 2 노드로만
```

RGL, Godot, Tele-15 스캔 패턴은 저장소에 없어서 따로 받아야 합니다. 받는 곳과 넣을 위치, 파일 구성, 세부 동작은 [개발 문서](docs/DEVELOPMENT.md)를 보세요.
실기 값을 기다리는 임시 값은 [TODO.md](TODO.md)에 모아 두었습니다.

## 라이선스

Copyright (c) 2026 BeaconSim authors. All rights reserved. 코드는 참고용으로 공개하며, 사용·수정·배포하려면 저작권자의 서면 허락이 필요합니다.
함께 쓰는 제3자 구성요소(RGL, Godot, Pretendard, Font Awesome, Python 패키지)는 각자의 라이선스를 따릅니다 ([THIRD_PARTY.md](packaging/THIRD_PARTY.md)).
