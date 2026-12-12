# MOMA

[MoMa·S20·M20 개발 현황과 로드맵](https://github.com/JEONSANGWOOk/share-s20-navigation/blob/main/docs/MOMA-S20-M20-DEVELOPMENT-2026-12-12-KO.md)

New SIM detections receive stable TRK IDs, observed trails and dynamic/static labels in 2D/3D. Known fixed map objects are excluded; lost tracks keep their last observed position for 30 seconds.

Automatic obstacle mode estimates motion from SIM world-position history, with dynamic/static/unknown scenarios and individual obstacle overrides. Real LiDAR classification and controller navigation are not changed.

Dynamic actors now support ordered waypoint lists. AMR actors follow existing map nodes and directed lane geometry, including curves; people follow coordinate waypoints. Both support ping-pong and cyclic motion, editable order and waypoint dwell.

MoMa development code — SEER AMR Control Studio v1.38 Workspace.

SIM 우회는 장애물 뒤의 가까운 안전 지점에서 기존 직선·곡선 경로에 복귀합니다. 화면 상단 **UI 배율**에서 자동 또는 65~115%를 선택할 수 있으며, 작은 화면의 제어 패널은 버튼 위에서도 마우스 휠로 스크롤할 수 있습니다.

[한국어 사용 설명](README_KO.md) · [최종 변경 사항](RELEASE_NOTES_KO.md) · [검증 기록](TEST_RESULTS.txt)

Windows: Python 3.10 이상(Tcl/Tk 포함)을 설치한 뒤 `run_windows.bat`을 실행하세요. 기본 앱의 의존성은 `requirements.txt`에 있으며 Pillow를 포함합니다. Linux에서는 Tcl/Tk 설치 후 `run_linux.sh`를 사용합니다.

2D/3D 지도와 경로 편집, SEER AMR SIM/실기 제어, 미션, FAIRINO FR5 공식 SDK 제어와 시각화, DualSense CFI-ZCT1G 수동 조종과 SIM 벽 충돌·장애물 우회를 제공합니다. [FR5 연결 / ROS 안내](docs/FR5_API_KO.md)를 참고하세요.

메인 주행 화면에서 SIM 장애물 피하기 / 정지 / 대기 후 진행 / 동적 대기·정적 우회를 선택하고 움직이는 사람·AMR 장애물을 배치할 수 있습니다. [장애물 정책과 동적 장애물 사용 방법](docs/SIM_OBSTACLES_KO.md).

새로 빌드한 EXE는 포함하지 않은 소스 배포입니다. FR5 실기 제어에는 제어기 버전에 맞는 공식 SDK가 별도로 필요합니다. 실제 AMR·로봇팔 하드웨어 호환성은 별도 검증이 필요합니다. 제조사 정밀 CAD와 ROS 연결은 포함하지 않습니다.

단위 테스트:

```powershell
python -m pip install -r requirements.txt -r web_control/requirements.txt
python -m unittest discover -s tests
```

D455 비전 테스트 환경 설치와 선택 의존성 안내는 [한국어 테스트 안내](README_KO.md#테스트)를 참고하세요.
