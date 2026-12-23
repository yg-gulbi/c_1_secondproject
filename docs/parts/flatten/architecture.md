# 1차 코드에서 그대로 쓸 부분과 바꿀 부분

[요약](height-profile.html) · [산출 근거](calculations.md) · [시험 순서](verification.md) · 2026-12-22 · 변경 전 검토

검토한 버전은 1차 팀 설계 v3.0의 b9c0dd4와 [1차 기준 코드](https://github.com/yg-gulbi/Yarikkiri-Construction/tree/67647404b5345a5641904ed2902ada42e3e504a1) 6764740이다. 두 버전 사이에서 비교한 ws_cobot1/src, ws_dsr/src/rokey, backend, docker 중 변경 파일은 hmi_main.py 한 개다. 아래 위치는 1차 코드이며 제안은 2차 실험용이다.

## 1. 카메라 위치와 연결

| 후보 | 이점 | 먼저 확인할 제약 |
|---|---|---|
| 작업대 위에 고정 · 첫 비교에 추천 | 같은 관점에서 여러 쓸기를 비교하고, 팔이 빠진 뒤 별도 촬영 이동을 줄일 수 있다. | 트레이 끝과 벽, 적재대까지 관측 가능한지 확인한다. 한 화면에 모두 넣어 깊이 품질이 떨어지면 위쪽 인도만 먼저 본다. 거치대가 움직이면 기준점을 다시 측정한다. |
| 손목 장착 | 가려진 곳을 다른 각도에서 보거나 한 구역을 가까이 촬영할 수 있다. | 카메라와 공구 간 외부 보정, 촬영 시각의 손목 자세, 촬영 이동시간과 반복오차, 하중·케이블·벽 간섭을 검증한다. |

[카메라 launch](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_dsr/src/rg2/m0609_rg2_bringup/launch/bringup_camera.launch.py) 193–236행에는 색·깊이·정렬·점군·동기화 옵션이 있다. 이 launch는 로봇 제어기와 가상 환경 정리도 포함한다. 카메라만 관찰할 때는 드라이버만 분리해 사용하고 기존 제어기를 중복 기동하지 않는다. [브래킷 모델](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_dsr/src/rg2/m0609_rg2_bringup/urdf/realsense_bracket.urdf.xacro)은 D435 계열 예시다. [포설 launch](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_dsr/src/rokey/launch/block_place_hmi.launch.py) 110–116행은 bringup 옵션을 켜면 일반 bringup.launch.py를 사용한다.

- 초기 관측은 깊이 영상과 그 영상의 CameraInfo, 촬영 시각, 가능하면 색상 영상을 함께 저장한다. [RealSense ROS 공식 예시](https://github.com/realsenseai/realsense-ros)와 실제 네임스페이스를 대조한다. RGB와 깊이의 픽셀 위치를 사용하려면 두 스트림의 정렬을 확인한다.
- 고정식은 카메라에서 로봇 BASE로의 변환을 보정한다. 손목식은 촬영 시점의 BASE 기준 손목 변환과 손목 기준 카메라 변환을 합성한다. 보정에 쓰지 않은 기준점으로 오차를 확인한다. 깊이를 바로 TCP 높이로 넣지 않는다.

## 2. 공정별 연결 위치

| 위치 | 1차 동작 | 2차 변경 후보와 함께 확인할 사항 |
|---|---|---|
| [block_place_stock.py](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_dsr/src/rokey/rokey/block_place_stock.py) 67–84, 763–801, 871–915행 | 통합 작업 노드가 네 슬롯을 접촉 측정하고 집은 슬롯에서 한 장을 차감한다. | 상면과 빈 랙의 높이차로 수량을 추정하고 집기 전후 감소량을 대조한다. 물체가 기울거나 가려지면 접촉으로 확인한다. 별도 stock_probe만 바꾸면 통합 경로에는 반영되지 않는다. |
| [scraper_node.py](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_cobot1/src/paving_scraper/paving_scraper/scraper_node.py) 242–248, 425–432행, [flat_precise.py](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_cobot1/src/paving_scraper/paving_scraper/flat_precise.py) 249–327행 | 공구를 집고 X 656으로 접근한다. 정밀 모드에서 30점 측정, 계획 1회, 전체 쓸기, 30점 재측정을 수행한다. | 공구가 시야에 들어오기 전과 쓸기 후에 관찰한다. pass_done은 날을 올리기 전에 발생하므로 화면에서 가림 해제와 정지까지 확인한다. 접근 경로와 촬영 시점을 함께 검토한다. 고속 모드는 원래 이 측정이 없다. |
| [flat_plan.py](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_cobot1/src/paving_scraper/paving_scraper/flat_plan.py) 33–47, 349–365, 429–438, 514–596행 | 1차원 X 단면에서 쓸기 위치와 높이를 찾는다. 비용의 표준편차는 X 365~650 mm 안에서 계산한다. | 비전 지도를 폭 방향으로 분석하고 검증된 단면만 같은 X 30점으로 변환한다. 양 끝과 좌우 높이 차이는 따로 표시한다. 기존 날로 폭 방향의 한쪽만 선택해 깎을 수는 없다. |
| [tamp_flat.yaml](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_cobot1/src/paving_inspect/config/tamp_flat.yaml) 37–46, 82–96행 | 보도별 여섯 곳, 각 5회. 전후 접촉 높이와 힘을 남긴다. | 다짐 전후의 표면 침하 분포와 접촉 기록을 비교한다. 높이 변화만으로 재료 밀도나 추가 타격 횟수를 결정하지 않는다. |
| block_place_stock.py 1501–1526, 1593–1655행과 [hmi_link.py](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_dsr/src/rokey/rokey/hmi_link.py) 504–519행 | 2~3줄 기울여 놓기에서 앞줄 같은 열 접촉 X를 참조한다. 밀기 미접촉 로그가 있어도 CELL_DONE과 PLACED가 나갈 수 있다. | 그리퍼 이탈 후 3장 유무와 앞줄 끝선·회전·줄눈을 확인한다. 이상하면 다음 줄 좌표 자동 변경을 보류하고 작업자가 확인한다. 깊이로 분리되지 않는 동일 높이의 경계는 색상 영상이 있어야 추가 검토할 수 있다. |
| [roller_inspect.py](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_cobot1/src/paving_inspect/paving_inspect/roller_inspect.py) 13–22행과 [inspect.yaml](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_cobot1/src/paving_inspect/config/inspect.yaml) 33–59행 | 높이 중앙값, 평균 편차, 이웃 단차, 블록 내 양 끝 높이차를 평가한다. | 롤러 최종 판정은 유지하고 비전 위치·방향·누락을 별도 기록한다. 줄눈 배치값 0/1.41 mm를 합격 공차로 쓰지 않는다. |
| [db_logger.py](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/ws_cobot1/src/paving_hmi/paving_hmi/db_logger.py) 44–76, 153–163, 255–269, 301–324행과 [웹](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/backend/app/main.py) | SQLite에 runs, events, robot_samples, block_results, cycle_times 등을 저장하고 웹에서 읽는다. | 촬영 정보와 파일 위치, 칸·쓸기 번호를 연동한다. DONE에서 end_run이 update_blocks보다 앞선다. 마지막 상태에서 판정이 처음 도착할 때 누락될 수 있어 원본 검사와 DB 건수를 대조한다. |

## 3. 기록과 Docker 제안

팀 인터페이스의 /paving/flat_status, /paving/install_result, /paving/inspect_result와 원본 촬영 시각을 같은 회차로 묶는다. 기존 메시지에 공통 실행 ID가 모두 들어 있다고 가정하지 않는다.

- 기록기가 회차와 작업 요청의 대응표를 유지한다. 촬영마다 회차, 구역, 공정, 요청 ID, 쓸기 번호 또는 구역 내 칸 번호, 시도 번호, 전·후 구분, 센서 시각, 보정 버전, 가림·유효율, 원본 상대 경로를 남긴다. 힘·TCP·관절 자료가 없으면 결측으로 둔다.
- 예를 들어 양쪽 시공의 설치 13번은 lower의 cell_id 1, 화면 배열 인덱스 14다. 아래쪽만 시공하면 같은 위치가 설치 1번, 화면 인덱스 2다. 설치 번호만으로 사진과 판정을 연결하지 않는다.
- [기존 docker 폴더](https://github.com/yg-gulbi/Yarikkiri-Construction/blob/67647404b5345a5641904ed2902ada42e3e504a1/docker/README.md)는 서비스 설정 작성 전이다. 우선 호스트의 로봇·센서와 컨테이너의 기록 분석·조회 서비스를 분리하는 안을 검토한다. DB와 깊이 원본은 영속 볼륨에 두고 저장 주체를 하나로 유지한다. 기존 웹은 ROS 구독 의존성이 있어 조회 기능 분리나 런타임 구성이 필요하다. 가상 로봇 컨테이너 사용만으로 2차 서비스 배포를 입증할 수 없다.

## 4. 이어 깔기와 AI 학습

- **후속 시연**은 먼저 로봇이 직접 놓은 첫 줄 세 장을 읽고 두 번째 줄의 기준선 후보를 보여준다. 다음 단계에서 미리 다진 열린 구역에 기존 첫 줄을 두고 나머지 한 줄만 이어 까는 안을 검토한다. 기존 줄과 새 줄 양쪽의 단차를 함께 잰다.
- 임의 한 칸 보수는 1차의 전체 쓸기·다짐 경로, 4×3 작업 목록, 앞줄 참조 n−3, 아래쪽 마지막 칸의 받침 간섭 예외를 바꿔야 한다. 기존 블록이 있는 구역에 1차 전체 동작을 그대로 적용하지 않는다.
- **학습 후보**는 쓸기 한 번 전후의 높이 변화 예측이다. 입력은 직전 지도, 시작·끝 X, 날 Z, 속도와 방향이다. 정답은 직후 실측 지도다. 공구가 보이는 픽셀과 유효하지 않은 점은 손실 계산에서 제외한다. 먼저 현재 모델의 예측 오차를 측정한 뒤 잔차 학습을 비교한다. 같은 회차의 프레임이 학습과 평가에 섞이지 않도록 회차·초기 지형별로 분리한다. 121회차에 전후 지도는 한 쌍뿐이다.
