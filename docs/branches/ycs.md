# ycs · 다짐, 품질 검사, 부분 보수

2026-12-23 · 기준 커밋 2차 main `9645c6b` · 가져온 코드 [1차 `6764740`](https://github.com/yg-gulbi/Yarikkiri-Construction/tree/67647404b5345a5641904ed2902ada42e3e504a1) · 담당 공정 04, 06, 07

## 가져온 코드

| 1차 위치 | 현재 위치 | 용도 |
| --- | --- | --- |
| `ws_cobot1/src/paving_inspect` | `ws_cobot2/src/paving_inspect` | 다짐, 롤러·손끝 단차 측정, 판정, HMI 메시지 |
| `ws_cobot1/src/paving_common` | `ws_cobot2/src/paving_common` | 위 패키지가 쓰는 로봇 제어와 좌표 계산 |

## 1차와 달라진 점

| 파일 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `paving_inspect/test/test_tamp_flat.py` | 두드리기 중단 힘 60 N 기대 | 80 N 기대 | 1차 `94d0318`에서 설정만 80 N으로 바뀌어 시험이 실패함 |
| `paving_inspect/TAMP_FLAT.md` | 60 N | 80 N | 설정값과 문서 일치 |
| 실행 안내의 경로 | `ws_cobot1` | `ws_cobot2` | 2차 폴더 구조 |

## TCP 280 → 228 mm 변환

기준은 `jhk` 브랜치의 `docs/parts/system/tcp-228.md`입니다. 모두 계산값이며 실물에서 확인하지 않았습니다.

| 파일 · 키 | 1차 (280) | 현재 (228) |
| --- | --- | --- |
| `inspect.yaml` `judge.target_z` | -11.55 | 40.45 |
| `inspect.yaml` `calibrate.start_z` | 20.0 | 72.0 |
| `inspect.yaml` `calibrate.limit_z`, `floor_limit_z` | -50.0 | 2.0 |
| `inspect.yaml` `measure.to_finger_mm` | 38.5 | -13.5 |
| `roller_test.yaml` `roller.wheel_from_tcp` | 35.3 | 87.3 |
| `tamp_flat.yaml` `tamper.plate_offset_mm` | 31.2 | 83.2 |
| `tamp_flat.yaml` `tamper.rack_pose` XYZ | 288.17, -214.71, -10.73 | 289.03, -214.61, 41.26 |
| 세 파일 `workspace.z_range` 하한 | -55 | -3 |

- 바퀴 바닥과 판 바닥 기준 높이(`path`, `top`, `bed_z`, `travel_z`), 힘, 속도, 높이 차이는 그대로입니다.
- 거치대 자세는 공구가 0.95° 기울어 있어 X·Y도 바뀝니다. 플랜지 위치는 1차와 같습니다.
- `tcp_check.py`: 움직이기 전에 플랜지와 TCP의 거리를 읽어 228 mm와 0.5 mm 넘게 다르면 멈춥니다. 1차와 이름(`GripperDA_v1`)이 같아 이름만으로는 구분되지 않기 때문입니다.
- 보정 파일에 TCP 길이를 함께 저장합니다. 길이가 없거나 다른 파일(1차 파일)은 쓰지 않습니다.

> **실물 확인 전**　첫 실행 전에 펜던트의 TCP Z 228 mm, 플랜지에서 손끝까지 길이(기록이 241.5와 233.5로 다름), 거치대와 롤러 받침 자세를 확인해야 합니다. 손끝 길이가 바뀌면 `target_z`와 `to_finger_mm`도 다시 정합니다.

**통합할 때 맞출 것**: `CHAN` 브랜치 HMI의 `protocol.py`(`TAMP_PLATE_OFFSET` 31.2, `TAMP_RACK`), `real3d.py`(`top` -11.55), `insp_view.py`·`real3d.py`(`to_finger` 기본값 38.5)는 280 기준입니다.

## 추가한 기능

| 기능 | 파일 | 상태 |
| --- | --- | --- |
| 06-3 보수 대상 판정 | `repair_judge.py`, `repair_replay.py`, `config/repair_judge.yaml` | 계산만 구현. 노드·HMI 미연결. [설명과 검증](../parts/inspect/repair-judge.md) |
| 06-3 깊이 단차용 판정 | `depth_judge.py` | `depth_step`에 연결. 실물 자료 재계산으로 확인. 반복 재측정과 HMI 미연결. [설명](../parts/inspect/repair-judge.md) |
| 06-1 깊이 영상 단차 측정 | `depth_step.py`, `depth_step_node.py`, `pattern_cells.py`, `config/depth_step.yaml` | 실물: 이동, 촬영, 큰 높이 변화(14.5 mm) 확인. 패턴 1과 솟은 블록 판정은 실물 확인. 2 mm 근처 정확도는 실측과 비교 전. 롤러 없이 이것만으로 검사하기로 결정(12-24). HMI 미연결. [설명과 검증](../parts/inspect/depth-step.md) |
| 07-2 블록 회수 시험 | `repair_lift.py`, `repair_place.py`, `repair_lift_node.py`, `rg2.py`, `config/repair_lift.yaml` | 잡아서 20 mm 들었다가 제자리에 놓기. 실물 로봇으로 가로 3장(10~12번)을 들었다 놓기 1회, 도로에 내려놓기(`to_road`) 1회 성공(12-24). 세로는 실물 확인 전. [설명과 검증](../parts/inspect/repair-lift.md) |
| 07-2 스크래퍼 각도와 경로 | `repair_scrap.py`, `gravel.py`, `config/repair_scrap.yaml` 의 `calc` | 계산만 구현. 로봇을 움직이지 않음. 실물 빈자리 영상 1개로 계산해 봄(줄 끝 띠가 남아 불합격 예상). 실제로 밀어 보기 전이고 노드·HMI 미연결. [설명과 검증](../parts/inspect/repair-scrap.md) |
| 07-2 스크래퍼로 뺀 자리 고르기 시험 | `repair_scrap.py`, `repair_next.py`, `repair_scrap_node.py`, `config/repair_scrap.yaml` | 스크래퍼를 집어 뺀 자리를 X축과 나란히 왕복하며 고르고 전후를 계산과 비교. 실물에서 비스듬히 한 번 밀었더니 자갈이 한쪽으로 몰려(12-24) 이 방식으로 바꿈. 바꾼 뒤 실물에서 솟은 곳 7.0 → 3.3 mm, 기준 2.5에는 아직 못 미침. 찍을 때마다 밀기·다짐판·자갈 보충·멈춤 중 무엇을 할지 스스로 정하고 반복하는 것은 저장한 실물 영상과 가짜 로봇으로만 확인. [설명과 실행](../parts/inspect/repair-scrap.md) |
| 07-2 다짐판으로 뺀 자리 다지기 시험 | `repair_tamp.py`, `repair_tamp_node.py`, `config/repair_tamp.yaml` | 빈 자리를 다짐판으로 두드리고 전후를 카메라와 판으로 잼. 실물 두드리기 5번과 판 반납 성공(12-28, 판 0.9 mm 내려감). 그 전 세 번은 첫 타격에서 로봇 정지, 원인 미확인. [설명](../parts/inspect/repair-tamp.md) |
| 07 부분 보수 한 번에 | `repair_node.py`, `config/repair.yaml` | 블록 빼서 도로에 놓기 → 판정·밀기 반복 → 다지기 → 다시 찍어 비교 → 도로의 블록을 다시 집어 빈 자리에 깔기(jhk 놓기 방식) → 단차 판정을 노드 하나로 이음. 가짜 로봇과 저장한 실물 영상으로 끝까지 확인. 실물 로봇: 12-28 12:44 위쪽 인도 12번(가로 10~12번) 처음부터 끝까지 1회 합격(285 s). 같은 날 `repair_push`와 `repair_scrape`를 `repair_scrap` 하나로 합침. 12-28: 손가락 자리가 안 보이면 옮겨 찍기, 단계 사이 홈 생략, 접촉 측정을 카메라 예상 + 8 mm·20 mm/s로. 세로 칸은 이웃 묶음까지 빼서 스크래퍼·다짐판이 들어가게(가짜 로봇만 확인). [설명](../parts/inspect/repair-node.md) |
| 04·07 다짐판을 경계석·옆 블록에 붙여 다지기 | `plate_edge.py`, `plate_cover.py`, `config/plate_edge.yaml`, `tamp_flat.py`, `repair_tamp.py`, `repair_tamp_node.py`, `repair_node.py` | 손목 카메라로 틈을 보며 판을 Y로만 옮겨 X 자리마다 양쪽 경계석에 한 번씩, 줄 끝은 벽·옆 블록까지 붙여 두드림(12-30). 가짜 깊이 영상과 가짜 로봇으로만 확인: 남는 틈 0.5~1.6 mm(전 1.5~4 mm), 닿은 곳 없음. 실물 전. `-p edge:=false`면 전처럼. [설명](../parts/inspect/plate-edge.md) |

## 검증 범위

- `colcon build`: 두 패키지 성공 (ROS 2 Jazzy)
- 단위시험: 350개 통과 (가져온 168개 포함). 가짜 로봇을 사용했습니다.
- 12-30: paving_inspect 531개, paving_common 15개 통과 (다짐판 붙이기 시험 23개 포함, 가짜 깊이 영상과 가짜 로봇).
- 과거 데이터 재판정: 1차 실물 검사 CSV 16개, 75칸
- 미검증: 2차 작업대에서의 실기 동작. TCP 변환값은 계산으로만 맞췄고, 좌표와 허용값은 1차 작업대 기준이므로 실기 전에 다시 확인해야 합니다.
- 두산 드라이버(`ws_dsr`)는 이 저장소에 없어 실기 노드 실행에는 별도 설치가 필요합니다.

TESTING.md와 TROUBLESHOOTING.md는 1차 기록이라 당시 경로를 그대로 두었습니다.
