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

가져온 노드 코드와 설정 파일은 1차와 같습니다.

> **실물 실행 금지**　설정의 높이값이 1차 TCP 280 mm 기준입니다. `jhk` 브랜치 문서에 따르면 2차 TCP는 228 mm라 그대로 실행하면 52 mm 더 내려갑니다. 높이값을 바꾸고 확인한 뒤 실행해야 합니다.

## 추가한 기능

| 기능 | 파일 | 상태 |
| --- | --- | --- |
| 06-3 보수 대상 판정 | `repair_judge.py`, `repair_replay.py`, `config/repair_judge.yaml` | 계산만 구현. 노드·HMI 미연결. [설명과 검증](../parts/inspect/repair-judge.md) |

## 검증 범위

- `colcon build`: 두 패키지 성공 (ROS 2 Jazzy)
- 단위시험: 219개 통과 (가져온 168개 포함). 가짜 로봇을 사용했습니다.
- 과거 데이터 재판정: 1차 실물 검사 CSV 16개, 75칸
- 미검증: 2차 작업대에서의 실기 동작. 좌표와 허용값은 1차 작업대 기준이므로 실기 전에 다시 확인해야 합니다.
- 두산 드라이버(`ws_dsr`)는 이 저장소에 없어 실기 노드 실행에는 별도 설치가 필요합니다.

TESTING.md와 TROUBLESHOOTING.md는 1차 기록이라 당시 경로를 그대로 두었습니다.
