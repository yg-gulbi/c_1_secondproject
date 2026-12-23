# CHAN · 작업자 화면과 자재 수량 확인

2026-12-23 · 기준 [main 9645c6b](https://github.com/yg-gulbi/c_1_secondproject/tree/9645c6b) · 출처 [1차 6764740](https://github.com/yg-gulbi/Yarikkiri-Construction/tree/67647404b5345a5641904ed2902ada42e3e504a1) 이후 수정본

## 변경과 의존성

| 이전 상태 | 현재 위치와 변경 이유 | 함께 옮길 항목 |
| --- | --- | --- |
| `ws_cobot2/src`가 비어 있음 | [paving_hmi](../../ws_cobot2/src/paving_hmi)와 [paving_stock](../../ws_cobot2/src/paving_stock) 추가 | 안내 [HMI](../../ws_cobot2/doc/paving_hmi.md), [자재 수량](../../ws_cobot2/doc/paving_stock.md) |
| 1차 HMI | 화면 구성은 그대로 두고 이어서 하기, 미리보기, 재검사, 이력, 알람 버튼, 통신 처리를 더한 버전으로 이관 | `resource/cad` STL 6개. 1차 `paving_scraper`가 있어야 화면이 뜸 (평탄화 계산을 불러옴) |
| 1차 자재 확인: 그리퍼로 4칸을 차례로 눌러 높이 측정 (약 45 s) | 손목 D435 깊이만으로 계산. 힘 측정 코드(`stock_probe.py`)는 옮기지 않음 | `config/T_gripper2camera.npy`, 시험 9개 |
| 왼쪽 위 계획 칸 (구역·줄·칸·일자/지그재그) | [시공 계획 창](../../ws_cobot2/doc/paving_hmi.md#시공-계획-창-2차-2026-12-23): 맵 그림 위 인도별 패턴 1·2·3(jhk B·C·D)·사용자 정의, 블록 수, 정밀 평탄화 기본, 공정 단계. 첫 화면에 공정 하나만 실행 버튼(①~④) | `plan_editor.py`, `pattern.py`, `protocol.py` 계획 키 추가 |
| 음성 입력 없음 | 오른쪽 아래 [마이크]: 이 PC 안 STT → 버튼 대신 누름. 멈춤 명령 외에는 확인 창 | `stt.py`, `faster-whisper` 설치 필요 |
| 교육 과정 hand-eye (카메라 Z −233.6 mm) | jhk가 TCP 228 mm 기준으로 다시 잰 값 (Z −206.8 mm)으로 교체 | `paving_stock/config/T_gripper2camera.npy` |
| 적재대 칸 좌표를 알아야 셀 수 있음 | `stack_count.py`: 바닥 평면 → 솟은 덩어리 → 받침판 위 재탐색 → 윗면 평면으로 맵 없이 계산 | 결과에 BASE 좌표를 넣어 집기 위치로 사용 가능 |

## 검증 범위

`colcon build` 2개 패키지 성공, `pytest` 14개 통과(합성 깊이 9, 패턴·계획 검사·음성 해석 5), HMI는 가상 상태로 화면을 띄워 계획 창 적용·음성 명령 경로 확인. 실제 D435 영상, 2차 로봇 연동, 실제 마이크 인식은 미검증입니다. 블록 불량 검출과 로봇 이동·촬영 노드는 이 브랜치에 포함하지 않았습니다.

## 2026-12-23 적재대 수량 (rack-vision 반영)

- 적재판 높이를 매번 실측해 개수를 셈, 맨 위 블록 위치·집는 위치, 카메라 보정 다시 맞추기(`handeye.py`). 자세한 내용은 [paving_stock.md](../../ws_cobot2/doc/paving_stock.md).
- **불량 판정은 추후 YOLO로 대체합니다.** 포설 중 상시 검출로 할 예정이라, 지금은 빨강 비율 판정을 보류하고 값만 기록합니다.
