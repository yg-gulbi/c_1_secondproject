# CHAN · 작업자 화면과 자재 수량 확인

2026-12-23 · 기준 [main 9645c6b](https://github.com/yg-gulbi/c_1_secondproject/tree/9645c6b) · 출처 [1차 6764740](https://github.com/yg-gulbi/Yarikkiri-Construction/tree/67647404b5345a5641904ed2902ada42e3e504a1) 이후 수정본

## 변경과 의존성

| 이전 상태 | 현재 위치와 변경 이유 | 함께 옮길 항목 |
| --- | --- | --- |
| `ws_cobot2/src`가 비어 있음 | [paving_hmi](../../ws_cobot2/src/paving_hmi)와 [paving_stock](../../ws_cobot2/src/paving_stock) 추가 | 안내 [HMI](../../ws_cobot2/doc/paving_hmi.md), [자재 수량](../../ws_cobot2/doc/paving_stock.md) |
| 1차 HMI | 화면 구성은 그대로 두고 이어서 하기, 미리보기, 재검사, 이력, 알람 버튼, 통신 처리를 더한 버전으로 이관 | `resource/cad` STL 6개. 평탄화 그림은 1차 `paving_scraper`가 있으면 쓰고 없으면 생략 |
| 1차 자재 확인: 그리퍼로 4칸을 차례로 눌러 높이 측정 (약 45 s) | 손목 D435 깊이만으로 계산. 힘 측정 코드(`stock_probe.py`)는 옮기지 않음 | `config/T_gripper2camera.npy`, 시험 9개 |
| 적재대 칸 좌표를 알아야 셀 수 있음 | `stack_count.py`: 바닥 평면 → 솟은 덩어리 → 받침판 위 재탐색 → 윗면 평면으로 맵 없이 계산 | 결과에 BASE 좌표를 넣어 집기 위치로 사용 가능 |

## 검증 범위

`colcon build` 2개 패키지 성공, `pytest` 9개 통과(합성 깊이), HMI 파이썬 문법 검사 통과. 실제 D435 영상과 2차 로봇 연동은 미검증입니다. 블록 불량 검출과 로봇 이동·촬영 노드는 이 브랜치에 포함하지 않았습니다.
