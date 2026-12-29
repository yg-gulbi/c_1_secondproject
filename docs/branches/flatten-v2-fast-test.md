# flatten-v2-fast-test · fast 담금질에 v2 실기 수정과 빠른 내리기 적용

2026-12-28 · 기준 커밋 `b2a6f87` (`flatten-v2-fast-anneal`)

| 항목 | 변경 전 | 변경 후와 이유 |
| --- | --- | --- |
| 승인 | 쓸기마다 `y` | `go:=true`면 묻지 않고 이어서 씀. 다시 물으려면 `each:=true`. 사용자 결정 |
| 날 내리기 | 2 mm/s | 자갈 위까지 `stroke_node.FAST`, 그 아래 5 mm/s(`flatten_node.DOWN`) |
| 스크래퍼 잡으러 내리기 | 마지막 45 mm를 10 mm/s | 40~28 mm는 10 mm/s, 그 아래 20 mm/s |
| 닿음 판정 | 5 N | 15 N |
| 돌기가 모자랄 때 | 쓸기 거절 | 같은 쓸기에서 먼저 잰 벽을 씀(`gap_node.again`, `rim.py`) |
| 스크래퍼 다시 쥐기 | 5도 넘게 돌면 다시 쥠 | 로그만 남기고 이어서 씀 |

함께 옮길 것: `paving_flatten/`의 바뀐 파일과 새 파일 `rim.py`, `docs/parts/flatten/pick-test.md`.

검증: 12-28에 작업한 세션이 가상 로봇 시험 52건 통과로 보고했습니다. 이 내리기 속도로 실제 로봇을 돌린 기록은 확인하지 못했습니다. 합격 1.5 mm와 15회 한도는 그대로입니다.
