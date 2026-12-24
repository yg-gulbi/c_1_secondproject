# flatten-repair · 지정한 영역만 쓸기

2026-12-24 · 기준 커밋 `754c646` (`flatten`) · 설계와 결과 [repair.md](../parts/flatten/repair.md)

새 파일만 더했고 기존 파일은 바꾸지 않았습니다. 시뮬레이션까지이며 로봇은 움직이지 않습니다.

| 파일 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `ws_cobot2/src/paving_flatten/paving_flatten/repair.py` | 없음. 인도 전체만 계획 | 입력한 영역만 판정하고 쓸기를 하나씩 고름. 길이와 폭 방향만, 블록 자리는 피함 | 블록을 놓다가 자갈이 밟혔을 때 그곳만 다시 고르기 위함(2026-12-24 사용자 결정) |
| `ws_cobot2/src/paving_flatten/test/test_repair.py` | 없음 | F15-1~F15-4 | 단위시험 |
| `ws_cobot2/src/paving_flatten/test/eval_repair.py` | 없음 | F15-5~F15-7. 지형 100개씩 약 14분 | 성적 확인 |
| `docs/parts/flatten/repair.md`, `evidence/20261224-repair-real-map.png`, `evidence/20261224-repair-final.csv` | 없음 | 설계, 시험 기준, 결과 | 기록 |

## 주요 값 (`repair.py`)

| 값 | 현재 | 이유 |
| --- | --- | --- |
| `PUSH` | 12 mL (`planner.plan`은 15) | 실제 한도 15 mL에 여유. 그래도 100개 중 3개가 넘음 |
| `REACH` | 80 mm | 200 mm로 넓혀도 나아지지 않음 |
| `N` | 12칸(24 mm) | 블록 폭. `planner.score`와 같은 크기 |
| `max_strokes` | 15 | `planner.run`과 같음 |
| 합격, 멈춤 | `planner.LIMIT` 1.0, `planner.STOP` 0.95 mm | 전체 평탄화와 같은 기준 |

## 함께 옮길 항목

- `repair.py`는 `planner.py`(`LIMIT`, `STOP`, `SIZE`, `DIGS`, `dig_error`), `sand_sim.py`(`Bed`, `sweep`, `limit`, `fits`, `Params`)를 씁니다. 명령으로 실행할 때는 `evaluate.py`의 `WALLS`, `NOISE`도 씁니다.
- `--map`은 `height_map_node.py`가 저장하는 `map.npz`의 `plan_z`를 읽습니다.
- `flatten`에 합칠 때 새 파일을 그대로 옮기면 됩니다. `setup.py`와 `package.xml`은 바꿀 것이 없습니다.

## 남은 일

F15-7(블록 옆 발자국)은 87 / 100으로 불합격입니다. 나머지는 [repair.md](../parts/flatten/repair.md#남은-일)에 있습니다.
