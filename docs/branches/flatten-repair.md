# flatten-repair · 지정한 영역만 쓸기

2026-12-24 · 기준 커밋 `754c646` (`flatten`) · 설계와 결과 [repair.md](../parts/flatten/repair.md)

2026-12-24 두 번째 커밋에서 방향 규칙을 바꾸고 내리기 전 조정을 더했습니다.

새 파일만 더했고 기존 파일은 바꾸지 않았습니다. 시뮬레이션까지이며 로봇은 움직이지 않습니다.

| 파일 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `ws_cobot2/src/paving_flatten/paving_flatten/repair.py` | 없음. 인도 전체만 계획 | 입력한 영역만 판정하고 쓸기를 하나씩 고름. 길이와 폭 방향만, 블록 자리는 피함 | 블록을 놓다가 자갈이 밟혔을 때 그곳만 다시 고르기 위함(2026-12-24 사용자 결정) |
| `repair.py`의 `choose`, 삭제한 `sideways` | 좌우 차이가 1 mm를 넘으면 폭 방향부터 보고, 나아지면 다른 방향은 보지 않음 | 길이와 폭을 모두 비교해 더 나은 쓸기를 고름 | 한 방향만 15번 반복하던 문제. 블록 옆 발자국 87 → 100 / 100 |
| `repair.py`의 `edges`, `RIM` 3칸, `SIDE` 3.0, `worst`, `cost` | 24 mm 네모 평균만 봄 | 벽 옆 폭 6 mm 띠도 ±1 mm 안이어야 합격. 점수에도 넣음 | 합격한 지형의 벽 옆에 둔덕이 남음(2026-12-24 사용자 결정). `planner.py`의 전체 평탄화 판정은 바꾸지 않음 |
| `eval_repair.py`의 결과 열 `middle`, `beside`, `--side` | 없음 | 가운데와 벽 옆을 나눠 기록. 무게를 바꿔 비교 | 위 변경 확인 |
| `repair.py`의 `adjust`, `FAR` 5 mm, `TURN` 0.3°, `run`의 `measure`, 결과의 `note`와 `align` | 없음. 계획한 자리에 그대로 내려간다고 봄 | 시작점과 끝점에서 잰 어긋남만큼 둘 다 옮김. 옮길 수 없으면 내리지 않음. `measure`를 주지 않으면 전과 같음 | 카메라와 로봇의 옆 방향 차이가 2~3 mm인데 간격은 1 mm |
| `ws_cobot2/src/paving_flatten/test/test_repair.py` | 없음 | F15-1~F15-4, F15-8~F15-10 | 단위시험 |
| `ws_cobot2/src/paving_flatten/test/eval_repair.py` | 없음 | F15-5~F15-7. 지형 100개씩 약 20분 | 성적 확인 |
| `docs/parts/flatten/repair.md`, `evidence/20261224-repair-real-map.png`, `evidence/20261224-repair-final.csv`(처음 규칙), `evidence/20261224-repair-final2.csv`(두 방향 비교), `evidence/20261224-repair-final3.csv`와 `evidence/20261224-repair-real-map-wall.png`(벽 옆 기준까지) | 없음 | 설계, 시험 기준, 결과 | 기록 |

## 주요 값 (`repair.py`)

| 값 | 현재 | 이유 |
| --- | --- | --- |
| `PUSH` | 12 mL (`planner.plan`은 15) | 실제 한도 15 mL에 여유. 그래도 300개 중 1개가 넘음 |
| `REACH` | 80 mm | 200 mm로 넓혀도 나아지지 않음 |
| `N` | 12칸(24 mm) | 블록 폭. `planner.score`와 같은 크기 |
| `max_strokes` | 15 | `planner.run`과 같음 |
| 합격, 멈춤 | `planner.LIMIT` 1.0, `planner.STOP` 0.95 mm | 전체 평탄화와 같은 기준 |

## 함께 옮길 항목

- `repair.py`는 `planner.py`(`LIMIT`, `STOP`, `SIZE`, `DIGS`, `dig_error`), `sand_sim.py`(`Bed`, `sweep`, `limit`, `fits`, `Params`)를 씁니다. 명령으로 실행할 때는 `evaluate.py`의 `WALLS`, `NOISE`도 씁니다.
- `--map`은 `height_map_node.py`가 저장하는 `map.npz`의 `plan_z`를 읽습니다.
- `flatten`에 합칠 때 새 파일을 그대로 옮기면 됩니다. `setup.py`와 `package.xml`은 바꿀 것이 없습니다.

## 남은 일

높이는 F15-5~F15-7 모두 100 / 100이지만, F15-7에서 블록 위 자갈 기준을 4개가 넘었습니다. 내리기 전 조정은 카메라와 로봇에 연결하지 않았습니다. 나머지는 [repair.md](../parts/flatten/repair.md#남은-일)에 있습니다.
