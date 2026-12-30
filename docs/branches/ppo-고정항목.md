# ppo-통합용 · 바꾼 부분과 고정할 부분

2026-12-30 · 브랜치 `ppo-통합용` · 기준 `jhkzzinzzinmak` (`a7eca9d`)

이 브랜치를 합치거나 고칠 때 보는 목록입니다. 돌리기 전에 볼 것은 [ppo-주의사항.md](ppo-주의사항.md)에 있습니다. 배경과 시험 결과는 [ppo-통합용.md](ppo-통합용.md)에 있습니다. 파일 경로는 `ws_cobot2/src/paving_flatten/` 기준입니다.

## 1. 작업마다 쓰는 코드

| 작업 | 코드 | 이번에 바꿨나 |
| --- | --- | --- |
| 전체 쓸기: 아래쪽, 위쪽, 양쪽 | **PPO** | 바꿈 (전에는 v2) |
| 블록을 놓다가 놓을 자리 고르기 | v2. v2가 못 하면 포설 코드가 직접 | 그대로 |
| 영역을 정해 보낸 요청, 판정만 하는 요청 | v2 | 그대로 |
| HMI "부분 보수 (로봇)" | 보수 파트의 `paving_inspect/repair_scrap.py` | 그대로 |

HMI, 블록 포설, 부분 보수 패키지(`paving_hmi`, `paving_task`, `paving_inspect`)는 한 줄도 바꾸지 않았습니다.

## 2. 바꾼 부분

| 파일 | 바꾼 내용 |
| --- | --- |
| `paving_flatten/serve_node.py` | 인도 전체 요청이면 PPO, 아니면 v2로 보냄. `method` 파라미터 추가 (기본 `ppo`) |
| `paving_flatten/ppo_node.py` | 새 파일. HMI 요청을 PPO 실행으로 바꾸고 결과를 HMI 형식으로 답함 |
| `paving_flatten/ppo_sweep/` | 새 폴더. `flatten-v1`의 실기 코드 복사본 |
| `models/ppo_sweep.pt` | 새 파일. 학습한 정책 |
| `config/areas.json` | 인도마다 `ppo` 항목 추가. v2가 읽는 값은 그대로 |
| `setup.py` | 정책 파일도 설치 |
| `test/test_ppo_node.py` | 새 시험 6개 |
| `test/test_serve_node.py` | v2 양쪽 인도 시험이 계속 v2로 돌게 `method`를 지정 |

`ppo_sweep/`에서 원본과 다른 곳은 모듈 경로(`accelerator.py`, `flatten_node.py`)와 인도·받침 자리를 정하는 `aim` 호출(`stroke_node.py`, `camera_pick.py`)뿐입니다.

## 3. 고정할 부분

2026-12-30에 합격한 실기(아래쪽 5회, 위쪽 12회)의 값입니다. 하나라도 바꾸면 그 실기와 같은 쓸기가 아니므로 다시 실기로 확인해야 합니다.

### 쓸기 방식

| 항목 | 고정값 | 정한 곳 |
| --- | --- | --- |
| 최대 횟수 | 15회. HMI에서 정한 횟수는 쓰지 않음 | `ppo_node.SAME` |
| 순서 | 한 번 쓸 때마다 PPO가 다음 쓸기 하나를 새로 고름 | `mode="rolling"` |
| 촬영 | 쓸면서 본 영상이 충분하면 전체 촬영을 건너뛰고, 부족하면 전체를 찍음. 5회마다, 합격을 확인할 때, 마지막에는 반드시 전체를 찍음 | `ppo_sweep/rolling.py` `EVERY`, `merge` |
| 끝내는 기준 | 24 mm 평균의 최대 편차 1.95 mm 이하, **그리고** 모든 8 × 8 mm 칸 3.0 mm 이하 | `ppo_sweep/rolling.py` `STOP`, `SMALL` |
| 벽 간격 | 날을 내리기 전에 카메라로 잼. 계획 간격 2.4 mm | `measure=True`, `clear=2.4` |

실기 17회에서는 쓸면서 본 영상이 매번 모자라, 한 번 쓸 때마다 전체를 찍었습니다. 건너뛰는 길은 실기에서 아직 쓰인 적이 없습니다.

### 속도와 힘

| 항목 | 고정값 | 정한 곳 |
| --- | --- | --- |
| 쓸기 | 30 mm/s | `ppo_node.SAME` |
| 날 내리기, 올리기, 공중 이동 | 10, 200, 200 mm/s | `ppo_sweep/flatten_node.py` `ROLLING_*` |
| 스크래퍼를 잡으러 내려가기 | 20 mm/s | `ppo_node.SAME` |
| 멈추는 힘 | 20 N | `ppo_sweep/flatten_node.py` `Flatten.force` |

### 스크래퍼와 카메라

| 항목 | 고정값 | 정한 곳 |
| --- | --- | --- |
| 집는 방법 | 카메라로 찾아 집음. 위쪽 인도에서는 아래쪽 촬영 자세로 가서 집고 돌아옴 | `find=True`, `ppo_node.pick` |
| 받침 자리 | `[573.87, -222.85, 55.92, 171.80, 179.02, 82.32]` (찾는 기준) | `ppo_sweep/stroke_node.py` `PICK` |
| 쥔 날끝의 치우침 | `[-0.3, -2.5]` mm | `paving.launch.py` `blade_side` |
| 카메라 보정 | SHA-256 `a6cd7802…9454` | `paving_vision/config/T_gripper2camera.npy` |
| 정책 | SHA-256 `9a53cd69…0d6e` | `models/ppo_sweep.pt` |

launch의 `find`와 `pick`은 v2만 씁니다. `blade_side`와 카메라 보정은 PPO와 v2가 함께 쓰므로, v2 때문에 바꿔도 PPO가 달라집니다.

### 인도 자리와 촬영 자세 (`config/areas.json`의 `ppo`)

| 인도 | 가운데 (mm) | 각도 | 촬영 자세 (관절, 도) |
| --- | --- | --- | --- |
| 아래쪽 | 508.38, -119.05 | -0.11° | `[-21.386, 37.004, 26.924, 0.307, 116.135, -21.147]` |
| 위쪽 | 508.17, 153.88 | 0.34° | `[6.60, 29.12, 40.02, 0.27, 110.91, 6.76]` |

이 자리는 출발값이고, 실제 자리는 찍을 때마다 사진의 벽에 맞춥니다. 인도, 카메라, 받침을 옮기면 이 값부터 다시 재야 합니다.

## 4. 합칠 때 지킬 것

- `ppo_sweep/`의 파일과 바깥의 같은 이름 파일(`flatten_node.py`, `stroke_node.py`, `height_map.py` 등)은 내용이 다릅니다. 서로 덮어쓰거나 하나로 합치지 않습니다.
- PPO의 파일을 v2에 맞추거나, v2의 값을 PPO에 맞추지 않습니다.
- `serve_node.py`가 충돌하면 `FlattenPPO`와 `FlattenRegion`을 고르는 부분을 남깁니다.
- HMI가 전체 쓸기 요청에 `region`, `exclude`, `d`를 넣기 시작하면 PPO가 아니라 v2가 돕니다. 전체 쓸기는 `area`만 보내야 합니다.
- 합친 뒤 `test_ppo_node.py`를 돌립니다. `SAME`이 바뀌면 `test_same_as_real_runs`가 실패합니다. 위 표의 나머지 값은 이 시험이 잡지 못하므로 직접 비교합니다.

## 5. 아직 하지 않은 것

- 이 통합본으로 한 실제 로봇 시험. 아래쪽, 위쪽, 양쪽 모두 남음
- PPO로 양쪽을 이어서 하는 모의 시험
- 쓸 영역을 사진에 그리고, 저장된 자리와 사진으로 잰 자리의 차이를 기록하는 기능. 차이가 크면 집기 전에 멈추는 기능도 없음
