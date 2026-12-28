# flatten-v2-fast-anneal · v2 경로 담금질을 C와 GPU로

2026-12-28 · 기준 커밋 `6c6276f` (`flatten-v2`) · 시뮬레이션과 모의 로봇까지. RTX 4060과 실제 로봇은 안 함

## 목적 (사용자 지시)

v2의 쓸기 경로 담금질을 협동1처럼 가벼운 계산으로 많이 바꿔 보게 하고, 로봇 PC의 RTX 4060도 쓴다. 담금질은 30초, 마지막에 정확한 계산으로 확인한다. 설계와 결과: [fast-anneal.md](../parts/flatten/fast-anneal.md)

## 이 브랜치에 들어 있는 것

첫 커밋에는 두 가지가 함께 들어 있습니다.

1. **`flatten-v2` 작업 폴더의 커밋 전 파일 사본** (2026-12-28 17:52): 한도 15회, 영역 평균 목표, 경로 전체 고르기. 내용은 [flatten-v2.md](flatten-v2.md)의 2026-12-28 절 두 개에 있습니다.
2. **이 브랜치에서 바꾼 것**: 아래 표

`flatten-v2`는 그 뒤에도 바뀌고 있습니다. 17:56 이후 `route.py`가 새 `fast.py`, `sweep.c`(빠른 계산을 PyTorch와 C로)를 쓰기 시작했고, 이 브랜치에는 없습니다.

## 바꾼 것

경로는 `ws_cobot2/src/paving_flatten/` 기준입니다. 변경 전은 위 1번 사본입니다.

| 위치 | 변경 전 | 변경 후 | 이유 |
| --- | --- | --- | --- |
| 새 `paving_flatten/route_fast.c`, `route_fast.py` | 없음 | 정밀 계산·점수·제약·담금질을 C로. `search`, `push`, `rules`, `works`, 오류 `Unusable` | 정밀 계산 한 번이 110~230 ms라 30초에 바꿔 볼 수 있는 경로가 적었음 |
| 새 `paving_flatten/cuda.py` | 없음 | 같은 C 소스를 NVIDIA GPU에서 실행. `LANES` 128, `PER_SM` 2, `ONCE` 0.25 s | 로봇 PC의 4060 |
| `paving_flatten/route.py`의 `SECONDS` | 60.0 | 30.0 | 사용자 결정 |
| `route.py`의 `Planner.anneal` | 빠른 계산으로 담금질하고 12조건 정밀 계산으로 확인 | `route_fast.search`로 정밀 계산 담금질, 좋은 경로 `KEEP` 3개를 다시 재서 고름. 옛 방식은 `Planner.slow`로 옮겨 C를 쓸 수 없을 때만 씀 | 바꿀 때마다 정밀 점수를 냄 |
| `Planner.anneal`이 빈 경로를 골랐을 때 | 불합격이어도 `stuck`으로 끝냄 | `greedy` 경로가 있으면 그것을 씀 | 블록 옆 지형에서 1.72 mm(합격 1.5)로 쓸기 12번을 남기고 멈춤 |
| `route.py`의 `_push` | `bed.push(act)` | `route_fast.push(bed, act)` | 결과는 같고 빠름. `greedy`도 빨라짐 |
| `route.py`의 `plan` | `seconds`, `workers` | `device="auto"`, `quick=None`, `steps=0` 추가. C를 쓰면 프로세스 대신 스레드로 나눔 | 계산할 곳을 고름 |
| `route.py`의 기록 | `evaluated`, `accepted`, `uphill` | `device`, `tried`, `tried_gpu`, `taken`, `worse`, `screened`, `checked`, `launch_s`, `no_gpu`, `no_c`. 파이썬으로 넘어갔을 때만 옛 이름 | 어디서 몇 번 바꿔 봤는지 남김 |
| `paving_flatten/repair.py`의 `search` | `bed.push(a[i])` | `route_fast.push(bed, a[i])` | 위와 같음 |
| `repair.Job.next`의 단계 이름 | `담금질 경로 2/4 경로 3/4`처럼 쌓임 | `담금질 경로 3/4` | 기록이 잘못 읽힘 |
| `repair.py`의 새 `STATS`, 명령줄 | `--greedy` | `--device`, `--seconds`, `--quick`, `--workers` 추가, 경로를 새로 고를 때마다 계산 기록을 남김 | 확인용 |
| `paving_flatten/region_node.py`의 파라미터 | `method`, 스레드 4개 고정 | `device`(auto), `anneal_s`(30.0), `quick`(0.7), `workers`(0이면 CPU 스레드의 절반) 추가, 기록에 `경로 계산 {...}` | 로봇 PC에서 고름 |
| `setup.py` | 없음 | `package_data={package_name: ['*.c']}` | 설치본에 C 소스를 넣음 |
| `test/test_route.py`, `test/test_region_node.py` | `evaluated` 확인 | `tried` 확인, `device="cpu"`로 고정, 기록 확인 추가 | GPU가 있는 PC에서도 같은 결과가 나오게 |
| `test/test_repair.py`의 시뮬레이션 시험 2건 | 담금질 60초 | 200번(`steps=200`), `device="cpu"` | 컴퓨터가 바쁘면 답이 달라졌음 |
| 새 `test/test_route_fast.py`, `test/bench_route_fast.py` | 없음 | GP-1~GP-7, GP-8 | 검증 |

## 함께 옮길 것

- 위 표의 파일 전부. `route_fast.c`가 빠지면 파이썬 계산으로 넘어가고 기록에 `no_c`가 남습니다.
- 새 파이썬 패키지는 필요 없습니다. gcc가 있어야 하고, GPU를 쓰려면 NVIDIA 드라이버와 `libnvrtc.so`(PyTorch나 CUDA에 들어 있음)가 있어야 합니다. 못 찾으면 환경 변수 `PAVING_NVRTC`에 경로를 줍니다.
- 컴파일한 것은 `~/.cache/paving_flatten`에 남습니다. 소스가 바뀌면 새로 만듭니다.
- 요청·응답 형식과 토픽은 바꾸지 않았습니다.

`flatten-v2`에 합칠 때 겹치는 곳은 `route.py`의 `anneal`, `Fast`, `_chain`, `plan`과 `repair.Job.__init__`입니다. `flatten-v2`의 `fast.py`를 함께 쓰려면 `Planner.slow` 안의 `Fast`만 그쪽 것으로 바꿉니다.

## 검증

단위 시험 42건 통과, 4건 건너뜀(GPU 없음 1, 실제 지도 폴더를 주지 않음 3). ROS 모의 시험 13건 통과. `colcon build`와 설치본 확인. 시험별 결과는 [fast-anneal.md](../parts/flatten/fast-anneal.md#시험)에 있습니다. RTX 4060, 두산 가상 로봇, 실제 로봇은 안 했습니다.

로컬 기록은 이 작업 폴더의 `log/fast_anneal_20261228/`입니다: `match3.log`(파이썬과 대조), `team2.log`(GPU 코드 흉내), `phase1.log`(4조건과 12조건), `why.log`(파임), `smoke/`(한 지형 전체 과정), `tests/`(시험).

## 남은 일

1. **실제 로봇에서 쓸기 전에:** 쓴 뒤에 잰 값으로 파임을 고치게 한다. 지금은 두 번 이상인 경로 뒤에 재지 않고(`region_node.loop`, `repair.run`), 하한 2.5 mm(`flatten_node.DEEP`)가 남아 있다. [이유, 수치, 방법](../parts/flatten/fast-anneal.md#먼저-풀-문제-파임을-틀리게-믿으면-15번을-헛쓴다)
2. 로봇 PC에서 GP-7(실제 GPU), GP-8(속도 비교), GP-9(계획만) 확인
3. 파임을 고친 뒤 `test/eval_region.py`로 `greedy`와 담금질의 합격 수 비교
4. `flatten-v2`의 `fast.py`와 이 방식 중 하나로 정하기
5. v2의 로봇 동작은 `flatten-v1`의 `459b046`까지와 같다. 그 뒤 실기에서 고친 것은 아직 없다: 카메라로 잡기와 재파지 전 기울기 재확인(`31e87ff`), 사진별 간격 확인(`652b3ba`), 벽에 맞춰 양 끝 간격 확인(`027e7f2`), 간격을 재지 않고 BASE 절대좌표로 실행(`d3fed8d`). 쓸기 속도 30 mm/s는 v2에도 있다
