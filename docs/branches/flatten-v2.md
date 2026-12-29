# flatten-v2 · 목표 높이와 지정한 영역에 맞춰 펴고 보수하기

2026-12-25 · 기준 커밋 `12719fa` (`flatten`, v1 후보) · 같은 날 `flatten`의 `459b046`까지 합침(`17c3598`) · 2026-12-26 v2 코드 추가(시뮬레이션과 시험용 로봇까지, 실제 로봇 전)

## 목적 (2026-12-25 사용자 지시)

- 목표 작업 높이와 영역을 지정하면, 넓은 곳이든 좁은 곳이든 같은 알고리즘으로 편다.
- 처음 평탄화만이 아니라, 블록을 놓는 중에 갑자기 생긴 크레이터 같은 곳을 찾아 판단하고 보수한다.

## v1에서 고정된 것

v1은 도면 크기의 인도 한 칸 전체를 자갈 평균 높이로 평평하게만 만듭니다. v2에서 바꿔야 하는 곳입니다.

| 고정된 것 | 위치 |
| --- | --- |
| 인도 크기 304.79 × 80.21 mm. 찾은 크기가 5 mm 넘게 다르면 멈춤 | `config/site.json`, `site.register` |
| 시뮬레이션 칸 152 × 40(304 × 80 mm), 날 75 mm | `sand_sim.SHAPE`, `sand_sim.Params` |
| 벽 높이 4개 | `evaluate.WALLS` |
| 벽 돌기를 도면 크기로 찾음 | `walkway.studs` |
| PPO 입력 152 × 40칸, 시작·끝 칸 38 × 10 | `ppo.Policy`, `ppo.GRID` |
| 판정은 자갈 자신의 평균 높이 기준. 목표 높이와 영역 없음 | `planner.score`, `planner.flat` |

## 가져올 자료

- `flatten-repair`(`cbc4f8f`, 원격에 있음, 시뮬레이션까지): 지정한 영역만 판정하고 쓸기를 고름, 블록 자리를 피함, 목표 높이(`height`)와 비교, 벽 옆 6 mm 띠 기준, 내리기 전 조정. `planner.py` 사본은 이전 합격 기준(1.0 mm)입니다.
- v1을 확정하며 `flatten`에서 고친 것은 이 브랜치에 합칩니다.

설계 초안: [design-v2.md](../parts/flatten/design-v2.md) (2026-12-25, 흐름, 모듈별로 바뀌는 코드, 요청·결과 형식 제안, 시험 V2-1~V2-12. 코드는 아직 없음)

## 정한 것 (2026-12-25 사용자 결정)

| 항목 | 정한 것 | 근거 |
| --- | --- | --- |
| 목표 높이 | 연석 윗면 − d. HMI가 d를 주고, 연석 윗면은 로봇이 카메라로 잰다 | 사용자: HMI가 연석(지금은 레고 벽) 높이를 기준으로 값을 준다. HMI 3D 화면(`paving_hmi/view3d.py`, CHAN 브랜치)도 '고른 모래 = 연석 윗면 − 블록 두께'로 그림 |
| 기본 d | HMI가 d를 주지 않으면 7.5 mm | 사용자: 최근 잰 값 근처로. 최근 실기에서 다 고른 뒤 7.53~7.76 mm(아래 절) |
| 영역 | HMI가 돌린 네모(가운데 x, y, 길이, 폭, 각도; 로봇 베이스 mm·도)와 제외할 블록 네모 목록을 준다 | 사용자 선택. `site.json`의 인도 형식, HMI 블록 계획(x, y, 각도)과 같은 꼴 |
| 쓸기 선택 | 규칙 방식. `repair.py`를 넓혀 쓴다 | 사용자 선택. 학습 없이 영역 크기와 상관없이 쓸 수 있음 |
| 모자란 자갈 | 영역 밖(최대 80 mm)의 높은 곳과 여유분을 끌어와 채우고, 그래도 모자라면 위치와 양(mL)을 작업자에게 알린다 | 사용자 선택. 팀 문서 03-4와 같음 |
| 합격 기준 | 24 mm 네모 평균이 모든 자리에서 목표 ±1.5 mm. 크레이터도 같은 기준으로 찾는다 | 사용자 선택. v1 평탄도 기준 1.5 mm와 같은 값 |

## 기본 d를 정한 근거 (2026-12-25 측정)

최근 실기 지도에서 벽 윗면과 자갈 높이를 쟀습니다. 벽 윗면은 벽 안쪽 면에서 바깥으로 1~14 mm 띠에 든 원본 점 높이의 중앙값입니다(모서리 12 mm 제외). 듀플로 벽은 돌기와 윗면이 섞여 있어 이 정의를 실행 코드에서도 똑같이 써야 d가 맞습니다.

| 지도 (원본: `flatten-log` 브랜치 `flatten_log/c1_logs/flatten/`) | 자갈 평균 (mm) | 벽 윗면 중앙값 (mm) | d (mm) |
| --- | --- | --- | --- |
| `20261224_211407_312691/map_0` (쓸기 전) | 22.89 | 29.77 | 6.88 |
| `20261224_211407_312691/map_15` (21:14 실행, 다 고른 뒤) | 21.98 | 29.74 | 7.76 |
| `20261224_202451_671638/map_3` (20:24 실행, 다 고른 뒤) | 22.29 | 29.82 | 7.53 |

- 높이는 로봇 베이스 z입니다. 벽 윗면은 세 지도에서 0.08 mm 안으로 같았습니다. 쓸기 전 값은 목표 상태가 아니라서 기본값에 쓰지 않았습니다.
- 계산 스크립트, 로그, 그림: 로컬 `log/curb_offset_20261225_2148/`(`curb_offset.py`, `run.log`, `result.json`, `curb_offset.png`). `log/`는 공개하지 않으므로 올릴 때는 `flatten-log` 브랜치로 옮깁니다.

## 아직 정할 것

- HMI → 평탄화 요청의 토픽과 메시지 형식, 결과 응답. 지금 HMI는 `/paving/cmd` 계획(JSON)에 평탄화 키(`passes`, `flat_mode`)만 있습니다. HMI 담당, 공정 관리와 합의해야 합니다.
- 블록을 놓는 중의 보수 요청: 크레이터를 누가 찾아 요청하는지. 팀 문서 05-8(블록 포설)과 07(부분 보수)은 다른 팀원 담당이라 합의가 필요합니다.
- 영역 옆에 연석이 보이지 않을 때 연석 윗면을 어디서 잴지(예: 처음 평탄화 때 잰 값을 작업 끝까지 씀)
- 목표보다 자갈이 남을 때: 영역 안 낮은 곳으로 옮기고 남는 양만 알릴지(03-4는 제거량을 알림)
- 좁은 곳: 폭이 날(75 mm) + 2 mm보다 좁거나 블록 사이 한 칸일 때 미는 방향과 거절 조건

## 합친 내용 (2026-12-25)

`flatten`의 `714ebd4..459b046`을 합쳤습니다(합친 커밋 `17c3598`, 충돌 없음). 사용자 승인: 'v1 커밋을 지금 합치고 푸시'.

| 커밋 | 내용 |
| --- | --- |
| `714ebd4` | v1 확정 시험 F11-2 추가, 작업자 승인(`each:=false`)과 롤러 충돌 확인을 v1에서 뺌 |
| `9eb5add` | 로그 기본 경로를 작업 폴더로 옮김, 날끝 2.2 mm 설명 정정 |
| `0daec3b` | 카메라로 스크래퍼를 찾아 잡기(`find:=true`) |
| `459b046` | `flatten` 브랜치 기록의 커밋 번호 |

- 검증: 합친 뒤 코드 지문(`cat paving_flatten/*.py test/*.py setup.py | sha1sum`)은 `fdac091e1799`로, `flatten`에서 시험한 코드와 같습니다(194개 통과, 8개 건너뜀(PyTorch 없음), 두산 가상 로봇 F7-10 통과). 실제 로봇은 아직 돌리지 않았습니다.
- 함께 옮길 것: 없음. 이 브랜치에만 있는 변경은 이 문서뿐입니다.

## v2 구현 (2026-12-26)

사용자 지시: "어 2차원으로 확정해 / 이제 만들어", "계속 ㄱ". 로컬 커밋만 하고 푸시하지 않습니다.

### 정한 것

| 항목 | 정한 것 | 날짜 |
| --- | --- | --- |
| 옮길 양 계획 | 2차원. 8 mm 칸 격자의 최소 비용 흐름(선형계획, HiGHS) | 12-26 사용자 |
| 작업 범위 | 로봇 설정의 바닥 넓이(가까운 375 mm, 먼 696 mm, 각도). 닿는 곳만 쓸고 나머지는 알림 | 12-26 사용자 |
| 먼 쪽 작업 범위 | 711 mm로 적었던 값을 696 mm로 정정(팔 757 mm, 날끝 45 mm로 계산) | 12-26 정정 |

### 새 파일 (모두 `ws_cobot2/src/paving_flatten/`)

| 파일 | 내용 | 시험 |
| --- | --- | --- |
| `paving_flatten/region.py` | 요청(돌린 네모, 제외 목록, d) 읽기, 로봇 설정(`Robot`), 연석 윗면, 닿는 칸, 판정(24 mm 네모, 연석·블록 옆 6 mm 띠), 불합격 덩어리, 보충·제거량 | `test/test_region.py` V2-1~5, V2-14 |
| `paving_flatten/flow.py` | 작업 높이, 2차원 옮길 양, 구역 나누기(옮겨 다니는 로봇), 흐름을 따르는 규칙 후보 | `test/test_flow.py` V2-13, 15, 16 |
| `paving_flatten/repair.py` | `flatten-repair`(`cbc4f8f`)의 `repair.py`를 영역·목표 높이용으로 넓힘. 후보 만들기, 날 올리기(`lift`), 거르기, 점수, 고르기, 구역마다 되풀이와 마지막 점검(`Job`), 시뮬레이션(`run`), 미리 해 보기 명령 | `test/test_repair.py` V2-6, repair-1~4 |
| `paving_flatten/region_node.py` | 노드 `flatten_region`. 요청 JSON 파일과 로봇 설정을 읽어 판정하고, `go:=true`면 쓴다. 답은 실행 폴더의 `answer.json`. 스크래퍼 잡기·간격 맞추기·쓸기·다시 찍기는 v1 `Flatten`을 물려받음 | `test/test_region_node.py` V2-7 일부 |
| `config/robot.json` | 로봇과 도구 값(near 375, far 696, angles ±180, moves false, blade 75, thick 5, clear 2.4, push 10, low 17, finish 0.5) | |
| `test/eval_region.py` | V2-8, V2-17, V2-18 평가(인도 전체, 절반, 폭 40 mm, 크레이터+블록, 실제 지도, 900 mm, 거친 지형) | |

### 고친 기존 파일 (함께 옮길 것)

| 파일 | 전 | 후 | 이유 |
| --- | --- | --- | --- |
| `paving_flatten/flatten_node.py` | `one()` 안에 로봇 실행 코드 | 실행 부분을 `do(n, act, area, text)`로 뺌. 내리기 직전에 부르는 빈 훅 `last_check(act, area)` 추가 | `region_node`가 같은 실행 코드를 쓰고, 벽 맞춤 뒤 블록 간격을 한 번 더 보게 함. v1 동작은 같음 |
| `paving_flatten/choose.py` | `gentle(z, act, p)`는 벽 4개 인도(`sim.Bed(z, WALLS, p)`)만 | `gentle(z, act, p, bed=...)`로 벽까지 넣은 인도를 받음. 기본값은 전과 같음 | v2는 블록과 목표 연석으로 넘침을 계산 |
| `setup.py` | | `config/robot.json`을 설치, 진입점 `flatten_region` 추가 | |

- v2 코드는 `region.py`, `flow.py`, `repair.py`, `region_node.py`, `config/robot.json`, `setup.py`, `flatten_node.py`, `choose.py`를 함께 옮겨야 돌아갑니다. `planner.py`, `sand_sim.py`, `site.py`, `height_map.py`는 바꾸지 않았습니다.

### 구현 중 바꾼 값과 이유

| 위치 | 전 | 후 | 이유와 근거 |
| --- | --- | --- | --- |
| `region.Robot.push`, `config/robot.json` | 12 mL | 10 mL | 실제 로봇이 쓰는 한도 `choose.GENTLE`과 맞춤. 시뮬레이션과 로봇이 다른 한도를 쓰면 고른 쓸기가 로봇에서 바뀜 |
| `repair.Job.next` | 고른 쓸기를 그대로 냄 | `choose.gentle`을 거친 쓸기를 냄 | 로봇에서 내리기 전 규칙(더 깊이 파여도 0.1 mL 넘게 넘치지 않게)과 시뮬레이션을 같게 함. 116번 중 4번만 날을 0.2~0.4 mm 올림 |
| `repair.lift` 옆 벽 기준 | 날을 5칸으로 나누지 않고 날 폭 평균 | 5칸으로 나눔 | 300개 중 105개가 12 mL를 넘던 것이 1개로 |
| `repair.lift` 앞 벽 | 없음 | 더미가 앞 벽과 날 사이에 들어가지 않으면 그 전에 멈춤 | 벽 끝까지 민 쓸기가 빠른 계산에서는 판정하지 않는 가장자리 칸에 자갈을 숨겼다가 정밀 계산에서 1~3.6 mL 넘쳐 모든 후보가 버려짐(5025번이 1번 쓰고 멈춘 원인) |
| `repair.OVER` (전 `LIP`) | 더미를 연석 윗면보다 1 mm 낮게 | 6 mm 높게까지 후보로 둠. 실제로 넘치는 양은 정밀 계산에서 1 mL를 10 mm로 셈 | 자갈이 연석보다 높이 쌓인 지형 14개: 1 mm 낮게 1/14, −3 mm 13/14(15번 안 4), 6 mm 높게 14/14(15번 안 9). 넘친 양 최대 0.97 mL(전체 쓸기의 합) |
| `repair.AGAIN` | 1 | 3 | 좋은 후보 둘레를 다시 뽑는 횟수. 연습 지형 42개 25 → 29개 합격 |
| `repair.Job` 쓸기 한도 | 구역마다 15번 | 15번 × max(구역 넓이 / (304 × 80 mm²), 1) | 넓은 구역도 같은 밀도로 |
| `region.Task.judge` 보충·제거량 | 24 mm 평균으로 셈 | 불합격 자리의 칸마다 셈 | V2-5에서 6% 적게 나옴 |
| `region.task` 좁은 틈 | 영역 밖 모든 좁은 틈을 넣음 | 영역에서 24 mm 안의 닿는 틈만 | 멀리 떨어진 블록 사이 틈이 영역에 들어감 |
| `region.Task` 띠 자리 | 연석 옆 첫 줄 | 날이 닿지 않는 한 칸 바로 옆 | 실제 지도가 잘못된 줄로 불합격 |
| `region.Robot.params` | `**more`를 그대로 `Params`에 넘김 | `replace`로 덮어씀 | `clear=NEAR`를 넘기면 이름이 겹쳐 노드가 멈춤(V2-7 시험에서 발견) |
| `repair.Job.next` 횟수 | 로봇이 못 한 쓸기 뒤에도 횟수를 셈 | 못 한 쓸기는 세지 않음 | 같은 시험에서 발견 |

- 시험해 보고 넣지 않은 것: 남은 일(흐름 × 거리)을 점수에 넣기. 쌍대값으로 어림하면 상관이 실제 지도에서 −0.4~1.0으로 흔들렸고, 정확히 풀어 넣어도 실제 지도 31장의 평균 쓸기가 6.26 → 6.65번으로 늘었습니다(`log/tune_20261226_102533`).

### 쓸기 한도를 25번으로 바꿈 (2026-12-27)

사용자 결정: 한도를 25번으로 바꾸고 남은 평가 2개를 이어서 돌린다("계속진행해").

| 위치 | 전 | 후 | 이유 |
| --- | --- | --- | --- |
| `ws_cobot2/src/paving_flatten/paving_flatten/repair.py`의 `LAST` | 15 | 25 | 아래 근거 |
| `ws_cobot2/src/paving_flatten/test/eval_region.py`의 사용법 설명 | `[--last 15]` | `[--last 25]` | 기본값은 `repair.LAST`를 따라가므로 설명만 맞춤 |
| `docs/parts/flatten/design-v2.md`의 결정 표, 전체 순서, 쓸기 고르기, 거절과 예외, V2-10 합격 기준 | 15번 | 25번 | 한도와 맞춤 |

- 근거(시뮬레이션): V2-8에서 합격하거나 부족량을 알린 지형이 인도 전체 74 → 96개, 절반 87 → 95개, 폭 40 mm 88 → 92개, 크레이터 + 블록 92 → 97개로 늘었습니다(각각 100개 중, 15번 안 → 25번 안).
- 근거(실제 로봇, v1): 2026-12-26 실기에서 최대 차이 12.90 mm인 지형을 15번(7번 + 8번) 쓸고 2.63 mm에 그쳤습니다(`flatten`의 `93d9fc8`, `docs/branches/flatten.md`).
- 비용: 한 영역에 최대 약 26분 걸립니다. 같은 실기의 15번, 15분 44초로 계산한 값입니다.
- 넓은 구역은 25번 × max(구역 넓이 / (304 × 80 mm²), 1)입니다. 노드 `flatten_region`과 시뮬레이션이 모두 `repair.LAST`를 씁니다.
- 바꾸지 않은 것: v1의 `flatten_node.LAST`는 15번 그대로입니다. 학습한 정책과 같은 값입니다.

### 합칠 때 고칠 것: `flatten`의 2026-12-26 변경 (아직 합치지 않음)

원격 `flatten`에 로봇 PC에서 올린 `31e87ff`(카메라 잡기, 파임 추정, 재파지 판정)와 `93d9fc8`(실기 기록)이 있습니다. 2026-12-27에 임시 폴더에서 `6fd2771`과 합쳐 보니 글자 충돌은 없지만, `flatten_region`이 가져오는 이름 3개가 없어져 시작하지 못합니다. 이름만 대조했고 실행하지는 않았습니다.

| `region_node.py` 위치 | 없어지는 이름 | `flatten`에서 바뀐 것 |
| --- | --- | --- |
| 15줄 `from .choose import DEPTH, cut_depth` | `choose.DEPTH` (3.2 mm) | 파임 추정을 0 mm에서 시작 |
| 16줄 `from .flatten_node import DEEP, NEAR, SURE, Refused` | `flatten_node.SURE` (3번), `flatten_node.DEEP` (2.5~3.8 mm) | 가상 관측 3번과 하한 2.5 mm를 없앰. 상한만 `MAX_DIG` 3.8 mm |

- `region_node.py`의 `loop()`에서 이 이름을 쓰는 `dig=DEPTH`, `[DEPTH] * SURE`, `np.clip(np.mean(depth), *DEEP)`도 `flatten_node.loop()`와 같은 방식으로 바꿔야 합니다.
- `flatten`에 새로 생긴 파라미터 `max_strokes`(1~15)는 `flatten_region`의 한도에 쓰이지 않습니다.
- 사용자가 로봇 PC의 `flatten` 작업이 끝났다고 확인한 뒤에 합칩니다.

### 검증

| 시험 | 결과 | 로그 |
| --- | --- | --- |
| 전체 시험 묶음 (ROS 환경, 도메인 87, 실제 연석 지도 3장과 실제 높이 지도 31장 포함) | 230개 통과, 8개 건너뜀(PyTorch 없음). v1 `test_flatten_node.py` 포함. 코드 지문 `ce3d8367e8b8` | `log/tests_20261226_135854/pytest_all.log` |
| `test_region_node.py` 첫 실행 | 10개 중 2개 실패: `Params` 이름 겹침, 못 한 쓸기 횟수 → 고친 뒤 통과 | 실행 출력 |
| 실제 지도 31장 (연습, 평균 높이를 목표로, 한도 25번) | 31/31 합격, 모두 15번 안, 평균 5.3번 (옛 `repair.py` 24/31) | `log/tune_20261226_112554`, 비교 기준 `log/baseline_relaxed_20261226_0053` |
| 연습 지형 42개 (번호 5000~5041, 거칠기 2~12 mm, 자갈 평균은 목표 ±0.5 mm) | 40/42 합격(15번 안 26, 20번 안 36). 넘친 양 최대 0.58 mL. 고치기 전(`log/dev_brim_20261226_085527`) 25/42 | `log/tune_20261226_112554` |

### 남은 일

- 최종 평가: V2-8(새 번호 지형 100개씩), V2-17(거친 지형 100개, 규칙 후보 뺀 것과 비교), V2-18(900 mm 인도 20개). `log/final_20261226_135935`에서 진행 중
- `flatten`의 2026-12-26 변경 합치기(위 '합칠 때 고칠 것')
- V2-7 토픽과 같은 `req_id` 처리(팀 합의 뒤), V2-9 두산 가상 로봇, V2-10~12 실제 로봇
- `log/`는 공개하지 않으므로 필요한 로그는 `flatten-log` 브랜치로 옮김

## 브랜치 관리

- `flatten`에서 만든 브랜치입니다. 시험을 통과하면 `flatten`에 합치고 지웁니다(2026-12-24 사용자 결정).
- 작업 폴더는 `cobot2_ws/C_1_flatten_v2`(git worktree)입니다. `C_1_second_project`에서는 `flatten`의 다른 작업이 진행 중이라 따로 열었습니다.

## 2026-12-28 · 쓸기 기본 속도 30 mm/s

브랜치 `flatten-v2` · 기준 `6fd2771e5a5e` · 사용자 요청에 따라 단일·연속·영역 쓸기의 기본 속도를 맞췄습니다.

- `ws_cobot2/src/paving_flatten/paving_flatten/stroke_node.py`의 `OneStroke.sweep`에서 `self.move(b, 10, rest)`의 10을 `self.sweep_speed`로 바꾸고 `OneStroke.sweep_speed = 30.0`을 추가했습니다. `flatten_node.py`의 `Flatten.sweep`에서 `self.move(ends[1], 10, rest)`도 같은 속성을 사용합니다. `region_node.py`의 `FlattenRegion`도 이 동작을 상속합니다.
- 변경 구간의 속도 10 → 30 mm/s, 기존 두 배 계산식으로 가속도 20 → 60 mm/s². 회전 없는 150 mm 이동의 제한시간은 35 → 15초입니다. 자갈 진입 2 mm/s, 상승 50 mm/s, 힘 변화 정지 기준(단일 30 N, 연속·영역 20 N)은 유지했습니다.
- 두 노드의 변경 및 [one-stroke.md](../parts/flatten/one-stroke.md)를 함께 옮기고 `paving_flatten`을 다시 빌드합니다.
- SWEEP-30 소스·설치본 비교 통과. ROS 2 시험용 서비스에서 F5-2·3, F15-1·4, 블록이 있는 영역 쓸기 5건 통과. 실기 접촉력·정지 거리·파고든 깊이는 미확인입니다. 로컬 기록 `C_1_flatten_repair/log/sweep_all_20261228_135430/C_1_flatten_v2/`의 `before.log`, `after.log`, `build.log`, `installed.log`, `ros_test.log`.

## 2026-12-28 · 영역 보수 요청당 최대 5회

기준 `flatten-v2`의 `a8a87fcf79b5`. 사용자가 지정한 5회 한도를 로봇과 시뮬레이션에 똑같이 적용합니다. 아래 코드 경로는 `ws_cobot2/src/paving_flatten/` 기준입니다.

| 위치 | 변경 전 | 변경 후와 이유 |
| --- | --- | --- |
| `paving_flatten/repair.py`의 `LAST`, `Job` | 구역마다 25회, 304 × 80 mm보다 넓으면 면적 비례 증가 | 요청 전체 5회. 구역 전환과 마지막 보완 때도 `used`를 유지합니다. `zone_start`로 실제 보완한 구역만 셉니다. 거절한 후보는 빼고 5회째 재측정에서 전체가 ±1.5 mm 안이면 `flat`, 초과하면 `limit`으로 끝냅니다. |
| `paving_flatten/region_node.py`의 `loop`, `begin` | 구역이 있는 경우에만 새 작업 생성 후 횟수 복사 | 인도 위치 변경 시 완료 횟수 `n`을 생성 시점에 넘겨 마지막 관측에서도 누적 한도를 지킵니다. |
| `test/eval_region.py`의 `--last` | 기본 25, 임의 정수 | 기본 5, 1~5만 허용해 평가에서도 같은 상한을 적용합니다. |
| `test/test_repair.py`, `test/test_region_node.py` | 요청 누적 한도 시험 없음 | V2-19에 두 구역, 거절 후 대체, 재계획, 경계값, 다섯 번째 재측정과 반납 시험 추가 |
| `docs/parts/flatten/design-v2.md`, `docs/branches/flatten-v2.md` | 25회 기준 | 현행 한도와 V2-10, V2-19, 변경 근거 및 시험 결과 기록. 기존 성적은 과거 설정으로 구분 |

위 7개 파일을 함께 옮기고 `paving_flatten`을 다시 빌드합니다. 일반 `flatten` 15회, 쓸기 속도 30 mm/s, 영역 바깥 80 mm까지의 자갈 활용, 요청과 응답 형식은 유지합니다.

V2-19의 단위 29건과 ROS 2 모의 11건이 통과했습니다. 미달 지형을 그대로 다시 입력하면 25회에서 5회로 줄고, 여섯 번째 경로는 생성하지 않습니다. 동일한 블록 옆 파임 6건의 합격 수는 6건에서 4건으로 줄었습니다. [설계 문서의 검증 결과](../parts/flatten/design-v2.md#v2-19-요청당-5회-검증-2026-12-28)에 수치와 한계를 기록했습니다.

로컬 근거는 `log/region5_20261228_1504/`의 `checks.md`, `before.log`, `final_probe.log`, `cli_bad.log`, `final_unit.log`, `final_ros.log`, `final_ros_runs/`, `final_build.log`, `final_install.log`, `compare.log`, `final_sim_results/`, `long_results/`입니다. 5회 설정의 전체 지형 평가와 두산 가상 로봇·실기·인수 검증은 남았습니다.

## 2026-12-28 · 한도 15회, 영역 평균 목표, 담금질

기준 `6c6276f`. 앞 절의 5회 한도를 대신합니다. 코드 경로는 `ws_cobot2/src/paving_flatten/` 기준입니다.

| 위치 | 변경 전 | 변경 후와 이유 |
| --- | --- | --- |
| `paving_flatten/repair.py`의 `LAST` | 5 | 15. 사용자 요청. 옛 기록에서 인도 전체는 5회 안 합격이 12/100, 15회 안이 74/100 |
| `paving_flatten/region.py`의 `DEPTH`, `request`, 새 `goal` | d가 없으면 7.5 mm | `DEPTH` 삭제. d가 없으면 `None`을 돌려주고 `goal`이 영역 평균을 목표로 정함. d가 있으면 연석 윗면 − d |
| `paving_flatten/region_node.py`의 `goal`, 답 | 목표 = 연석 윗면 − d | 첫 지도에서 한 번만 정해 인도 위치를 다시 재도 유지. 답에 `target_from`(`region_mean` 또는 `d`)과 `method` 추가. d가 없으면 답의 `d`는 `null` |
| `paving_flatten/region_node.py`의 파라미터 `method` | 없음 | `anneal`(기본) 또는 `greedy`. 다른 값은 거절 |
| 새 `paving_flatten/route.py` | 없음 | 담금질. `AHEAD` 5, `CHAINS` 4, `STEPS` 24, `COST` 1.5. 날 0/90°, 한 축 이동만 |
| `paving_flatten/repair.py`의 `Job(anneal=)`, 명령줄 `--greedy` | 한 번씩 고르기만 | 담금질 선택과 남은 순서 이어 쓰기 |
| `test/eval_region.py` | `--last` 1~5, 목표는 지형의 값 | `--last` 1~15, 기본 목표는 영역 평균. `--greedy`, `--given`(지형의 값) 추가 |
| 새 `test/test_route.py`, `test/test_region.py`, `test/test_repair.py`, `test/test_region_node.py` | 5회 기준 | V2-19를 15회로, V2-20·V2-21 추가 |
| `docs/parts/flatten/design-v2.md` | 5회, d 7.5 mm | 위 내용과 결과 |

위 파일을 모두 함께 옮기고 `paving_flatten`을 다시 빌드합니다. 답에 키가 늘고 `d`가 `null`일 수 있으므로, 토픽으로 붙일 때 HMI 담당과 맞춥니다. 일반 `flatten`은 바꾸지 않았습니다.

남은 일: V2-20 최종 비교(담금질과 `greedy`), 실제 로봇 시험. 결과와 로컬 기록은 [설계 문서](../parts/flatten/design-v2.md#한도-15회와-영역-평균-목표-2026-12-28)에 있습니다.

## 2026-12-28 · 경로 전체를 고르고 끝까지 쓴 뒤 찍기

기준은 앞 절과 같은 `6c6276f`(커밋 전 변경을 이어서 함). 사용자 결정: 시뮬레이션에서 경로 전체(최대 15회)를 고르고, 한 번 찍고 끝까지 쓴다. 불합격이면 남은 횟수로 다시 고른다. 가정은 v1 `robust`처럼 여러 자갈 성질의 평균이다. 코드 경로는 `ws_cobot2/src/paving_flatten/` 기준입니다.

| 위치 | 변경 전 | 변경 후와 이유 |
| --- | --- | --- |
| `paving_flatten/route.py` | `choose`: 앞으로 5번(`AHEAD`)을 담금질, 첫 쓸기만 내고 다시 찍음. 자갈 성질 하나 | `plan`: 남은 횟수 전체 경로. `CASES` 12조건(v1 `robust.CASES`와 같은 폭) 평균 점수. `greedy`는 `repair.search`로 6개(`LOOK`) 추려 12조건으로 붙이기, `anneal`은 그 경로에서 48번(`STEPS`) 담금질. `AHEAD`, `CHAINS` 삭제 |
| `paving_flatten/repair.py`의 `Job` | `anneal=` dict, 쓸기마다 다시 고름 | `method=`, `workers=`, `steps=`. 고른 경로를 `queue`에 두고, 남은 동안 지도를 보지 않고 낸다(`waiting`). 못 한 쓸기가 생기면 그 자리에서 다시 고른다 |
| `paving_flatten/repair.py`의 `run` | 쓸 때마다 찍고 파임을 고침 | 경로를 끝까지 쓴 뒤에만 찍음. 한 번만 쓰고 찍었을 때만 파임을 고침. 단계 기록에 `looked` 추가 |
| `paving_flatten/region_node.py`의 `loop` | 쓸 때마다 촬영 자리로 돌아가 찍음 | 경로가 남으면 예상 지도로 다음 쓸기를 확인하고 바로 다음 시작점 위로 감(v1 `robust`와 같음). 벽 간격 측정은 그대로 |
| `test/eval_region.py` | `anneal=` | `method=`. 결과에 `looks`(찍은 수) 추가 |
| `test/test_route.py`, `test/test_repair.py`, `test/test_region_node.py` | V2-20 | V2-22 추가. 모의 시험은 조건 3개로 줄여 시간을 줄임 |

함께 옮길 것: 위 파일과 앞 절의 파일 전부, `docs/parts/flatten/design-v2.md`. 요청·응답 형식은 앞 절과 같습니다. 일반 `flatten`은 바꾸지 않았습니다.

남은 일: 담금질과 greedy의 넓은 비교(V2-20), 실제 로봇 시험. 경로 사이에 찍지 않으므로 사람 손이나 물체가 들어와도 다음 경로 전까지 알 수 없습니다.

## 2026-12-28 · 60초 담금질과 계산 장치 (GPU, 없으면 C)

앞 절에 이어 커밋 전 변경입니다. 사용자 요청: 담금질을 협동1처럼 시간으로 끝내고 더 많이 돌린다. GPU가 있으면 GPU, 없으면 C. 코드 경로는 `ws_cobot2/src/paving_flatten/` 기준입니다.

| 위치 | 변경 전 | 변경 후와 이유 |
| --- | --- | --- |
| `paving_flatten/route.py`의 담금질 | 48번(`STEPS`), 바꿀 때마다 12조건 정밀 계산 | 60초(`SECONDS`) 동안 빠른 계산으로 32개(GPU 256개)씩 견주고, 끝나면 좋은 경로 3개(`KEEP`)만 정밀 계산으로 다시 잼. `Fast`, `_chain` 추가. `STEPS`, `TRY`, `MOVE`와 정밀 계산으로 바꾸던 `fresh`·`tweak`·`propose` 삭제 |
| `paving_flatten/route.py`의 `COST`, `MISS` | 1.5, 3.0 | 0.5, 20.0. 60초 담금질이 쓸기를 줄이려 예상 최대 차이 1.55 mm(합격선 1.5 mm 초과) 경로를 골랐다 |
| `paving_flatten/route.py`의 받아들이기 | 묶음에서 가장 좋은 것만 견줌 → 나빠지는 변경을 한 번도 받지 않음(`uphill` 0) | 묶음에서 온도에 따라 하나를 뽑아 견줌 |
| 새 `paving_flatten/fast.py` | 없음 | 계산 장치 고르기 `pick`(auto: cuda → c → numpy)과 `Engine`(조건별 쓸기와 점수) |
| 새 `paving_flatten/sweep.c` | 없음 | `sand_sim._push`와 `Planner.rate`(점수)의 C 판. 처음 쓸 때 `gcc -O3 -march=native -ffp-contract=off`로 컴파일 |
| `setup.py` | 파이썬 파일만 설치 | `package_data`에 `*.c` (설치본에도 `sweep.c`가 들어가야 컴파일할 수 있음) |
| `paving_flatten/region_node.py` | 장치 선택 없음 | 파라미터 `device`(기본 `auto`), 시작할 때 고른 장치를 기록 |
| `paving_flatten/repair.py`의 `Job`, `test/eval_region.py` | — | `seconds`, `device` 전달. 평가 도구에 `--seconds`, `--workers`, `--device` |
| 새 `test/test_fast.py`, `test/test_route.py`, `test/test_region_node.py`, `test/test_repair.py` | — | V2-23 추가, 담금질 시험을 시간 기준으로. `test_repair.py`는 담금질을 2초로 줄여 쓸기 순서만 봄 |

함께 옮길 것: 위 파일 전부와 앞 두 절의 파일, `docs/parts/flatten/design-v2.md`. GPU를 쓰려면 그 PC에 CUDA판 torch가 있어야 합니다. C를 쓰려면 gcc가 있어야 합니다. 둘 다 없으면 numpy로 돌고 느립니다.

남은 일: 4060 PC에서 GPU 속도 측정, 담금질과 greedy의 넓은 비교(V2-20), 실제 로봇 시험. 결과는 [설계 문서](../parts/flatten/design-v2.md#한도-15회와-영역-평균-목표-2026-12-28)에 있습니다.

## 실기에서 나온 문제 고치기 (2026-12-28~29)

기준 `c964fbc`. 12-29 실기에 쓴 코드를 그대로 올립니다.

| 항목 | 변경 전 | 변경 후와 이유 |
| --- | --- | --- |
| `repair.LAST`, `EVERY` | 15회, 경로를 끝까지 씀 | 10회, 5회마다 다시 찍음. 사용자 결정 |
| `repair.PASS` | 1.5 mm | 2.0 mm. 사용자 결정 |
| `repair.FINE`, `THIN` | 처음 3.2 mm, 뒤에 고침 | 2.9 mm. 1.5 mL 미만을 미는 쓸기는 2.5 mm로 보고 날을 0.4 mm 낮춤 |
| 벽 간격을 못 잴 때 | 쓸기 취소 | 앞에서 잰 벽(`gap_node.again`, `rim.py`)이나 절대좌표(`flatten_node.FIXED`)로 내림 |
| 날 기울기 | 사진으로 잼 | -4도로 고정(`blade.TILT`). 끝 벽 그늘에서 잘못 나옴 |
| 스크래퍼 다시 쥐기 | 5도 넘게 돌면 다시 쥠 | 다시 쥐지 않음. 사용자 결정 |
| 날 내리는 속도 | 2 mm/s | 10 mm/s(`flatten_node.DOWN`) |
| `camera_pick.TOUCH`, `grasp.SEEN` | 5 N, 임시값 | 15 N, 실측 10회의 중앙값 |

함께 옮길 것: `paving_flatten/`의 바뀐 파일과 새 파일 `rim.py`.

검증: 아래쪽 인도 실기 4번 중 2번 합격(8.19 → 2.99, 3.02 → 1.89 합격, 9.00 → 2.67, 2.17 → 1.80 mm 합격). 전체 시험은 돌리지 않았습니다.

남은 문제: 얇은 쓸기를 낮추는 규칙이 길이 방향에도 걸려 더미가 생길 수 있고(2.17 → 6.79 mm로 나빠진 적 있음), 먼 쪽 끝 벽 옆이 약 2 mm 낮게 남습니다. 두 가지는 `v2-통합용`에서 고쳤습니다. `test_camera_pick.py`의 전체 순서 시험은 없앤 알림 문구를 기대해 실패합니다. `design-v2.md`의 한도와 합격 기준은 아직 이전 값입니다.
