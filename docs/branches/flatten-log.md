# flatten-log · 평탄화 실행 로그

2026-12-24 · `flatten`의 코드와 문서에 `flatten_log/`를 더한 브랜치입니다. 평탄화 로그는 모두 여기에 둡니다.

## 변경 기록

### 2026-12-26 스크래퍼 평탄화

기준 `flatten-log`의 `01d462d`에 [실기 요약과 비식별 측정표·그래프](../../flatten_log/c1_logs/20261226-review/report.md)를 추가했습니다. 코드 변경은 `flatten`의 `31e87ff`, 실기와 판정 문서는 `93d9fc8`에 있습니다. 이 브랜치의 실행 코드는 그대로입니다.

F7-1 합격, F7-3 변형 4회차 중단, F11-2 확정 안 함. 실기 7회와 이어진 8회, 별도 4회의 조건과 중단 원인을 구분했습니다. 새 자료에는 원본 영상·사진, 로봇 원본 로그, 절대 경로, 개인 설정, 빌드 출력을 넣지 않았습니다.

### 2026-12-24 초기 로그

| 항목 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `flatten_log/` | 없음. 로그는 한 컴퓨터의 `~/cobot2_ws/log`에만 있음 | 2026-12-23~24 평탄화 로그 | 다른 컴퓨터에서도 작업하기 위함(사용자 요청) |
| 코드와 문서 | 12-24 11:54의 `flatten` | PPO까지 합친 `flatten` `8cecc41` | 코드와 로그를 맞춤 |
| `c1_logs`, `ppo_server`, `real_vs_sim_20261224`, `work_20261224` | `flatten-ppo-log` `8924493` | 이 브랜치. 파일은 그대로 | 로그를 하나로 모음(사용자 결정) |
| 아래 표에서 "실험 PC"라고 적은 폴더 9개 | 실험 PC의 `~/cobot2_ws/log/`에만 있음 | 이 브랜치 | 문서가 가리키는 로그를 어디서나 볼 수 있게 함 |
| `docs/branches/flatten-ppo-log.md` | `flatten-ppo-log`의 설명 | 삭제. 내용은 이 문서에 합침 | 로그 설명을 한 곳에 둠 |

## 들어 있는 것

| 폴더 (`flatten_log/`) | 원래 위치 | 내용 |
| --- | --- | --- |
| `flatten_f1_*` ~ `flatten_f5_*`, `live_height_*`, `criterion_*`, `emulator_*` | `log/` | 높이 지도, 쓸기 시뮬레이션, 합격 기준, 가상 로봇 시험 |
| `real_stroke_20261224_104501` | `log/` | 실제 로봇으로 쓴 4번 |
| `c1_logs` | PPO를 실행한 컴퓨터의 `~/c1_logs/` | 실기 결과(`flatten`, `one_stroke`, `measure_gap`, `real_ppo` 등), 학습한 정책(`real_ppo/ppo_best.pt`), 카메라 보정 행렬 |
| `ppo_server` | 같은 컴퓨터의 `log/` | 모방학습·PPO 학습 기록, 모델(`.pt`), 시험 결과 |
| `real_vs_sim_20261224` | 같은 컴퓨터의 `log/` | 실기와 시뮬레이션 비교 |
| `work_20261224` | 같은 컴퓨터의 작업 폴더 | 속도 측정, 시험용 코드 사본(`rl_try`), `flatten` 노드 초안. 정본은 `ws_cobot2/src/paving_flatten` |
| `live_check_20261223_190353` | 실험 PC | 카메라로 높이를 잰 첫 확인 |
| `sim_fit_20261224_1110` | 실험 PC | 실제 쓸기 4번에 시뮬레이션 값을 맞춘 계산 |
| `adapt_20261224_1225` | 실험 PC | 시작값이 틀려도 쓸면서 고칠 수 있는지 본 시뮬레이션 |
| `rl_sim_20261224_1330`, `rl_first_20261224_1410`, `ppo_code_20261224_1445` | 실험 PC | 학습용 시뮬레이션, 지금 방식의 기록 700개와 첫 신경망, PPO 코드 시험 |
| `lower_test_20261224_1553` | 실험 PC | 날을 5 mm만 내리는 `lower_test`. 가상 로봇 |
| `grasp_build_20261224` | 실험 PC | 스크래퍼를 찾아 잡는 `pick_test`. 가상 로봇 |
| `flatten_merge_20261224` | 실험 PC | `flatten`과 `flatten-ppo` 병합 시험. 실기 입력 다시 넣기, 실제 사진 비교, 가상 로봇 |

`rl_first_20261224_1410/half`는 `play0`의 파일을 가리키는 링크입니다. 다른 컴퓨터에서도 열리도록 절대 경로를 상대 경로로 바꿨습니다.

## 다른 컴퓨터에서 쓰기

ROS 2 Jazzy와 `dsr_msgs2`, `onrobot_rg_msgs`가 있는 환경에서 저장소 폴더를 기준으로 실행합니다.

```bash
git fetch origin && git switch flatten-log
cd ws_cobot2 && colcon build --packages-select paving_flatten && source install/setup.bash
python3 -m paving_flatten.evaluate --out ../flatten_log/<새 폴더> --height 19 27 --dig 0.5 2.5 --repose 26 38 --rescan --modes full --n 100 --jobs 8
```

- 문서의 `log/<폴더>`는 `flatten_log/<폴더>`입니다. 로그 안의 스크립트에는 원래 컴퓨터의 절대 경로가 적혀 있어, 다시 돌리려면 그 경로를 바꿔야 합니다.
- 실제 자갈 지형은 `flatten_log/live_height_20261223_204703/bed_map.npz`입니다.
- PPO 실기에 쓴 카메라 보정 행렬은 `flatten_log/c1_logs/T_gripper2camera.npy`입니다.
- 로그가 필요 없으면 `git clone --single-branch -b flatten <저장소 주소>`로 받습니다. 그냥 `git clone`하면 로그까지 모두 받습니다.

## 로그를 더할 때

- 코드는 여기서 고치지 않습니다. `flatten`에서 고친 뒤 이 브랜치에 합칩니다. 반대 방향으로는 합치지 않습니다.
- 새 로그는 `.gitignore`에 걸리므로 `git add -f`로 넣습니다.
- 올리기 전에 아래에 적은 종류가 섞이지 않았는지 확인합니다.

## 뺀 것

- 빌드 출력(환경 변수가 적혀 있음), 노트북 연결 점검 기록(`laptop_check_20261224_0945`), 이름과 개인 링크가 든 연표, 손이 찍힌 사진 1장
- 홈 폴더 목록과 내부 IP가 든 `session_prep/commands.log`, `session_prep/ping_10min.txt`
- 가상환경, 파이썬 캐시, `.pid`
- 가상 로봇에서 만든 원본 점 `raw.npz` 64개(276 MB). 원래 컴퓨터에만 있었고 2026-12-25에 지웠습니다(사용자 승인). 가상 시험을 다시 돌리면 새로 생깁니다
- `flatten` 문서에 나오지 않는 실험 PC의 로그: `critical_20261224`, `dir_region_20261224_172253`, `force30_20261224`, `gpu_time_20261224`, `grasp_design_20261224_1715`, `left_example_20261224_1606`, `live_watch_20261223`, `lower_test_real_20261224_1702`, `ppo_params_20261224_1602`, `scraper_check_20261223_222417`, `wifi_check_20261224`
- `repair_20261224_172822`: `flatten-repair`의 로그. 그 브랜치를 `flatten`에 합칠 때 함께 올림
