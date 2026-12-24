# flatten-ppo-log · PPO 평탄화 실행 로그

2026-12-24 · 기준 브랜치 `flatten-ppo` (`35bebc2`, 코드와 문서 포함)

| 항목 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `flatten_log/` | 없음. 로그는 실행한 컴퓨터에만 있음 | 2026-12-23~24 학습·실기 로그 | 로그까지 모두 올려 달라는 사용자 요청 |

## 들어 있는 것

| 폴더 | 원래 위치 | 내용 |
| --- | --- | --- |
| `flatten_log/c1_logs/` | `~/c1_logs/` | 실기 실행 결과(`flatten`, `one_stroke`, `measure_gap`, `real_ppo` 등)와 카메라 보정 행렬 |
| `flatten_log/ppo_server/` | `log/ppo_server/` | 모방학습·PPO 학습 기록, 모델(`.pt`), 시험 결과 |
| `flatten_log/real_vs_sim_20261224/` | `log/real_vs_sim_20261224/` | 실기와 시뮬레이션 비교 |
| `flatten_log/work_20261224/` | 저장소 밖 작업 폴더 | 속도 측정 스크립트, 시험용 코드 사본(`rl_try`), flatten 노드 초안. 정본은 `ws_cobot2/src/paving_flatten` |

- 로그 안의 스크립트에는 원래 컴퓨터의 절대 경로가 적혀 있어, 다시 돌리려면 바꿔야 합니다.
- 용량이 약 800 MB이므로 코드 브랜치에 병합하지 않습니다.
- 새 로그는 `.gitignore`에 걸리므로 `git add -f`로 넣습니다.

## 뺀 것

- 홈 폴더 목록과 내부 IP가 든 `session_prep/commands.log`, `session_prep/ping_10min.txt`
- 가상환경, 파이썬 캐시, `.pid`, colcon 빌드 출력
