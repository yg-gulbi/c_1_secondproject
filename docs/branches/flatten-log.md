# flatten-log · 평탄화 실행 로그

2026-12-24 · 기준 브랜치 `flatten` (코드와 문서 포함)

| 항목 | 이전 | 현재 | 이유 |
| --- | --- | --- | --- |
| `flatten_log/` | 없음. 로그는 한 컴퓨터의 `~/cobot2_ws/log`에만 있음 | 2026-12-23~24 평탄화 로그 | 다른 컴퓨터에서도 작업하기 위함(사용자 요청) |

## 다른 컴퓨터에서 쓰기

ROS 2 Jazzy와 `dsr_msgs2`, `onrobot_rg_msgs`가 있는 환경에서 저장소 폴더를 기준으로 실행합니다.

```bash
git fetch origin && git switch flatten-log
cd ws_cobot2 && colcon build --packages-select paving_flatten && source install/setup.bash
python3 -m paving_flatten.evaluate --out ../flatten_log/<새 폴더> --height 19 27 --dig 0.5 2.5 --repose 26 38 --rescan --modes full --n 100 --jobs 8
```

- 문서의 `log/<폴더>`는 `flatten_log/<폴더>`입니다. 로그 안의 스크립트에는 `/home/yg-gulbi/cobot2_ws/...` 경로가 적혀 있어, 다시 돌리려면 그 경로를 바꿔야 합니다.
- 실제 자갈 지형은 `flatten_log/live_height_20261223_204703/bed_map.npz`입니다.
- 카메라 보정 행렬은 없습니다. `jhk` 또는 `CHAN` 브랜치의 `T_gripper2camera.npy`를 씁니다.
- 새 로그는 `.gitignore`에 걸리므로 `git add -f`로 넣습니다.

## 뺀 것

- 빌드 출력(환경 변수가 적혀 있음), 노트북 연결 점검 기록, 이름과 개인 링크가 든 연표, 손이 찍힌 사진 1장
- 가상 로봇에서 만든 원본 점 `raw.npz` 21개(157 MB). 원래 컴퓨터에만 있음
