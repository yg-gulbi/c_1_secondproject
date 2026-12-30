# ppo-통합용 · 쓰기 전 주의사항

이 브랜치를 받아 HMI로 평탄화를 돌리는 팀원이 보는 문서입니다. 값과 파일 목록은 [ppo-고정항목.md](ppo-고정항목.md)에 있습니다.

> **이 통합본으로는 아직 실제 로봇을 돌려 보지 않았습니다.** 2026-12-30에 합격한 실기는 합치기 전 코드로 했습니다. 처음에는 비상정지에 손을 두고 **아래쪽 인도만** 돌리세요. 그다음 위쪽, 마지막에 양쪽 순서로 합니다.

## 1. 무엇이 달라졌나

| HMI에서 하는 일 | 도는 코드 |
| --- | --- |
| 바닥 평탄화 (아래쪽, 위쪽, 양쪽) | **PPO** (전에는 v2) |
| 블록을 놓다가 그 자리만 고르기 | v2 (그대로) |
| 부분 보수 (로봇) | 보수 파트 코드 (그대로) |

- **HMI에서 정한 쓸기 횟수는 PPO에 적용되지 않습니다.** 3회로 정해도 합격할 때까지 최대 15회 씁니다. 중간에 멈추려면 HMI의 정지를 누릅니다.
- 터미널에서 `flatten_region`으로 돌리면 인도 전체라도 v2입니다. PPO는 `flatten_serve`(HMI)로만 돕니다.

## 2. 처음 받았을 때

저장소 폴더에서 새 터미널로 합니다. 로봇은 움직이지 않습니다.

```bash
git fetch origin && git switch ppo-통합용
source /opt/ros/jazzy/setup.bash
source ~/cobot2_ws/install/setup.bash
cd ws_cobot2 && colcon build && source install/setup.bash
python3 -c "import torch; print(torch.__version__)"
```

- 마지막 줄에서 오류가 나면 PyTorch를 설치해야 합니다. GPU는 없어도 됩니다.
- PyTorch가 없으면 전체 쓸기는 로봇을 움직이지 않고 HMI에 이유를 띄웁니다. v2로 저절로 바뀌지는 않습니다.
- HMI가 켜져 있었다면 껐다 켭니다. 그전에는 옛 코드가 돕니다.

## 3. 돌리기 전에 볼 것

- [ ] 그리퍼가 비어 있다.
- [ ] 스크래퍼가 받침에 꽂혀 있다.
- [ ] 쓸 인도에 블록, 공구, 손이 없다. **PPO는 블록을 피하지 않습니다.** 블록이 놓인 인도에는 전체 쓸기를 하지 않습니다.
- [ ] 로봇, 카메라, 인도, 스크래퍼 받침을 옮기지 않았다. 옮겼으면 돌리지 말고 평탄화 담당에게 알립니다.
- [ ] 위쪽만 할 때도 로봇이 아래쪽으로 가서 스크래퍼를 집고 돌아옵니다. 양쪽 모두 비워 둡니다.

## 4. 돌리기

**먼저 기본 촬영 자세로 보냅니다. 로봇이 실제로 움직입니다.** 로봇과 카메라(bringup)가 켜져 있어야 합니다. 아래쪽 촬영 자세로 가서 높이만 재고 끝납니다.

```bash
echo '{"kind": "check", "area": "lower"}' > /tmp/check_lower.json
ros2 run paving_flatten flatten_region --ros-args -p request:=/tmp/check_lower.json -p go:=true -p each:=false \
  -p handeye:=$(ros2 pkg prefix --share paving_vision)/config/T_gripper2camera.npy
```

도착했는지 봅니다. 조회만 하며 움직이지 않습니다. `[-21.4, 37.0, 26.9, 0.3, 116.1, -21.1]`에 가까우면 됩니다.

```bash
ros2 service call /dsr01/dsr_controller2/aux_control/get_current_posj dsr_msgs2/srv/GetCurrentPosj
```

HMI를 켭니다. 켤 때는 평탄화가 움직이지 않고, HMI에서 평탄화를 시작하면 **로봇이 실제로 움직입니다.**

```bash
ros2 launch paving_hmi paving.launch.py real_robot:=true
```

## 5. 문제가 생기면

| 상황 | 할 일 |
| --- | --- |
| 위험해 보임 | 비상정지를 누름 |
| 정지를 눌렀거나 힘 때문에 멈춤 | 로봇은 그 자리에 서 있습니다. 스크래퍼를 쥐고 있으면 손으로 받치고 뺀 뒤 HMI를 껐다 켭니다. 다시 켜기 전에는 평탄화 요청을 받지 않습니다 |
| "PPO 를 쓸 수 없어 움직이지 않음" | 2번의 PyTorch 확인부터 다시 |
| "60초 동안 지도를 쓸 수 없음" | 인도 위의 손이나 물건을 치우고 다시 |
| "쓸기 횟수를 다 씀" | 15회 안에 합격하지 못함. 표면을 보고 다시 돌릴지 정함 |
| PPO 대신 v2로 돌리고 싶음 | HMI를 끄고 `paving.launch.py`의 `flatten_serve` 설정에 `"method": "v2"`를 넣은 뒤 다시 빌드 |

## 6. 결과를 볼 때

- 합격해도 벽 옆 끝과 구석에 3 mm 가까이 낮은 곳이 남을 수 있습니다. 합격 계산은 벽 옆 4 mm를 보지 않으므로 눈으로 확인합니다.
- 실행 기록은 `~/c1_logs/flatten/` 아래에 시각별로 남습니다. 실패해도 지우지 마세요. 공개 저장소에는 올리지 않습니다.

## 7. 합치거나 고칠 때

- `ppo_sweep/` 폴더에는 v2와 이름만 같고 내용이 다른 파일이 있습니다. 서로 덮어쓰지 않습니다.
- 전체 쓸기 요청에 영역 좌표(`region`)나 높이(`d`)를 넣으면 PPO가 아니라 v2가 돕니다.
- 고정한 값을 바꾸면 합격한 실기와 다른 쓸기가 됩니다. 바꾸기 전에 평탄화 담당에게 알립니다.
