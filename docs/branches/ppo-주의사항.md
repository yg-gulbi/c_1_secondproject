# ppo-통합용 · 합칠 때 주의사항

`ppo-통합용`을 다른 통합본과 합치는 팀원이 보는 문서입니다. 고정한 값의 목록은 [ppo-고정항목.md](ppo-고정항목.md)에 있습니다.

**합친 뒤에도 이래야 합니다:** 인도 전체 쓸기는 PPO, 블록을 놓다가 그 자리만 고르기는 v2, HMI "부분 보수"는 보수 파트 코드.

## 1. 어느 브랜치와 합치나

2026-12-30에 충돌만 계산해 본 결과입니다. 실제로 합치지는 않았습니다.

| 합칠 브랜치 | 결과 |
| --- | --- |
| `jhkzzinzzinmak`, `CHAN` (`a7eca9d`) | 충돌 없음 |
| `v2-통합용` (`48f9812`) | 6개 파일 충돌. PPO 때문인 것은 2개 (아래 2번) |
| `flatten-v1` | **합치지 않습니다.** 필요한 PPO 코드는 이미 `ppo_sweep/`에 있고, 합치면 v2 파일이 PPO용으로 바뀔 수 있습니다 |

## 2. `v2-통합용`과 충돌하는 파일

아래 경로는 모두 `ws_cobot2/src/paving_flatten/` 안입니다.

| 파일 | 원인 | 푸는 법 |
| --- | --- | --- |
| `paving_flatten/serve_node.py` | PPO | **양쪽 다 남김.** `from .ppo_node import FlattenPPO, whole` 줄이 꼭 있어야 함 |
| `config/areas.json` | PPO | **양쪽 다 남김.** `upper`의 `"ppo": {...}` 줄을 지우지 않음 |
| `paving_flatten/region_node.py`, `paving_flatten/repair.py`, `test/test_region_node.py`, `test/test_repair.py` | v2끼리의 차이. PPO가 없어도 `jhkzzinzzinmak`과 충돌함 | v2 담당이 정함 |

`serve_node.py`는 합친 뒤 이 부분이 그대로 있어야 합니다. 없으면 오류 없이 전체 쓸기가 v2로 돌아갑니다.

```python
if self.method == "ppo" and whole(d):
    node = FlattenPPO(d)
else:
    node = FlattenRegion()
    node.asked = d
node.each, node.tell = False, tell
```

## 3. 하면 안 되는 것

- **`ppo_sweep/`를 바깥 파일과 합치거나 중복이라고 지우지 않습니다.** `flatten_node.py`, `stroke_node.py`, `height_map.py` 등은 이름만 같고 내용이 다릅니다.
- **v2에서 고친 것을 `ppo_sweep/`에 옮기지 않습니다.** 합격한 실기와 다른 쓸기가 됩니다.
- `ppo_node.py`의 `SAME`을 launch나 v2 값에 맞추지 않습니다.
- `areas.json`의 `ppo` 값과 v2의 `bed`, `view`를 하나로 합치지 않습니다. 서로 다른 것이 맞습니다.
- `models/ppo_sweep.pt`와 `setup.py`에서 이 파일을 설치하는 줄을 빼지 않습니다. 빠지면 PPO가 움직이지 않습니다.

## 4. 바꾸면 PPO도 같이 바뀌는 것

`ppo_sweep/` 밖에 있지만 PPO가 쓰는 것입니다. 바꿔야 하면 평탄화 담당에게 먼저 알립니다.

| 무엇 | PPO에 미치는 영향 |
| --- | --- |
| HMI의 전체 쓸기 요청 형식 | `region`, `exclude`, `d`를 넣으면 PPO 대신 v2가 돕니다. 지금처럼 `area`(와 `last`)만 보내야 합니다 |
| `region_node.py`의 `SAID`, `stroke_node.py`의 `Halted`와 `execute` | PPO가 가져다 씁니다. 이름을 바꾸거나 지우면 평탄화 노드가 켜지지 않거나 정지가 안 됩니다 |
| `paving.launch.py`의 `blade_side`, `handeye` | PPO와 v2가 함께 씁니다. `find`, `pick`은 v2만 씁니다 |
| `config/site.json` | 인도 크기. PPO와 v2가 함께 씁니다 |

HMI에서 정한 쓸기 횟수(`last`)는 PPO에 적용되지 않습니다. 합격할 때까지 최대 15회이고, 일부러 그렇게 했습니다.

## 5. 합친 뒤 확인

저장소 폴더에서 합니다. 로봇은 움직이지 않습니다.

PPO 파일이 그대로인지 봅니다. **아무것도 나오지 않아야 합니다.**

```bash
git diff --stat origin/ppo-통합용 HEAD -- ws_cobot2/src/paving_flatten/paving_flatten/ppo_sweep \
  ws_cobot2/src/paving_flatten/paving_flatten/ppo_node.py ws_cobot2/src/paving_flatten/models
```

빌드하고 가상 로봇으로 시험합니다. 6개가 통과해야 합니다. `ROS_DOMAIN_ID=87`은 실제 로봇과 섞이지 않게 하는 값이므로 빼지 않습니다.

```bash
source /opt/ros/jazzy/setup.bash && source ~/cobot2_ws/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
cd ws_cobot2 && colcon build && source install/setup.bash
cd src/paving_flatten/test && python3 -m pytest -q test_ppo_node.py
```

- 전부 건너뛰었다고(skipped) 나오면 `python3`에 PyTorch가 없는 것입니다. 통과가 아닙니다.
- `test_serve_node.py`의 양쪽 인도 시험(v2)과 `paving_hmi`의 `test_widgets_paint`는 합치기 전부터 실패합니다.

이 통합본은 **아직 실제 로봇으로 돌려 보지 않았습니다.** 합친 뒤 첫 실기는 비상정지에 손을 두고 아래쪽, 위쪽, 양쪽 순서로 합니다.
