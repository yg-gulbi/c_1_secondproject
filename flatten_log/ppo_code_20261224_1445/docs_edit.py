# 문서 고치기. 바꿀 문장이 정확히 한 번 있을 때만 바꾼다
from datetime import datetime
print('시작', datetime.now())
def edit(f, pairs):
    s = open(f).read()
    for a, b in pairs:
        assert s.count(a) == 1, (f, s.count(a), a[:80])
        s = s.replace(a, b)
    open(f, 'w').write(s); print(f, len(pairs), '곳')
edit('docs/parts/flatten/learning.md', [
 ('**코드만 만들었고 PPO 학습은 아직 하지 않았습니다**(사용자 지시).', '**코드만 만들었고 모방학습과 PPO 학습은 아직 하지 않았습니다**(사용자 지시).'),
 ('중 95개 이상 합격하고, 쓸기 횟수 평균이 지금 방식보다 적음 | 지금 방식은 88 / 100, 쓸기 중앙값 9번 |', '중 95개 이상 합격하고, 쓸기 횟수 중앙값이 지금 방식보다 적음 | 지금 방식은 88 / 100, 쓸기 중앙값 9번 (합격하지 못한 지형을 15번으로 친 평균은 9.57번) |'),
 ('이 신경망이 조금 틀려도 줄어든 만큼의 합은 처음과 끝에서만 정해지므로 목표가 바뀌지는 않습니다.', '줄어든 만큼의 합은 처음과 끝에서만 정해지므로, 이 신경망이 중간에 조금 틀려도 목표는 바뀌지 않습니다. 합격하지 못하고 끝나면 그때 남은 횟수만큼 더 낮은 점수가 됩니다.'),
 ('인도를 38×10칸(약 8 mm)으로 나눠 고릅니다.', '인도를 8 mm 칸 38×10개로 나눠 고릅니다.'),
 ('GPU 서버에서 돌립니다. ROS는 필요 없고 numpy, scipy, matplotlib, PyTorch가 필요합니다. `ws_cobot2/src/paving_flatten`에서 실행합니다.',
  'GPU 서버에서 돌립니다. ROS는 필요 없고 numpy, scipy, matplotlib, PyTorch가 필요합니다. `ws_cobot2/src/paving_flatten`에서 실행합니다. 첫 줄의 기록 700개는 이미 모았으므로(`log/rl_first_20261224_1410/play0`) 서버로 복사하면 건너뛸 수 있습니다.'),
 ('python3 -m paving_flatten.evaluate --out 시험 --modes full', 'OMP_NUM_THREADS=1 python3 -m paving_flatten.evaluate --out 시험 --modes full'),
])
s = open('docs/parts/flatten/learning.md').read().rstrip('\n') + '''

## 결과 (2026-12-24)

F14-1~F14-5 합격. F14-6은 학습한 뒤에 합니다. F14-5는 무작위 값으로 신경망을 몇 번 고쳐 보는 코드 확인이고, 그 결과는 버렸습니다. 로그 `log/ppo_code_20261224_1445`

| 확인한 것 | 결과 |
| --- | --- |
| 모방학습에 쓸 기록 | 700개 중 합격하고 흘리지 않은 678개, 쓸기 6,460번. 25 mm보다 짧아 못 쓰는 것 63번 |
| 8 mm 칸으로 나눠도 되는지 | 기록의 쓸기 256번을 칸 가운데로 옮겨도 쓸고 난 뒤의 최대 차이가 평균 2.72 mm로 같음 |
| 안전 한도가 선택을 얼마나 바꾸는지 | 지금 방식이 고른 쓸기 192번 중 4번, 0.5 mm씩 |
| "남은 횟수" 신경망 (F13-2) | 기록 350개로 한 번 학습함. 배우지 않은 기록에서 평균 2.25번 틀림. 지금 방식의 점수 하나로 맞히면 2.53번이라 합격이지만 차이가 작음. 700개로 다시 학습해야 함 |

길이가 1.25 mm의 정확한 배수인 쓸기는 반올림에 따라 계산 걸음이 하나 달라집니다. 정책은 칸 가운데만 고르므로 이런 쓸기가 약 10%입니다(200개 중 21개). 바뀌는 곳은 날 바로 앞 한두 칸이고 블록 폭 평균으로는 0.06 mm라 시뮬레이터는 고치지 않았습니다.

## 남은 일

- 학습 실행. 사용자 지시가 있을 때 합니다. GPU에서의 속도는 재지 않았습니다. `ppo train`의 로그에 1초에 몇 번 쓰는지가 나오므로, 처음 몇 줄로 걸리는 시간을 알 수 있습니다. 이 노트북 CPU로는 200만 번에 이틀 이상 걸립니다(지형 64개를 한 번 쓰는 데 2.7초, 안전 확인까지 두 번 계산).
- 로봇 코드(`stroke_node.py`)에는 아직 연결하지 않았습니다. ROS 환경에 PyTorch가 없고, 로봇 코드의 벽 간격은 5 mm인데 학습은 1 mm로 합니다.
- 실제 로봇에서 얻은 자갈 값으로 `learn.py`의 `RANGE`를 좁히고 `--start ppo.pt`로 이어서 학습합니다.

[쓸기 시뮬레이션](sand-sim.md) · [설계](design.md) · [변경 기록](../../branches/flatten.md)
'''
open('docs/parts/flatten/learning.md', 'w').write(s)
edit('docs/parts/flatten/sand-sim.md', [
 ('- 학습 방법은 정하지 않았습니다. 팀 노션 03은 모의 담금질과 PPO를 비교하도록 되어 있습니다.', '- 학습 방법은 PPO입니다(2026-12-24 사용자 결정). 설계, 시험, 실행 순서는 [쓸기 선택 학습](learning.md)에 있습니다. 팀 노션 03은 모의 담금질과 PPO를 비교하도록 되어 있습니다.'),
 ('| F13-1 | 신경망으로 고르기', '| F13-1 (하지 않음. PPO로 정함) | 신경망으로 고르기'),
])
edit('docs/parts/flatten/design.md', [
 ('| 쓸기 선택 | 규칙 방식. 강화학습은 나중에 바꿔 끼움 |', '| 쓸기 선택 | 규칙 방식. 강화학습([PPO](learning.md))은 학습한 뒤 바꿔 끼움 |'),
 ('[쓸기 시뮬레이션](sand-sim.md) · [한 번 쓸기](one-stroke.md) · [높이 지도](height-map.md) · [변경 기록](../../branches/flatten.md)', '[쓸기 시뮬레이션](sand-sim.md) · [쓸기 선택 학습](learning.md) · [한 번 쓸기](one-stroke.md) · [높이 지도](height-map.md) · [변경 기록](../../branches/flatten.md)'),
])
edit('docs/branches/flatten.md', [
 ('| `evaluate.py`의 `--net`, `--look` | 없음 |', '''| `ppo.py`, `test/test_ppo.py`, [learning.md](../parts/flatten/learning.md) | 없음 | 다음 쓸기 하나를 고르는 정책의 모방학습(`imitate`)과 PPO(`train`). `Policy`(신경망), `Env`(학습용 환경), `safe`(한도를 넘는 쓸기의 날을 올림), `decode`/`encode`(정책의 출력 ↔ 쓸기 8개 값), `picker`(`planner.run`에 끼우는 함수). 시험 F14. **학습은 하지 않음** | 사용자가 승인한 PPO 설계(2026-12-24). 벽 높이는 입력에 넣지 않음 |
| `planner.py`의 `run`에 `pick`, `evaluate.py`의 `--policy` | 없음 | `pick(찍은 Bed, 쓴 횟수)`를 주면 그것이 쓸기를 고름. 주지 않으면 전과 같음 | 학습한 정책을 지금 방식과 같은 조건으로 시험하기 위함(F14-6) |
| `learn.py`의 `left`, `logger` | `judge` 안에서 지도 한 장씩 계산, 로그는 `main` 안 | 지도 여러 장을 한꺼번에 계산하는 `left`와 로그 함수로 나눔. `judge`의 값은 같음(지형 40개, 차이 1e-5번 이하) | `ppo.py`의 보상과 로그에 씀 |
| `evaluate.py`의 `--net`, `--look` | 없음 |'''),
 ('PyTorch가 없으면 F12-2는 건너뜁니다.', 'PyTorch가 없으면 F12-2와 F14는 건너뜁니다.\n- `ppo.py`는 `learn.py`(`RANGE`, `HEIGHT`, `ROUGH`, `left`, `logger`), `sand_torch.py`, `planner.py`, `evaluate.py`의 `WALLS`와 `NOISE`를 씁니다. 함께 옮깁니다. 한도 17 mm와 15 mL는 `stroke_node.py`의 `LOWEST`, `PUSH`와 같은 값으로 따로 적었으므로(ROS 없이 돌리기 위함) 한쪽을 바꾸면 다른 쪽도 바꿉니다.'),
 ('- 쓸기 선택 학습(`learn.py`)의 결과 확인(F13)과 PPO 비교. 팀 노션 03의 6단계는 모의 담금질과 PPO의 비교로 적혀 있음', '- PPO 학습 실행과 F14-6([순서](../parts/flatten/learning.md#실행-순서)). 사용자 지시가 있을 때 함. 팀 노션 03의 6단계는 모의 담금질과 PPO의 비교로 적혀 있음'),
])
print('끝', datetime.now())
