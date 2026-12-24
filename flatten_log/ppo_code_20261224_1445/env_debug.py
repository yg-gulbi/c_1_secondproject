# F14-3 이 어긋난 걸음 찾기: 걸음마다 numpy 와 PyTorch 의 차이, 자갈 총량, 밖으로 떨어진 양
import sys, numpy as np, torch
sys.path.insert(0, 'test')
from datetime import datetime
from paving_flatten import ppo, sand_sim as sim
from paving_flatten.evaluate import WALLS
from test_ppo import codes, left
print('시작', datetime.now()); np.set_printoptions(precision=3, suppress=True, linewidth=220)
torch.manual_seed(0)
env = ppo.Env(np.stack([ppo.ground(1_000_000 + k) for k in range(3)]), 3, left, "cpu")
real = [sim.Params(**{k: float(getattr(env.beds.p, k)[i]) for k in env.beds.p.keys}) for i in range(3)]
for r in real: print(r)
q = env.beds.r
for t in range(1, 6):
    if t == 3: env.beds.map[0, q:-q, q:-q] = 24.0
    code = codes(torch, ppo, 3)
    if t == 3: code[2][0, 1:3] = 20.0
    before = env.beds.map.numpy().astype(float)
    env.step(code)
    for i in range(3):
        bed = sim.Bed(before[i][q:-q, q:-q], WALLS, real[i]); bed.map = before[i]
        new, got = bed.push(env.acts[i].numpy()).map, env.beds.map[i].numpy()
        d = np.abs(new - got); inside = np.zeros_like(d, bool); inside[q:-q, q:-q] = True; out = bed.floor == sim.OUT
        print(t, i, '차이 최대: 인도 %.4f, 벽 위 %.4f, 바깥 %.3f' % (d[inside].max(), d[~inside & ~out].max(), d[out].max()), '| 밖으로 떨어진 양 numpy %.4f torch %.4f mL, 벽 위 %.3f' % (bed.push(env.acts[i].numpy()).amount()[1], env.beds.amount()[1][i], bed.amount()[0]),
              '| 바깥 칸의 높이 최대 %.1f' % (new[out].max() + 1e4), '쓸기', np.round(env.acts[i].numpy(), 2).tolist())
print('끝', datetime.now())
