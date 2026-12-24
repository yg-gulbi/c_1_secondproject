# 정책의 쓸기(시작, 끝이 8 mm 칸 가운데)에서 numpy(64비트)와 PyTorch(32비트) 결과가 어긋나는 경우와 길이의 관계
import sys, numpy as np, torch
sys.path.insert(0, 'test')
from datetime import datetime
from paving_flatten import planner, ppo, sand_sim as sim, sand_torch as st
from paving_flatten.evaluate import WALLS
from test_ppo import codes
print('시작', datetime.now(), sys.argv)
torch.manual_seed(1); B = 96
z = np.stack([planner.rough(sim.terrain(np.random.default_rng(k % 12), 23.0), 6.0) for k in range(B)])
acts = ppo.decode(codes(torch, ppo, B), torch.full((B,), 26.0))
beds = st.Beds(torch.tensor(z, dtype=torch.float32), WALLS, sim.Params()); a = st.limit(acts, beds.p)
new = beds.push(a).map.numpy()
want = np.stack([sim.Bed(x, WALLS).push(y).map for x, y in zip(z, a.double().numpy())])
d = np.abs(new - want).max((1, 2)); L = np.linalg.norm((a[:, 2:4] - a[:, :2]).double().numpy(), axis=1)
near = lambda x: np.abs(x - np.round(x)) < 1e-4
part = L / np.maximum(1, np.ceil(L / 6 - 1e-4)) / sim.STEP
odd = near(L / 6) | near(part)
print('0.1 mm 넘게 어긋난 쓸기: 길이가 6 mm 토막이나 1.25 mm 걸음의 정확한 배수인 %d개 중 %d개, 나머지 %d개 중 %d개' % (odd.sum(), (d[odd] > .1).sum(), (~odd).sum(), (d[~odd] > .1).sum()))
print('나머지의 차이 최대 %.4f' % d[~odd].max(), '| 어긋난 쓸기의 길이', np.round(L[d > .1], 4).tolist())
r = beds.r; block = lambda m: planner.uniform_filter1d(planner.uniform_filter1d(m[:, r:-r, r:-r], 12, axis=-1), 12, axis=-2)[:, 6:-5, 6:-5]
print('24 mm 블록 평균의 차이 최대 %.4f mm' % np.abs(block(new.astype(float)) - block(want)).max())
print('끝', datetime.now())
