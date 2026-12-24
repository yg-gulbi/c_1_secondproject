# 학습 없음. 지금 방식이 고른 쓸기 가운데 safe 가 날을 올리는 비율. 믿는 파고드는 깊이는 실제 흐름처럼 첫 쓸기 2.9, 그 뒤 실제 값
import sys, glob, os, time, numpy as np, torch
from datetime import datetime
from paving_flatten import ppo, sand_sim as sim, sand_torch as st
from paving_flatten.evaluate import WALLS
D = sys.argv[1]; print('시작', datetime.now(), D)
z, n, acts, height, k = ppo.records([D]); files = sorted(glob.glob(os.path.join(D, '*.npz')))
i = torch.from_numpy(np.random.default_rng(0).choice(len(k), 192, replace=False))
real = [float(np.load(files[int(q)])['real'][0]) for q in k[i]]; first = n[i] == 0
dig = torch.where(first, torch.tensor(sim.Params().dig), torch.tensor(real))
mean = height[i] - dig
beds = st.Beds((z[i] + mean[:, None, None]).float(), WALLS, [sim.Params(dig=float(q)) for q in dig])
a = st.limit(acts[i], beds.p); t = time.time(); out = ppo.safe(beds, a); t = time.time() - t
up = (out - a)[:, 5]; heavy = st.sweep(beds.z, a, beds.p)[1]
low = a[:, 5:7].amin(1) - 37.5 * torch.tan(torch.deg2rad(a[:, 7].abs()))
print('쓸기 192번 가운데 날을 올린 것 %d번 (15 mL 초과 %d, 날끝 17 mm 미만 %d, 나머지는 넘침), 올린 양 중앙 %.2f 최대 %.2f mm, safe %.1f초' % ((up > .01).sum(), (heavy > 15).sum(), (low < 17).sum(), up[up > .01].median() if (up > .01).any() else 0, up.max(), t))
print('끝', datetime.now())
