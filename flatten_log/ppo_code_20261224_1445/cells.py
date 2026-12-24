# 학습 없음. 기록의 쓸기를 정책의 출력(8 mm 칸)으로 바꿨을 때: 뺀 쓸기 수, 출력의 크기, 쓸고 난 지형이 얼마나 나빠지는지
import sys, numpy as np, torch
from datetime import datetime
from paving_flatten import planner, ppo, sand_sim as sim, sand_torch as st, learn
from paving_flatten.evaluate import WALLS
D = sys.argv[1]; print('시작', datetime.now(), D)
z, n, acts, height, k = ppo.records([D]); code = ppo.encode(acts, height)
far = (ppo.middle(code[0]) - ppo.middle(code[1])).norm(dim=1)
print('합격한 기록 %d개, 쓸기 %d번, 25 mm 보다 짧아 못 쓰는 것 %d번' % (len(k.unique()), len(k), (far < ppo.SHORT).sum()))
r = code[2].numpy() * np.array(ppo.SCALE)
for j, name in enumerate(('날의 비스듬한 정도 (도)', '시작 높이 (mm)', '끝 높이 (mm)', '기울기 (도)')):
    print('  %s: 1%% %.2f, 50%% %.2f, 99%% %.2f, 표준편차 %.2f, 정책 단위로 %.2f' % (name, *np.percentile(r[:, j], [1, 50, 99]), r[:, j].std(), r[:, j].std() / ppo.SCALE[j]))
rng = np.random.default_rng(0); i = torch.from_numpy(rng.choice(np.flatnonzero(far.numpy() >= ppo.SHORT), 256, replace=False))
import glob, os
files = sorted(glob.glob(os.path.join(D, '*.npz'))); real = np.array([np.load(files[int(q)])['real'] for q in k[i]])
ps = [sim.Params(**dict(zip(learn.RANGE, map(float, q)))) for q in real]
mean = torch.tensor([float(np.load(files[int(q)])['mean'][int(t)]) if t < 14 else 23.0 for q, t in zip(k[i], n[i])])
beds = st.Beds(z[i] + mean[:, None, None], WALLS, ps)
old = beds.push(acts[i] + 0); a = ppo.decode([q[i] for q in code], height[i]); new = beds.push(a)
c = lambda b: planner.cost(b.z.numpy().astype(float)); w = lambda b: st.score(b.z)[1].numpy()
c0, c1, c2, w0, w1, w2 = c(beds), c(old), c(new), w(beds), w(old), w(new)
print('쓸기 256번. 지금 방식의 점수(작을수록 평평): 쓸기 전 %.2f → 기록 그대로 %.2f, 칸으로 바꾼 것 %.2f (중앙값 %.2f → %.2f, %.2f)' % (c0.mean(), c1.mean(), c2.mean(), np.median(c0), np.median(c1), np.median(c2)))
print('블록 폭 평균의 최대 차이: %.2f → %.2f, %.2f mm. 칸으로 바꾼 쪽이 더 평평한 쓸기 %.0f%%' % (w0.mean(), w1.mean(), w2.mean(), 100 * (c2 < c1).mean()))
print('위치가 옮겨진 거리 평균 %.1f mm, 최대 %.1f' % ((st.limit(a, beds.p) - acts[i])[:, :4].abs().mean(), (st.limit(a, beds.p) - acts[i])[:, :4].abs().max()))
out = ppo.safe(st.Beds(z[i] + mean[:, None, None], WALLS, sim.Params()), a)
up = (out - st.limit(a, beds.p))[:, 5]
print('안전 한도 때문에 날을 올린 쓸기 %d번 / 256 (올린 양 중앙 %.1f, 최대 %.1f mm)' % ((up > 0.01).sum(), up[up > 0.01].median() if (up > 0.01).any() else 0, up.max()))
print('끝', datetime.now())
