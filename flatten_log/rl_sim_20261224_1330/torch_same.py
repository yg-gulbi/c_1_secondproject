"""sand_torch 와 sand_sim 의 차이와 속도. 로봇 명령 없음."""
import sys, time; sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
import numpy as np, torch
from paving_flatten import planner, sand_sim as sim, sand_torch as st
print('시작', time.strftime('%F %T'), 'torch', torch.__version__, 'cuda', torch.cuda.is_available(), 'threads', torch.get_num_threads())
B, rng, W = 64, np.random.default_rng(0), np.array([29.1, 30.8, 29.9, 30.4])
z = np.stack([planner.rough(sim.terrain(np.random.default_rng(k), rng.uniform(19, 27)), rng.uniform(2, 12)) for k in range(B)])
ps = [sim.Params(dig=rng.uniform(.5, 3.5), repose=rng.uniform(26, 38), moving=rng.uniform(12, 38), shift=rng.uniform(0, 3), clear=rng.uniform(1, 3)) for _ in range(B)]
a = np.stack([planner.candidates(rng, x.mean() + p.dig, 1)[0] for x, p in zip(z, ps)])
L = np.hypot(a[:, 2] - a[:, 0], a[:, 3] - a[:, 1]); print('쓸기 길이 중앙 %.0f 최대 %.0f mm' % (np.median(L), L.max()))
t = time.perf_counter(); ref = [sim.Bed(x, W, p).push(y) for x, p, y in zip(z, ps, a)]; tn = time.perf_counter() - t
q = np.stack([sim.sweep(x, y, p)[0][0] for x, p, y in zip(z, ps, a)]); pk = np.array([sim.sweep(x, y, p)[1][0] for x, p, y in zip(z, ps, a)])
for name, dt in (('float64', torch.float64), ('float32', torch.float32)):
    Z, A = torch.tensor(z, dtype=dt), torch.tensor(a, dtype=dt); beds = st.Beds(Z, W, ps)
    t = time.perf_counter(); out = beds.push(A); tt = time.perf_counter() - t
    d = np.abs(out.map.numpy() - np.stack([r.map for r in ref])).max((1, 2)); s, w = st.sweep(Z, A, beds.p); am = np.array([r.amount() for r in ref])
    print(name, '벽까지 넣은 계산 차이 중앙 %.1e 최대 %.1e mm' % (np.median(d), d.max()), '| 빠른 계산 최대 %.1e mm, 미는 양 %.1e mL' % (np.abs(s.numpy() - q).max(), np.abs(w.numpy() - pk).max()),
          '| 흘린 양 %.1e mL' % np.abs(torch.stack(out.amount(), 1).numpy() - am).max(), '| 점수 %.1e' % max(np.abs(x.numpy() - np.array([planner.score(r.z)[k] for r in ref])).max() for k, x in enumerate(st.score(out.z))), '| 총량 %.1e' % float((out.map.sum((1, 2)) / beds.map.sum((1, 2)) - 1).abs().max()), '| %.1f초 (numpy %.1f초)' % (tt, tn))
print('끝', time.strftime('%F %T'))
