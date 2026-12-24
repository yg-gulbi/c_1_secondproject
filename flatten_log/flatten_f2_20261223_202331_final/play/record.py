"""본시험(F2-5)과 같은 계획을 다시 계산하고, 쓸기 도중의 지형을 저장한다. 로봇 명령 없음."""
import csv, json, os, sys, time
import numpy as np
from paving_flatten import planner, sand_sim as sim
mode, seed = sys.argv[1], int(sys.argv[2]); V = os.environ['V']; t0 = time.time()
z = sim.terrain(np.random.default_rng(seed), 14.0)
acts, maps = planner.plan(z, 14.0, np.random.default_rng(seed + 10000), mode == 'full')
ref = next(r for r in csv.DictReader(open(os.environ['E'] + '/eval/result.csv')) if r['mode'] == mode and int(r['seed']) == seed)
ok = float(planner.score(maps[-1], 14.0)[0])
same = len(acts) == int(ref['strokes']) and abs(ok - float(ref['ok_after'])) < 1e-12
frames, strokes = [z], []
for a, before, after in zip(acts, maps, maps[1:]):
    a = sim.limit(a)[0]
    n = max(3, int(np.ceil(np.hypot(*(a[2:4] - a[:2])) / 5)))
    f = np.arange(1, n + 1) / n                       # 중간에 멈춘 쓸기 = 그 순간의 지형과 날 앞 모래
    b = np.repeat(a[None], n, 0)
    b[:, 2:4] = a[:2] + f[:, None] * (a[2:4] - a[:2])
    b[:, 6] = a[5] + f * (a[6] - a[5])
    out, peak = sim.sweep(before, b)
    assert np.abs(sim.relax(out[-1]) - after).max() < 1e-9, '마지막 장면이 계획 결과와 다름'
    frames += [*out, after]
    s0, s1 = planner.score(before, 14.0), planner.score(after, 14.0)
    strokes.append(dict(act=a.round(3).tolist(), n=n, peak=float(peak[-1]), ok=[float(s0[0]), float(s1[0])], rmse=[float(s0[1]), float(s1[1])]))
F = np.array(frames)
np.savez_compressed(f'{V}/{mode}_{seed}.npz', frames=F.astype(np.float32))
json.dump(dict(mode=mode, seed=seed, strokes=strokes, same_as_test=bool(same)), open(f'{V}/{mode}_{seed}.json', 'w'), ensure_ascii=False, indent=1)
print(mode, seed, '본시험과 같음', same, '쓸기', len(acts), '장면', len(F), '높이 범위', F.min().round(2), F.max().round(2), '통과 칸', round(ok, 4), '초', round(time.time() - t0, 1))
for s in strokes: print('  ', np.round(s['act'], 1).tolist(), 'mL', round(s['peak'], 1), [round(x, 3) for x in s['ok']])
