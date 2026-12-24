"""이전에 만든 계획을 그대로 두고 넘친 양만 새 계산으로 다시 센다. 모래 모델 값은 계획을 만들 때와 같게 dig 0."""
import json, os, sys, time
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import planner, sand_sim as sim
D, W2, H = os.environ['D'], os.environ['W2'], os.path.dirname(os.path.abspath(__file__)); P = sim.Params(dig=0)
Z = np.load(D + '/bed_map.npz')['z']; R = json.load(open(D + '/real_plan.json')); F = json.load(open(W2)); TOP = [14.0 + h - 24.9 for h in (31.5, 33.2, 32.3, 49.5)]
def one(j):
    kind, key = j
    if kind == 'real': r = R['runs'][key]; z, w, acts, old, t = Z, R['wall'], r['acts'], sum(r['spill']), R['target']; key = (r['mode'], r['seed'])
    else: q = [r for r in F if r['seed'] == key]; z, w, acts, old, t = sim.terrain(np.random.default_rng(key), 14.0), TOP, [r['act'] for r in q], sum(r['spill_mL'] for r in q), 14.0
    b = sim.Bed(z, w, P); s0 = b.map.sum()
    for a in acts: b = b.push(a)
    return kind, key, old, *b.amount(), float(planner.score(b.z, t)[0]), abs(b.map.sum() - s0) / z.sum(), float(b.z.max())
if __name__ == '__main__':
    t = time.time(); jobs = [('real', k) for k in range(len(R['runs']))] + [('rand', k) for k in range(1000, 1100)]
    with ProcessPoolExecutor(6) as ex: X = list(ex.map(one, jobs))
    json.dump(X, open(H + '/recheck.json', 'w'))
    for name, q in (('실제 자갈, 모든 방향 24', [x for x in X if x[0] == 'real' and x[1][0] == 'full']), ('실제 자갈, 길이 방향 4', [x for x in X if x[0] == 'real' and x[1][0] != 'full']), ('무작위 지형 100', [x for x in X if x[0] == 'rand'])):
        o, r, l = (np.array([x[k] for x in q]) for k in (2, 3, 4)); f = lambda a: f'{np.median(a):.2f} ({a.min():.2f}~{a.max():.2f})'
        print(f'{name}: 이전 넘침 {f(o)} mL | 새 계산 벽 위 {f(r)}  밖 {f(l)} | 0.1 mL 넘는 수: 이전 {(o > .1).sum()}, 벽 위 {(r > .1).sum()}, 밖 {(l > .1).sum()} | 합격 {np.mean([x[5] >= .95 for x in q]):.0%} | 총량 오차 최대 {max(x[6] for x in q):.1e}')
    print('초', round(time.time() - t))
