"""실기와 같은 순서(gentle, cut_depth, 뒤집어 다시 고르기)로 시뮬레이션. 로봇 없음.  sim_arms.py 이름 간격 순서(robot|eval) 지형(rand|real) 개수 jobs"""
import sys, json, csv, time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import numpy as np
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import WALLS
from paving_flatten.choose import DEPTH, cut_depth, gentle, flipped
POL = '/home/ms-01/c_1_flatten/flatten_rl/log/ppo_server/test_ppo_110/ppo_used.pt'
RUN = '/home/ms-01/c1_logs/flatten/20261224_211407_312691/'
def one(job):
    clear, how, kind, seed = job
    import torch; torch.set_num_threads(1)
    from paving_flatten.ppo import picker
    more = np.random.default_rng(seed + 30000); rng = np.random.default_rng(seed + 20000)
    mean = rng.uniform(19, 27); dig, rep = rng.uniform(.5, 3.5), rng.uniform(26, 38); mov, sh = more.uniform(12, 38), more.uniform(0, 3)
    if kind == 'real':
        z = np.load(RUN + 'result_1.npz')['before'].astype(float); dig = 3.2 + rng.normal(0, .2)
    else:
        z = planner.rough(sim.terrain(np.random.default_rng(seed), mean), more.uniform(2, 12))
    world = sim.Bed(z, WALLS, sim.Params(dig=dig, repose=rep, moving=mov, shift=sh))
    see = lambda w: w.z + rng.normal(0, .3, w.z.shape)
    p = sim.Params(clear=clear, dig=DEPTH if how == 'robot' else sim.Params().dig)
    picks = {f: picker(POL, WALLS[[[0,1,2,3],[1,0,2,3],[0,1,3,2],[1,0,3,2]][f]]) for f in range(4 if how == 'robot' else 1)}
    m, depth, err, worst, acts, refused = see(world), [DEPTH] * 3, 0., [], [], 0
    worst.append(float(planner.score(m)[1]))
    while not planner.flat(m, planner.STOP) and len(acts) < 15:
        for f in picks:
            zz = m[::-1] if f & 1 else m; zz = zz[:, ::-1] if f & 2 else zz
            w = WALLS[[[0,1,2,3],[1,0,2,3],[0,1,3,2],[1,0,3,2]][f]]
            a = flipped(picks[f](sim.Bed(zz.copy(), w, p), len(acts)), f)
            if how == 'eval': break
            a = gentle(m, a, p); b = sim.Bed(m, WALLS, p)
            if b.push(a).amount()[1] - b.amount()[1] <= .11: break
            refused += 1
        else: break
        world, old = world.push(a), m; m = see(world); acts.append(a)
        if how == 'robot':
            c = cut_depth(old, m, a); depth += [c] if c is not None else []; p = replace(p, dig=float(np.clip(np.mean(depth), 2.5, 3.8)))
        else:
            err = err + planner.dig_error(old, m, a, p); p = replace(p, dig=float(planner.DIGS[np.argmin(err)]))
        worst.append(float(planner.score(m)[1]))
    A = np.array(acts).reshape(-1, 8)
    return dict(seed=seed, strokes=len(acts), flat=planner.flat(world.z), final=float(planner.score(world.z)[1]), spill=float(world.amount()[1]), refused=refused, moving=mov,
                wide=float((np.abs(A[:, 4]) > 45).mean()) if len(A) else 0, v_free=float((np.ptp(A[:, [1, 3]], axis=1) > 1).mean()) if len(A) else 0, worst=worst)
if __name__ == '__main__':
    name, clear, how, kind, n, jobs = sys.argv[1:]; t = time.time()
    with ProcessPoolExecutor(int(jobs)) as ex: r = list(ex.map(one, [(float(clear), how, kind, 1000 + i) for i in range(int(n))]))
    json.dump(r, open(name + '.json', 'w'))
    ok = [x['flat'] and x['spill'] <= .1 for x in r]
    print(f"{name}: 합격 {sum(ok)}/{len(r)}, 평평 {sum(x['flat'] for x in r)}, 흘림 {sum(x['spill']>.1 for x in r)}, 쓸기 중앙 {np.median([x['strokes'] for x in r])} 최대 {max(x['strokes'] for x in r)}, 최종 차이 중앙 {np.median([x['final'] for x in r]):.2f} 최대 {max(x['final'] for x in r):.2f}, 폭방향 쓸기 {np.mean([x['wide'] for x in r]):.0%}, 옆으로도 움직인 쓸기 {np.mean([x['v_free'] for x in r]):.0%}, 거절 {sum(x['refused'] for x in r)}, {time.time()-t:.0f}초", flush=True)
