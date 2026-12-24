"""거친 지형(쓸기 전 최대 차이 8 mm 이상 34개)에서 지금 방식이 왜 실패하는지. 로봇 명령 없음.

again: 지금 방식 그대로, 후보를 뽑는 난수만 바꿈 (운에 따른 차이)
go_on: 점수가 나빠져도 가장 나은 쓸기를 계속함. 25번까지
known: go_on 에 자갈 값 네 가지를 미리 알려 줌 (지도 잡음은 그대로)
"""
import csv, inspect, os, sys, time
os.environ['OMP_NUM_THREADS'] = os.environ['OPENBLAS_NUM_THREADS'] = '1'
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import numpy as np
from paving_flatten import evaluate as ev, planner, sand_sim as sim
D = '/home/yg-gulbi/cobot2_ws/log/rl_sim_20261224_1330/'
stop = "n = max(range(len(beds)), key=lambda i: (flat(beds[i].z, STOP), -worth(beds[i])))"
src = inspect.getsource(planner.plan)
assert src.count(stop) == 1
exec(src.replace('def plan(', 'def plan_on(').replace(stop, 'n = len(acts)'), planner.__dict__)

def one(job):
    way, x = job
    seed = int(x['seed'])
    real = sim.Params(dig=float(x['dig']), repose=float(x['repose']), moving=float(x['moving']), shift=float(x['shift']))
    z = planner.rough(sim.terrain(np.random.default_rng(seed), float(x['height'])), float(x['worst_before']))
    rng, noise = np.random.default_rng(seed + (40000 if way == 'again' else 10000)), np.random.default_rng(seed + 50000)
    bed, p, err, n = sim.Bed(z, ev.WALLS, real), real if way == 'known' else sim.Params(), 0.0, 0
    see = lambda b: b.z + noise.normal(0, ev.NOISE, sim.SHAPE)
    z, lost15 = see(bed), None
    while not planner.flat(z, planner.STOP) and n < (15 if way == 'again' else 25):
        new, _ = (planner.plan if way == 'again' else planner.plan_on)(sim.Bed(z, ev.WALLS, p), rng, max_strokes=1)
        if not new:
            break
        bed = bed.push(new[0]); before, z = z, see(bed); n += 1
        if way != 'known':
            err = err + planner.dig_error(before, z, new[0], p); p = replace(p, dig=float(planner.DIGS[np.argmin(err)]))
        if n == 15:
            lost15 = bed.amount()[1]
    return dict(way=way, seed=seed, rough=float(x['worst_before']), strokes=n, flat=planner.flat(bed.z), worst=float(planner.score(bed.z)[1]), on_wall=bed.amount()[0], lost=bed.amount()[1])

if __name__ == '__main__':
    print('시작', time.strftime('%F %T'), flush=True)
    rows = [x for x in csv.DictReader(open(D + 'f12_3/result.csv')) if float(x['worst_before']) >= 8]
    with ProcessPoolExecutor(14) as ex:
        res = list(ex.map(one, [(w, x) for w in ('again', 'go_on', 'known') for x in rows]))
    with open(D + 'rough_why.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, res[0]); w.writeheader(); w.writerows(res)
    hard = lambda r: r['rough'] >= 10
    base = [dict(way='now', seed=int(x['seed']), rough=float(x['worst_before']), strokes=int(x['strokes']), flat=x['flat'] == 'True', lost=float(x['lost_mL'])) for x in rows]
    for way in ('now', 'again', 'go_on', 'known'):
        r = [q for q in res + base if q['way'] == way]
        for name, g in (('8~10 mm', [q for q in r if not hard(q)]), ('10~12 mm', [q for q in r if hard(q)])):
            ok = lambda n: sum(q['flat'] and q['lost'] <= 0.1 and q['strokes'] <= n for q in g)
            print(way, name, '%d개: 15번 안 합격 %d, 25번 안 합격 %d | 평평함 %d | 0.1 mL 넘게 흘림 %d (최대 %.2f mL) | 쓸기 중앙 %g' % (len(g), ok(15), ok(25), sum(q['flat'] for q in g), sum(q['lost'] > .1 for q in g), max(q['lost'] for q in g), np.median([q['strokes'] for q in g])))
    print('끝', time.strftime('%F %T'))
