"""F12-3 의 지형 100개 가운데 쓸지 않아도 밖으로 떨어지는 것이 있는지. 로봇 명령 없음."""
import csv, sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import evaluate as ev, planner, sand_sim as sim
print('시작', time.strftime('%F %T'))
D = '/home/yg-gulbi/cobot2_ws/log/rl_sim_20261224_1330/'
rows = list(csv.DictReader(open(D + 'f12_3/result.csv'))); out = []
for x in rows:
    real = sim.Params(dig=float(x['dig']), repose=float(x['repose']), moving=float(x['moving']), shift=float(x['shift']))
    z = planner.rough(sim.terrain(np.random.default_rng(int(x['seed'])), float(x['height'])), float(x['worst_before']))
    bed = sim.Bed(z, ev.WALLS, real); bed.map = sim.relax(bed.map, real, 3000, bed.floor)
    out.append((int(x['seed']), *bed.amount(), float(x['lost_mL']), z.max() - ev.WALLS.max(), float(planner.score(bed.z)[1]), float(x['worst_before'])))
for q in sorted(out, key=lambda q: -q[3])[:4]:
    print('지형 %d: 쓸지 않아도 벽 위 %.2f mL, 밖 %.2f mL | F12-3 에서 밖 %.2f mL | 가장 높은 곳이 벽보다 %.1f mm 높음 | 최대 차이 %.1f (무너지기 전 %.1f)' % q)
o = np.array(out); print('쓸지 않아도 밖으로 0.1 mL 넘게 떨어지는 지형 %d개, 벽 위에 0.1 mL 넘게 얹히는 지형 %d개 / %d' % ((o[:, 2] > .1).sum(), (o[:, 1] > .1).sum(), len(o)))
for w in csv.DictReader(open(D + 'rough_why.csv')):
    if float(w['lost']) > .1: print('rough_why', w['way'], w['seed'], '%.2f mL' % float(w['lost']))
print('끝', time.strftime('%F %T'))
