"""이전 기준으로 합격한 실제 자갈 계획의 마지막 지형에 블록 폭만 한 구멍이나 턱이 남아 있는지."""
import json, os, sys
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import planner, sand_sim as sim
D = os.environ['D']; Z = np.load(D + '/bed_map.npz')['z']; P = json.load(open(D + '/push15/real_plan_wall_full.json')); T = P['target']
def one(r):
    b = sim.Bed(Z, P['wall'])
    for a in r['acts']: b = b.push(a)
    s = planner.score(b.z, T); e = b.z[1:-1, 1:-1] - T; return r['seed'], float(s[0]), float(s[2]), float(e.min()), float(e.max()), planner.flat(b.z, T)
if __name__ == '__main__':
    with ProcessPoolExecutor(10) as ex: R = list(ex.map(one, P['runs']))
    print('이전 기준 합격', sum(r[1] >= .95 for r in R), '/ 24, 블록 폭 기준까지 합격', sum(r[5] for r in R)); print('블록 폭 오차', [round(r[2], 2) for r in R]); print('가장 낮은 칸', [round(r[3], 1) for r in R])
