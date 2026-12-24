"""같은 계획을 자갈이 더 잘 무너지는 경우로 다시 돌려 벽 위와 밖의 양이 어떻게 달라지는지 본다."""
import json, os, sys, time
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import planner, sand_sim as sim
D = os.environ['D']; Z = np.load(D + '/bed_map.npz')['z']; Q = [r for m in ('full', 'straight') for r in json.load(open(f'{D}/real_plan_wall_{m}.json'))['runs']]; W = [29.9, 31.7, 30.1, 30.4]; T = float(Z[1:-1, 1:-1].mean())
def one(j):
    k, rep, dig = j; b = sim.Bed(Z, W, sim.Params(repose=rep, dig=dig)); hi = 0
    for a in Q[k]['acts']: b = b.push(a); hi = max(hi, float(b.z[:, 5:35].max() - 30.1))
    return k, rep, dig, float(planner.score(b.z, T)[0]), *map(float, b.amount()), hi
if __name__ == '__main__':
    t = time.time(); C = [(32, 1.5), (26, 1.5), (20, 1.5), (32, 0.5), (32, 2.5)]
    with ProcessPoolExecutor(int(sys.argv[1])) as ex: R = list(ex.map(one, [(k, *c) for c in C for k in range(len(Q))]))
    json.dump(R, open(os.path.dirname(os.path.abspath(__file__)) + '/sensitivity.json', 'w'))
    for c in C:
        for m in ('full', 'straight'):
            q = np.array([r[3:] for r in R if r[1:3] == c and Q[r[0]]['mode'] == m]); print(f'안식각 {c[0]} 파고듦 {c[1]} {m:8s} {len(q)}개: 합격 칸 중앙 {np.median(q[:,0]):.1%} (최저 {q[:,0].min():.1%})  벽 위 중앙 {np.median(q[:,1]):.2f} 최대 {q[:,1].max():.2f}  밖 중앙 {np.median(q[:,2]):.2f} 최대 {q[:,2].max():.2f} mL')
    print('초', round(time.time() - t))
