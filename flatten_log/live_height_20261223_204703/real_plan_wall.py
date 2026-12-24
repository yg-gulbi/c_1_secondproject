"""오늘 찍은 실제 자갈 지형을 벽까지 넣은 시뮬레이션에서 평평하게 편다. 목표는 자갈 평균 높이. 로봇 명령 없음.
쓰는 법: real_plan_wall.py full 0 24"""
import json, os, sys, time
from concurrent.futures import ProcessPoolExecutor
D = os.environ['D']; sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import planner, sand_sim as sim
Z = np.load(D + '/bed_map.npz')['z']; TARGET = float(Z[1:-1, 1:-1].mean()); WALL = [29.9, 31.7, 30.1, 30.4]      # 로봇 쪽, 먼 쪽, 바깥쪽, 도로 쪽
def one(job):
    mode, seed = job; t = time.time(); acts, beds = planner.plan(sim.Bed(Z, WALL), TARGET, np.random.default_rng(seed), mode == 'full')
    s = [planner.score(b.z, TARGET) for b in beds]; m = [b.amount() for b in beds]
    return dict(mode=mode, seed=seed, acts=[sim.limit(a)[0].round(3).tolist() for a in acts], ok=[float(x[0]) for x in s], rmse=[float(x[1]) for x in s], worst=[float(x[2]) for x in s], flat=planner.flat(beds[-1].z, TARGET), push=[float(sim.sweep(b.z, a)[1][0]) for b, a in zip(beds, acts)],
                rim=[float(x[0]) for x in m], lost=[float(x[1]) for x in m], sec=time.time() - t)
if __name__ == '__main__':
    mode, a, b, w = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]); t = time.time(); print(time.strftime('%F %T'), mode, '목표', round(TARGET, 2), '벽', WALL, sim.Params(), flush=True)
    b0 = sim.Bed(Z, WALL); b0.map = sim.relax(b0.map, floor=b0.floor); print('밀기 전에 스스로 무너지는 몫: 벽 위 %.2f 밖 %.2f mL' % b0.amount(), flush=True)
    with ProcessPoolExecutor(w) as ex: R = list(ex.map(one, [(mode, s) for s in range(a, b)]))
    json.dump({'target': TARGET, 'wall': WALL, 'runs': R}, open(f'{D}/real_plan_wall_{mode}.json', 'w'))
    for r in R: print(f"{r['mode']:8s} {r['seed']:2d} 쓸기 {len(r['acts']):2d}  합격 {r['ok'][0]:.0%} → {r['ok'][-1]:.1%}  오차 {r['rmse'][-1]:.2f}  블록 폭 오차 {r['worst'][-1]:.2f} mm {'합격' if r['flat'] else '불합격'}  민 양 최대 {max(r['push']):.0f} mL  벽 위 {r['rim'][-1]:.2f}  밖 {r['lost'][-1]:.2f} mL  {r['sec']:.0f}초")
    print('합격', sum(r['flat'] for r in R), '/', len(R), ' 전체', round(time.time() - t), '초')
