"""벽과 5 mm 띄웠을 때 기준을 벗어난 칸이 어디에 남는가. 같은 지형에서 1 mm 일 때의 합격 수는 저장된 F4-5 결과에서 읽는다."""
import csv, os, sys, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from paving_flatten import evaluate as e, sand_sim as sim
P = sim.Params
def go(seed):
    sim.Params = lambda **k: P(**{'clear': 5.0, **k}); r, acts, z0, z1 = e.one(('full', seed, [19.0, 27.0], [0.5, 2.5], [26.0, 38.0], True)); return r, acts, z1
if __name__ == '__main__':
    print(time.strftime('%F %T')); rows = {int(r['seed']): r for r in csv.DictReader(open(os.path.expanduser('~/cobot2_ws/log/flatten_f4_20261223_213818_gripper/f4_5/result.csv')))}
    print('같은 지형 1000~1011, 벽과 1 mm: 합격', sum(rows[s]['flat'] == 'True' and float(rows[s]['lost_mL']) <= 0.1 for s in range(1000, 1012)), '/ 12')
    with ProcessPoolExecutor(8) as ex: res = list(ex.map(go, range(1000, 1008)))
    u, v = np.meshgrid(np.arange(sim.SHAPE[0]) * 2 + 1.0, np.arange(sim.SHAPE[1]) * 2 + 1.0, indexing='ij'); d = np.minimum(np.minimum(u, 304 - u), np.minimum(v, 80 - v))
    bad = np.array([np.abs(z - z[1:-1, 1:-1].mean()) > 1.5 for *_, z in res]); err = np.array([z - z[1:-1, 1:-1].mean() for *_, z in res])
    for a, b in ((2, 6), (6, 12), (12, 20), (20, 40)):
        k = (d >= a) & (d < b); print(f'벽에서 {a}~{b} mm: 벗어난 칸 {bad[:, k].mean():.0%}, 높이 평균 {err[:, k].mean():+.2f} mm (칸 {k.sum()}개)')
    print('쓸기의 날 각도 |yaw| 분포(중앙, 최소)', np.median(np.abs(np.concatenate([a[:, 4] for _, a, _ in res]))).round(0), np.abs(np.concatenate([a[:, 4] for _, a, _ in res])).min().round(0))
