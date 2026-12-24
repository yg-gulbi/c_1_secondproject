"""오늘 찍은 실제 자갈 지형을, 목표 높이를 주지 않고 평평하게 편다. 로봇 명령 없음."""
import json, os, sys, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from paving_flatten import planner, sand_sim as sim
D = '/home/yg-gulbi/cobot2_ws/log/live_height_20261223_204703'
Z = np.load(D + '/bed_map.npz')['z']; WALL = [29.9, 31.7, 30.1, 30.4]                      # 로봇 쪽, 먼 쪽, 바깥쪽, 도로 쪽
def one(seed):
    t = time.time(); acts, beds = planner.plan(sim.Bed(Z, WALL), np.random.default_rng(seed)); e = beds[-1]; ok, rmse, worst = planner.score(e.z); rim, lost = e.amount()
    low = min(a[5:7].min() - 37.5 * np.tan(np.radians(abs(a[7]))) for a in acts) - Z.mean()
    return dict(seed=seed, strokes=len(acts), flat=planner.flat(e.z), ok=float(ok), rmse=float(rmse), worst=float(worst), mean=float(e.z.mean()), on_wall=rim, lost=lost, lowest_blade=float(low), acts=[sim.limit(a)[0].round(3).tolist() for a in acts], sec=time.time() - t)
if __name__ == '__main__':
    print(time.strftime('%F %T'), '시작  자갈 평균', round(float(Z.mean()), 2), ' 쓸기 전 ±1.5 mm 안', f'{planner.score(Z)[0]:.1%}', flush=True)
    with ProcessPoolExecutor(int(sys.argv[1])) as ex: R = list(ex.map(one, range(24)))
    json.dump(R, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'real_gravel.json'), 'w'))
    for r in R: print(f"{r['seed']:2d} 쓸기 {r['strokes']:2d}  {r['ok']:.1%}  오차 {r['rmse']:.2f}  블록 폭 오차 {r['worst']:.2f}  {'합격' if r['flat'] else '불합격'}  편 높이 {r['mean']:.2f}  벽 위 {r['on_wall']:.2f}  밖 {r['lost']:.2f} mL  가장 낮은 날 {r['lowest_blade']:+.2f}  {r['sec']:.0f}초")
    print(time.strftime('%F %T'), '합격', sum(r['flat'] for r in R), '/ 24')
