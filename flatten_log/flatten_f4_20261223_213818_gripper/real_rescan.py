"""오늘 찍은 실제 자갈 지형: 자갈 성질을 계획이 모를 때, 한 번 쓸 때마다 다시 찍는 방식과 처음 한 번만 찍는 방식. 로봇 명령 없음."""
import json, os, sys, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from paving_flatten import planner, sand_sim as sim
Z = np.load('/home/yg-gulbi/cobot2_ws/log/live_height_20261223_204703/bed_map.npz')['z']; WALL = [29.9, 31.7, 30.1, 30.4]; ONCE = {r['seed']: np.array(r['acts']) for r in json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'real_gravel.json')))}
def one(job):
    dig, seed, again = job; t = time.time(); rng = np.random.default_rng(seed + 500); bed = sim.Bed(Z, WALL, sim.Params(dig=dig)); fit = 1.5
    if again: acts, bed, fit = planner.run(bed, lambda b: b.z + rng.normal(0, 0.3, Z.shape), WALL, np.random.default_rng(seed))
    else:
        acts = ONCE[seed]                                       # real_gravel.py 가 같은 난수로 세운 계획 (자갈 성질을 1.5 mm, 32도로 가정)
        for a in acts: bed = bed.push(a)
    ok, rmse, worst = planner.score(bed.z); rim, lost = bed.amount()
    return dict(dig=dig, seed=seed, again=again, strokes=len(acts), flat=planner.flat(bed.z), ok=float(ok), worst=float(worst), fitted=fit, on_wall=rim, lost=lost, lowest_blade=float(min(a[5:7].min() - 37.5 * np.tan(np.radians(abs(a[7]))) for a in acts) - Z.mean()), acts=[sim.limit(a)[0].round(3).tolist() for a in acts], sec=time.time() - t)
if __name__ == '__main__':
    J = [(d, s, g) for g in (True, False) for d in (0.5, 1.5, 2.5) for s in range(8)]; print(time.strftime('%F %T'), '시작', flush=True)
    with ProcessPoolExecutor(int(sys.argv[1])) as ex: R = list(ex.map(one, J))
    json.dump(R, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'real_rescan.json'), 'w'))
    for g in (True, False):
        for d in (0.5, 1.5, 2.5):
            q = [r for r in R if r['again'] == g and r['dig'] == d]; m = lambda k, f: f([r[k] for r in q])
            print('매번 다시 찍음' if g else '처음 한 번만 ', f"실제 파고듦 {d}  합격 {m('flat', sum)}/8  칸 {m('ok', min):.1%}~{m('ok', max):.1%}  블록 폭 최대 {m('worst', max):.2f}  쓸기 {m('strokes', min)}~{m('strokes', max)}  맞춘 깊이 {m('fitted', min):.1f}~{m('fitted', max):.1f}  벽 위 최대 {m('on_wall', max):.2f}  밖 최대 {m('lost', max):.2f} mL  가장 낮은 날 {m('lowest_blade', min):+.2f}")
    print(time.strftime('%F %T'), '끝')
