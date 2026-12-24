"""반대 경우 확인. 오늘 잰 값으로 시작했는데 실제 자갈은 저장소 모델과 같은 종류일 때도 합격하는가. control.log 의 [old] 와 같은 지형, 같은 자갈."""
import sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/adapt_20261224_1225')
from closed_loop import *


def back(job):
    kind, seed = job
    rng = np.random.default_rng(seed + 20000)
    mean = rng.uniform(19, 27)
    real = Real(dig=rng.uniform(.5, 2.5), repose=rng.uniform(26, 38))
    z0, walls = (sim.terrain(np.random.default_rng(seed), mean), WALLS) if kind == 'sim' else (MAPS[kind], W2)
    see = lambda b: b.z + rng.normal(0, NOISE, z0.shape)
    acts, world, p, _ = adapt(RealBed(z0, walls, real), see, walls, np.random.default_rng(seed + 10000), Real(shift=2.5, moving=14.0, dig=2.9), False)
    s, (rim, lost) = planner.score(world.z), world.amount()
    return kind, seed, int(planner.flat(world.z) and lost <= .1), len(acts), float(s[1]), float(lost), p.dig - real.dig


if __name__ == '__main__':
    t = time.time()
    jobs = [(k, 1000 + s) for k, n in (('sim', 24), ('pile', 8), ('today', 8)) for s in range(n)]
    print('시작', time.strftime('%F %T'), len(jobs), flush=True)
    with ProcessPoolExecutor(14) as ex:
        R = [(print(r, flush=True), r)[1] for r in ex.map(back, jobs)]
    for k in ('sim', 'pile', 'today'):
        g = [r for r in R if r[0] == k]
        print(f"[swap · {k}] 합격 {sum(r[2] for r in g)}/{len(g)} 쓸기 중앙 {np.median([r[3] for r in g]):g} 최대 {max(r[3] for r in g)} 최대 차이 중앙 {np.median([r[4] for r in g]):.2f} 가장 큰 것 {max(r[4] for r in g):.2f} 밖 최대 {max(r[5] for r in g):.2f}")
    print('끝', time.strftime('%F %T'), f'{time.time() - t:.0f}초')
