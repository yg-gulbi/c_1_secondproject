"""'실제 자갈'(real_like)을 모르는 채 시작해 끝까지 쓸었을 때 합격하는가. 시뮬레이션만, 로봇 명령 없음.

once : 처음 세운 계획을 고치지 않고 끝까지 실행
now  : 저장소 코드 그대로(planner.run). 쓸 때마다 다시 찍고 파고드는 깊이만 맞춤
fit3 : 쓸 때마다 다시 찍고 깊이, 밀린 자갈의 비탈, 닿는 위치를 모두 맞춤. 시작값은 저장소 값
known: 비탈과 닿는 위치는 실제 쓸기 4번에서 구한 값으로 시작하고, 쓸 때마다 깊이만 맞춤
old  : 확인용. 실제 자갈이 저장소 모델과 같은 종류일 때(파고듦 0.5~2.5, 비탈 26~38도) 저장소 코드
python3 closed_loop.py 이름 방식,방식 지형:개수,지형:개수 [프로세스 수]
"""
import csv, itertools, sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/adapt_20261224_1225')
from real_like import *
from concurrent.futures import ProcessPoolExecutor, as_completed
from paving_flatten.evaluate import WALLS, NOISE

L = '/home/yg-gulbi/cobot2_ws/log/'
MAPS = {'pile': np.load(L + 'live_height_20261223_204703/bed_map.npz')['z'],                       # 12-23 에 찍은 더미
        'today': np.load(L + 'real_stroke_20261224_104501/1_length/result.npz')['before']}         # 12-24 첫 쓸기 전
W2 = np.array([29.9, 31.7, 30.1, 30.4])
COMBO = list(itertools.product((0.0, 14.0, 22.0), (0.0, 1.5, 3.0)))                                 # moving(0 = 한 각도 32), shift 후보. 실제 값은 이 안에서 고르지 않는다


def adapt(world, see, walls, rng, p, fit3, max_strokes=15):
    """planner.run 과 같은 순서. p 로 시작하고 fit3 이면 비탈과 닿는 위치도 고른다."""
    z, acts, hist, err = see(world), [], [], np.zeros(len(COMBO))
    curve = {c: 0.0 for c in COMBO}
    alone = 0.0
    while not planner.flat(z, planner.STOP) and len(acts) < max_strokes:
        new, _ = planner.plan(RealBed(z, walls, p), rng, max_strokes=1)
        if not new:
            break
        world = world.push(new[0])
        before, z = z, see(world)
        if fit3:
            for i, c in enumerate(COMBO):
                q = replace(p, moving=c[0], shift=c[1])
                curve[c] = curve[c] + planner.dig_error(before, z, new[0], q)
                q = replace(q, dig=float(planner.DIGS[np.argmin(curve[c])]))
                err[i] += np.abs(RealBed(before, walls, q).push(new[0]).z - z).mean()
            c = COMBO[int(err.argmin())]
            p = replace(p, moving=c[0], shift=c[1], dig=float(planner.DIGS[np.argmin(curve[c])]))
        else:
            alone = alone + planner.dig_error(before, z, new[0], p)
            p = replace(p, dig=float(planner.DIGS[np.argmin(alone)]))
        acts += new
        hist.append((p.dig, p.moving, p.shift))
    return acts, world, p, hist


def one(job):
    mode, kind, seed = job
    rng = np.random.default_rng(seed + 20000)
    mean = rng.uniform(19, 27)
    if mode == 'old':
        real = Real(dig=rng.uniform(.5, 2.5), repose=rng.uniform(26, 38))
    else:
        real = Real(dig=rng.uniform(2.6, 3.2), repose=rng.uniform(26, 38), moving=rng.uniform(12, 16), shift=rng.uniform(2, 3))
    z0, walls = (sim.terrain(np.random.default_rng(seed), mean), WALLS) if kind == 'sim' else (MAPS[kind], W2)
    world, prng, t = RealBed(z0, walls, real), np.random.default_rng(seed + 10000), time.time()
    see = lambda b: b.z + rng.normal(0, NOISE, z0.shape)
    hist = []
    if mode == 'once':
        acts, _ = planner.plan(sim.Bed(see(world), walls), prng)
        for a in acts:
            world = world.push(a)
        p = sim.Params()
    elif mode in ('now', 'old'):
        acts, world, dig = planner.run(world, see, walls, prng)
        p = sim.Params(dig=dig)
    else:
        p = Real() if mode == 'fit3' else Real(shift=2.5, moving=14.0, dig=2.9)
        acts, world, p, hist = adapt(world, see, walls, prng, p, mode == 'fit3')
    b0, b1 = planner.score(z0), planner.score(world.z)
    rim, lost = world.amount()
    return dict(mode=mode, terrain=kind, seed=seed, passed=int(planner.flat(world.z) and lost <= .1), strokes=len(acts), worst_before=float(b0[1]), mean_after=float(b1[0]), worst_after=float(b1[1]),
                rmse_after=float(b1[2]), lost_mL=float(lost), rim_mL=float(rim), real_dig=real.dig, real_repose=real.repose, real_moving=real.moving, real_shift=real.shift,
                fit_dig=p.dig, fit_moving=getattr(p, 'moving', 0.0), fit_shift=getattr(p, 'shift', 0.0), hist=repr([tuple(round(float(x), 1) for x in h) for h in hist]), seconds=time.time() - t)


if __name__ == '__main__':
    name, modes, kinds = sys.argv[1], sys.argv[2].split(','), [k.split(':') for k in sys.argv[3].split(',')]
    n = int(sys.argv[4]) if len(sys.argv) > 4 else 14
    jobs = [(m, k, 1000 + s) for s in range(max(int(c) for _, c in kinds)) for m in modes for k, c in kinds if s < int(c)]
    t = time.time()
    print('시작', time.strftime('%F %T'), '작업', len(jobs), '합격 기준', planner.LIMIT, '멈춤', planner.STOP, '벽 간격', sim.Params().clear, flush=True)
    rows = []
    with ProcessPoolExecutor(n) as ex, open(name + '.csv', 'w', newline='') as f:
        w = None
        for x in as_completed([ex.submit(one, j) for j in jobs]):
            r = x.result()
            rows.append(r)
            if w is None:
                w = csv.DictWriter(f, r); w.writeheader()
            w.writerow(r); f.flush()
            print(f"{time.time() - t:5.0f}초 {len(rows)}/{len(jobs)} {r['mode']} {r['terrain']} {r['seed']} {'합격' if r['passed'] else '불합격'} 쓸기 {r['strokes']} 최대 {r['worst_before']:.1f}->{r['worst_after']:.2f} 밖 {r['lost_mL']:.2f}", flush=True)
    for m in modes:
        for k, _ in kinds:
            g = [r for r in rows if r['mode'] == m and r['terrain'] == k]
            a = lambda key: np.array([r[key] for r in g])
            print(f"[{m} · {k}] 합격 {a('passed').sum()}/{len(g)}  쓸기 중앙 {np.median(a('strokes')):g} 최대 {a('strokes').max()}  최대 차이 중앙 {np.median(a('worst_after')):.2f} 가장 큰 것 {a('worst_after').max():.2f}  밖 최대 {a('lost_mL').max():.2f} mL  맞춘 깊이-실제 중앙 {np.median(a('fit_dig') - a('real_dig')):+.2f}", flush=True)
    print('끝', time.strftime('%F %T'), f'{time.time() - t:.0f}초', flush=True)
