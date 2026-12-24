"""F15-5 ~ F15-7: python3 test/eval_repair.py --out 폴더 [--first 2000] [--n 100]. 지정한 영역만 쓰는 성적을 잰다."""
import argparse
import csv
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime

os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from paving_flatten import repair, sand_sim as sim
from paving_flatten.evaluate import NOISE, WALLS

U, V = np.meshgrid(*((np.arange(n) + 0.5) * sim.CELL for n in sim.SHAPE), indexing="ij")


def one(job):
    kind, seed = job
    rng, t = np.random.default_rng(seed), time.perf_counter()
    real = sim.Params(dig=rng.uniform(0.5, 3.5), repose=rng.uniform(26, 38), moving=rng.uniform(12, 26), shift=rng.uniform(0, 3))
    level, blocks, height = rng.uniform(19, 27), [], None
    if kind == "F15-5":
        n = rng.uniform(80, 200)
        u = rng.uniform(0, 304 - n)
        area, z = (u, u + n, 0, 80), sim.terrain(rng, level)
    else:                                                              # 고른 자갈에 발자국
        z = level + rng.normal(0, 0.3, sim.SHAPE)
        a, b = rng.uniform(40, 80) / 2, rng.uniform(30, 50) / 2
        near = 75 * rng.integers(1, 3) if kind == "F15-7" else 0
        cu, cv = rng.uniform(near + a + 5, 300 - a), rng.uniform(b, 80 - b)
        foot = ((U - cu) / a) ** 4 + ((V - cv) / b) ** 4 < 1
        z -= rng.uniform(3, 8) * foot
        pad = 5
        if kind != "pressed":                                          # 밟힌 자갈은 둘레 15 mm 로 밀려난다. pressed 는 사라진다
            pad = 15
            ring = (((U - cu) / (a + pad)) ** 4 + ((V - cv) / (b + pad)) ** 4 < 1) & ~foot & (U > near)
            z[ring] += (level - z[foot]).sum() / ring.sum()
        z = sim.relax(z, real)
        area = (max(cu - a - pad, near + 2), min(cu + a + pad, 304), max(cv - b - pad, 0), min(cv + b + pad, 80))
        height = level
        if near:
            blocks = [(0, near, 0, 80)]
            z[repair.covered(blocks)] = level + 15
    world = repair.make(z, WALLS, blocks, real)
    acts, end, r = repair.run(world, lambda b: b.z + rng.normal(0, NOISE, z.shape), WALLS, area, rng, height, blocks)
    top = repair.covered(blocks)
    rim, lost = end.amount()
    w, pushed = world, [0.0]                                           # 실제 자갈 성질로 다시 계산한 민 양
    for a in acts:
        pushed.append(float(sim.sweep(w.z, a, real)[1][0]))
        w = w.push(a)
    return dict(kind=kind, seed=seed, why=r["why"], strokes=len(acts), before=float(repair.worst(z, area, height)), after=float(repair.worst(end.z, area, height)), middle=float(np.abs(repair.windows(repair.off(end.z, area, height))).max()), beside=float(np.abs(repair.edges(end.z, area, height)).max(initial=0)),
                first="" if not acts else repair.name(acts[0]), out_low=r["outside"][0], out_high=r["outside"][1], short_mL=r["short_mL"],
                on_block_mL=float((end.z - z)[top].sum() * sim.CELL ** 2 / 1000), wall_mL=rim, pushed_mL=max(pushed), lost_mL=lost, clear=bool(not acts or repair.clear(acts, blocks).all()),
                length_mm=area[1] - area[0], width_mm=area[3] - area[2], seconds=time.perf_counter() - t)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--first", type=int, default=2000)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--side", type=float, help="점수에서 벽 옆 띠의 무게")
    ap.add_argument("--jobs", type=int, default=14)
    ap.add_argument("--kinds", nargs="+", default=["F15-5", "F15-6", "F15-7", "pressed"])
    a = ap.parse_args()
    if a.side is not None:
        repair.SIDE = a.side
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "run.log"), "a", buffering=1) as log:
        def say(s):
            print(s, flush=True)
            log.write(f"{datetime.now().astimezone().isoformat(timespec='seconds')} {s}\n")
        say(f"시작 {vars(a)}")
        try:
            with ProcessPoolExecutor(a.jobs) as ex:
                rows = list(ex.map(one, [(k, s) for k in a.kinds for s in range(a.first, a.first + a.n)]))
            with open(os.path.join(a.out, "result.csv"), "w", newline="") as f:
                w = csv.DictWriter(f, rows[0])
                w.writeheader()
                w.writerows(rows)
            for k in a.kinds:
                g = [r for r in rows if r["kind"] == k]
                q = lambda n: np.array([r[n] for r in g])
                say(f"{k} 합격 {(q('after') <= 1).sum()}/{len(g)} 이유 {dict(zip(*np.unique(q('why'), return_counts=True)))} 쓸기 중앙/최대 {np.median(q('strokes')):.0f}/{q('strokes').max()} "
                    f"가운데만 {(q('middle') <= 1).sum()} 벽 옆만 {(q('beside') <= 1).sum()} 전 {np.median(q('before')):.2f} 후 {np.median(q('after')):.2f} 최대 {q('after').max():.2f} 밖 {np.median(q('out_low')):.1f}/{np.median(q('out_high')):.1f} "
                    f"블록 위 최대 {q('on_block_mL').max():.3f} 벽 위 최대 {q('wall_mL').max():.2f} 떨어짐 최대 {q('lost_mL').max():.3f} 민 양 최대 {q('pushed_mL').max():.1f} (15 넘음 {(q('pushed_mL') > 15).sum()}) 블록 간격 {q('clear').all()} 초 {q('seconds').mean():.1f}")
        except Exception as e:
            say(f"오류 {e!r}")
            raise
        finally:
            say("종료")
