"""GP-8: 담금질을 CPU 와 GPU 에서 같은 시간 돌려 바꿔 본 횟수와 경로의 점수를 견준다. 로봇은 움직이지 않는다. docs/parts/flatten/fast-anneal.md

python3 test/bench_route_fast.py --out 폴더 [--devices cpu gpu auto] [--lanes 128 192 256] [--per-sm 2] [--quick 0.7] [--seconds 30] [--workers 8] [--kinds whole crater half narrow] [--first 5000] [--n 3]
지형마다 빈 경로에서 시작한다. 점수는 12조건으로 다시 잰 값이고 작을수록 좋다. 5000번대는 연습 지형이다. 값을 고른 뒤의 확인은 9000번대로 한다.
"""
import argparse
import csv
import itertools
import os
import sys
import time
from datetime import datetime

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from eval_region import WALLS, scene
from paving_flatten import cuda, flow, region, repair, route, route_fast as rf, sand_sim as sim


def job(kind, seed):
    """연습 지형 하나를 처음부터 고르는 일. 반환 (route.Planner, 규칙 후보)."""
    bed, area, blocks, target, z, robot = scene(kind, np.random.default_rng(seed), sim.Params(), None)
    task = region.task(bed, area, blocks, target, robot)
    world = repair.ground(z, task, WALLS, robot.params())
    task.target = region.goal(task, world.z, None)
    q = route.Planner(world, task, flow.plan(world.z, task).level, repair.LAST)
    return q, rf.rules(q, world.z)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--devices", nargs="+", default=["cpu", "gpu", "auto"], choices=("cpu", "gpu", "auto"))
    ap.add_argument("--lanes", nargs="+", type=int, default=[cuda.LANES], help="GPU 블록 하나의 스레드 수")
    ap.add_argument("--per-sm", nargs="+", type=int, default=[cuda.PER_SM], help="SM 하나에서 한꺼번에 도는 담금질 수")
    ap.add_argument("--quick", nargs="+", type=float, default=[rf.QUICK], help="조건 넷으로 찾는 비율. 0 이면 처음부터 12조건")
    ap.add_argument("--seconds", type=float, default=route.SECONDS)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--kinds", nargs="+", default=["whole", "crater", "half", "narrow"], choices=("whole", "half", "narrow", "crater"))
    ap.add_argument("--first", type=int, default=5000)
    ap.add_argument("--n", type=int, default=3)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "run.log"), "a", buffering=1) as log:
        def say(s):
            print(s, flush=True)
            log.write(f"{datetime.now().astimezone().isoformat(timespec='seconds')} {s}\n")
        say(f"시작 {vars(a)} CPU 스레드 {os.cpu_count()}")
        try:
            plans = [(d, *x) for d in a.devices for x in itertools.product(a.lanes if d != "cpu" else [0], a.per_sm if d != "cpu" else [0], a.quick)]
            rows = []
            for kind, seed in itertools.product(a.kinds, range(a.first, a.first + a.n)):
                q, rule = job(kind, seed)
                for device, lanes, per, quick in plans:
                    cuda.LANES, cuda.PER_SM = lanes or cuda.LANES, per or cuda.PER_SM
                    rf.search(q, rule, [[]], np.random.default_rng(0), steps=2, workers=1, device=device, quick=quick)      # 컴파일을 미리 해 둔다
                    t = time.monotonic()
                    found, stats = rf.search(q, rule, [[]], np.random.default_rng(seed), a.seconds, workers=a.workers, device=device, quick=quick)
                    t, best = time.monotonic() - t, q.empty
                    for _, acts in found[:route.KEEP]:
                        r = q.extend(q.empty, acts)
                        best = min(best, q.shortest(r), key=lambda x: x.cost) if r else best
                    rows.append(dict(kind=kind, seed=seed, device=device, lanes=lanes, per_sm=per, quick=quick, before=round(q.now, 3), score=round(best.cost, 3), worst_mm=round(float(q.task.worst(best.z())), 3), strokes=len(best.acts),
                                     seconds=round(t, 1), **{k: stats.get(k, "") for k in ("tried", "tried_gpu", "chains", "launch_s", "no_gpu")}, used=stats["device"]))
                    say(str(rows[-1]))
            with open(os.path.join(a.out, "result.csv"), "w", newline="") as f:
                w = csv.DictWriter(f, rows[0])
                w.writeheader()
                w.writerows(rows)
            for p in plans:
                g = [r for r in rows if (r["device"], r["lanes"], r["per_sm"], r["quick"]) == p]
                say(f"평균 {dict(zip(('device', 'lanes', 'per_sm', 'quick'), p))}: 점수 {np.mean([r['score'] for r in g]):.3f}, 최대 차이 {np.mean([r['worst_mm'] for r in g]):.2f} mm, 바꿔 본 횟수 {np.mean([r['tried'] for r in g]):.0f} (GPU {np.mean([r['tried_gpu'] for r in g]):.0f})")
        except BaseException as e:
            say(f"오류 {e!r}")
            raise
        finally:
            say("종료")


if __name__ == "__main__":
    main()
