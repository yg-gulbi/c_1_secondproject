"""V2-8, V2-17, V2-18: 지정한 영역을 고르는 성적을 잰다. docs/parts/flatten/design-v2.md

python3 test/eval_region.py --out 폴더 [--kinds whole half narrow crater real long] [--maps real.npz] [--first 3000] [--n 100] [--no-rules] [--greedy] [--seconds 60] [--workers 1] [--device auto] [--given] [--last 15]
--last 는 영역 보수 요청 전체의 쓸기 한도 (1~15회).
자갈 성질은 계획이 모르게 바꾸고, 찍은 지도에는 칸마다 0.3 mm 잡음을 넣는다.
"""
import argparse
import csv
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime

os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from paving_flatten import flow, planner, region, repair, sand_sim as sim
from paving_flatten.evaluate import NOISE, WALLS
from paving_flatten.site import Area

BED = Area(304.79, 80.21, (508.19, -120.36), 0.3)                      # 2026-12-24 21:14 에 잰 아래쪽 인도
KINDS = ("whole", "half", "narrow", "crater", "real", "long")


def at(u, v, long, wide, yaw=0.0, bed=BED):
    """인도 좌표의 네모 → BASE 네모."""
    return Area(long, wide, tuple(float(x) for x in bed.to_base([u, v])), bed.yaw + yaw)


def scene(kind, rng, real, z):
    """(인도, 영역, 블록들, 목표, 지도, 로봇)"""
    bed, blocks, robot = BED, [], region.Robot()
    target = rng.uniform(19, 27)
    level = target + rng.uniform(-0.5, 0.5)
    if kind == "real":                                                 # 비교 기준 (repair.py) 과 같게 지금 평균으로 고른다
        return bed, bed, blocks, float(z.mean()), z, robot
    if kind == "long":                                                 # 폭 전체가 300 mm 까지 닿는 거리
        bed = Area(900.0, 80.21, BED.center, 0.0)
        side = abs(BED.center[1]) + BED.width / 2
        robot = region.Robot(near=0.0, far=float(np.hypot(side, 150)), moves=True)
    shape = int(bed.length // sim.CELL), int(bed.width // sim.CELL)
    if kind != "crater":
        z = planner.rough(sim.terrain(rng, level, shape), rng.uniform(2, 12))
        if kind == "half":
            return bed, at(rng.uniform(75, 230), 40.1, 150, 80.21, bed=bed), blocks, target, z, robot
        if kind == "narrow":
            return bed, at(rng.uniform(70, 235), rng.uniform(20, 60), rng.uniform(60, 140), 40, rng.uniform(-90, 90), bed), blocks, target, z, robot
        return bed, bed, blocks, target, z, robot
    # 고른 자갈의 돌린 크레이터와 옆의 블록 줄 (75 x 24 mm 세 장씩 한 줄이나 두 줄)
    rows, yaw = rng.integers(1, 3), rng.uniform(-25, 25)
    blocks = [at(37.5 + 76 * i, v, 75, 24, bed=bed) for i in range(rows) for v in (13.4, 40.1, 66.8)]
    end, a, b = 76.0 * rows, rng.uniform(40, 80) / 2, rng.uniform(30, 50) / 2
    cu, cv = rng.uniform(end + a + 20, 290 - a), rng.uniform(b, 80 - b)
    U, V = region.grid(shape)
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    x, y = (U - cu) * c + (V - cv) * s, (V - cv) * c - (U - cu) * s
    foot = (x / a) ** 4 + (y / b) ** 4 < 1
    z = level + rng.normal(0, 0.3, shape) - rng.uniform(3, 8) * foot
    if rng.random() < 0.5:                                             # 절반은 밟힌 자갈이 둘레 15 mm 로 밀려나고, 나머지는 사라진다
        ring = ((x / (a + 15)) ** 4 + (y / (b + 15)) ** 4 < 1) & ~foot & (U > end + 3)
        z[ring] += (level - z[foot]).sum() / ring.sum()
    z = sim.relax(z, real)
    z[region.covered([region.local(k, bed) for k in blocks], shape)] = level + 15
    z[(U < end + 1) & (z < level + 10)] = level                        # 블록 사이 틈
    return bed, at(cu, cv, 2 * a + 30, 2 * b + 30, yaw, bed), blocks, target, z, robot


def one(job):
    kind, seed, z, how, *last = job
    how = dict(how)
    if last:
        repair.LAST = last[0]
    rng, t = np.random.default_rng(seed), time.perf_counter()
    real = dict(dig=rng.uniform(0.5, 3.5), repose=rng.uniform(26, 38), moving=rng.uniform(12, 26), shift=rng.uniform(0, 3))
    if kind == "rough":                                                # V2-17: 비교 기준과 같은 난수로 만든 지형
        z = planner.rough(sim.terrain(rng, rng.uniform(19, 27)), rng.uniform(2, 12))
        bed, area, blocks, target, robot = BED, BED, [], float(z.mean()), region.Robot()
    else:
        bed, area, blocks, target, z, robot = scene(kind, rng, sim.Params(**real), z)
    task, p = region.task(bed, area, blocks, target, robot), robot.params(**real)
    world = repair.ground(z, task, WALLS, p)                           # 쓸기 전에 연석 위로 무너질 자갈은 미리 무너져 있다
    spill, z = np.array(world.amount()), world.z
    given = how.pop("given", False)
    if not given or kind in ("rough", "real"):
        task.target = region.goal(task, z, None)
    acts, end, out = repair.run(world, lambda b: b.z + rng.normal(0, NOISE, z.shape), task, float(WALLS.mean()), rng, **how)
    w, pushed, gap, on = world, [0.0], [np.inf], ~task.ground
    for a in acts:                                                     # 실제 자갈 성질로 다시 계산한 민 양과 블록까지의 실제 거리
        pushed.append(float(sim.sweep(w.z, a, p)[1][0]))
        w = w.push(a)
        half = np.array([p.half_thick, p.blade / 2] if a[4] == region.LENGTH else [p.blade / 2, p.half_thick])
        gap += [float(region.apart(*((a[:2] + a[2:4]) / 2), *(np.abs(a[2:4] - a[:2]) / 2 + half), k)) for k in task.blocks]
    rim, lost = np.array(end.amount()) - spill
    on_block = float((end.z - z)[on].sum() * region.ML)
    kinds = [s["kind"] for s in out["steps"]]
    return dict(kind=kind, seed=seed, why=out["why"], strokes=len(acts), before=float(task.worst(z)), after=float(task.worst(end.z)), rough=float(planner.score(z)[1]) if z.shape == sim.SHAPE else np.nan,
                work=flow.plan(z, task).work, level=out["level"] - task.target, mean=float(z[task.region].mean() - task.target), short_mL=out["short_mL"], extra_mL=out["extra_mL"], fill_mL=out["fill_mL"], remove_mL=out["remove_mL"],
                on_block_mL=on_block, wall_mL=rim - on_block, lost_mL=lost, pushed_mL=max(pushed), gap_mm=min(gap), zones=len(out["zones"]), fixed=out["fixed"],
                rule=sum("규칙" in k for k in kinds), looks=1 + sum(s["looked"] for s in out["steps"]), ahead=sum("앞" in k for k in kinds), area_mm2=out["judged_mm2"], lost_mm2=out["lost_mm2"], seconds=time.perf_counter() - t), z, end.z


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--kinds", nargs="+", default=["whole", "half", "narrow", "crater"], choices=(*KINDS, "rough"))
    ap.add_argument("--maps", help="실제 지도 묶음 (npz). real 에 쓴다")
    ap.add_argument("--first", type=int, default=3000)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--jobs", type=int, default=14)
    ap.add_argument("--greedy", action="store_true", help="경로를 담금질하지 않고 한 번씩 골라 만든다")
    ap.add_argument("--seconds", type=float, help="담금질 시간 (s). 비우면 route.SECONDS")
    ap.add_argument("--device", default="auto", help="담금질 계산 장치: auto(GPU, 없으면 C), cuda, c, numpy")
    ap.add_argument("--workers", type=int, default=1, help="지형 하나에서 계산을 나눌 프로세스 수")
    ap.add_argument("--given", action="store_true", help="영역 평균 대신 지형을 만들 때 정한 목표로 고른다")
    ap.add_argument("--no-rules", action="store_true", help="규칙 후보를 뺀다")
    ap.add_argument("--last", type=int, choices=range(1, repair.LAST + 1), default=repair.LAST, help="요청 전체의 쓸기 한도")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "run.log"), "a", buffering=1) as log:
        def say(s):
            print(s, flush=True)
            log.write(f"{datetime.now().astimezone().isoformat(timespec='seconds')} {s}\n")
        say(f"시작 {vars(a)} LIMIT={planner.LIMIT} STOP={planner.STOP} {region.Robot()} repair={ {k: getattr(repair, k) for k in dir(repair) if k.isupper()} }")
        try:
            how, todo = dict(rules=not a.no_rules, given=a.given, method="greedy" if a.greedy else "anneal", seconds=a.seconds, workers=a.workers, device=a.device), []
            for k in a.kinds:
                if k == "real":
                    maps = np.load(a.maps)
                    todo += [(k, 7000 + i, maps[f], how, a.last) for i, f in enumerate(maps.files)]
                else:
                    todo += [(k, s, None, how, a.last) for s in range(a.first, a.first + a.n)]
            with ProcessPoolExecutor(a.jobs) as ex:
                res = list(ex.map(one, todo))
            rows = [r[0] for r in res]
            with open(os.path.join(a.out, "result.csv"), "w", newline="") as f:
                w = csv.DictWriter(f, rows[0])
                w.writeheader()
                w.writerows(rows)
            np.savez_compressed(os.path.join(a.out, "maps.npz"), **{f"{r['kind']}_{r['seed']}_{n}": m.astype(np.float32) for r, *z in res for n, m in zip(("before", "after"), z)})
            out = {}
            for k in a.kinds:
                g = [r for r in rows if r["kind"] == k]
                q = lambda n: np.array([r[n] for r in g])
                ok, told = q("after") <= planner.LIMIT, np.isin(q("why"), ["short", "extra"])
                out[k] = dict(n=len(g), passed=int(ok.sum()), passed_15=int((ok & (q("strokes") <= 15)).sum()), told=int((told & ~ok).sum()), why={str(x): int(n) for x, n in zip(*np.unique(q("why"), return_counts=True))}, strokes=float(np.median(q("strokes"))), strokes_max=int(q("strokes").max()),
                              before=float(np.median(q("before"))), after=float(np.median(q("after"))), after_max=float(q("after").max()), on_block_max=float(q("on_block_mL").max()), on_block_over=int((q("on_block_mL") > 0.1).sum()),
                              wall_max=float(q("wall_mL").max()), lost_max=float(q("lost_mL").max()), pushed_max=float(q("pushed_mL").max()), pushed_over=int((q("pushed_mL") > 15).sum()), gap_min=float(q("gap_mm").min()),
                              zones=int(q("zones").max()), fixed=int(q("fixed").sum()), rule=float(q("rule").sum() / max(q("strokes").sum(), 1)), ahead=int(q("ahead").sum()), seconds=float(q("seconds").mean()))
                say(f"{k} {json.dumps(out[k], ensure_ascii=False)}")
            with open(os.path.join(a.out, "summary.json"), "w") as f:
                json.dump(out, f, ensure_ascii=False, indent=1)
        except Exception as e:
            say(f"오류 {e!r}")
            raise
        finally:
            say("종료")


if __name__ == "__main__":
    main()
