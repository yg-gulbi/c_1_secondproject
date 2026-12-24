"""F3-5, F4-2, F4-5, F6-2, F12-3, F13-1, F14-6: 무작위 지형에서 쓸기 계획 성적을 잰다. 자갈 높이는 고정하지 않고 지형마다 바꾼다.

python3 -m paving_flatten.evaluate --out 폴더 [--height 19 27] [--dig 0.5 3.5 --repose 26 38 --moving 12 38 --shift 0 3 [--rescan]] [--rough 2 12] [--net net.pt | --policy ppo.pt] [--n 100] [--jobs 8] [--first 1000]
"""
import argparse
import csv
import json
import os
import time
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime

import numpy as np

from . import planner, sand_sim as sim

WALLS = np.array([29.1, 30.8, 29.9, 30.4])   # BASE 높이. 2026-12-23 위·아래 인도에서 잰 벽(자갈 평균 22.5 mm 기준) 중 낮은 쪽
MODES = {"straight": False, "full": True}
NOISE = 0.3                                   # 찍은 지도의 칸별 잡음 (mm). 실제 한 장의 표준편차 0.27


def one(job):
    mode, seed, height, dig, repose, moving, shift, rough, rescan, net, look, policy = job
    rng, more = np.random.default_rng(seed + 20000), np.random.default_rng(seed + 30000)
    mean, real = rng.uniform(*height), sim.Params(dig=rng.uniform(*dig), repose=rng.uniform(*repose), moving=more.uniform(*moving), shift=more.uniform(*shift))      # real: 계획이 모르는 자갈 성질
    z = sim.terrain(np.random.default_rng(seed), mean)
    if rough:
        z = planner.rough(z, more.uniform(*rough))
    t = time.perf_counter()
    first = bed = sim.Bed(z, WALLS, real)
    plan_rng, fitted = np.random.default_rng(seed + 10000), sim.Params().dig
    if rescan:
        how = dict(look=look)
        if net:
            from .learn import judge
            how["judge"] = judge(net)
        if policy:
            from .ppo import picker
            how = dict(pick=picker(policy, WALLS))
        acts, bed, fitted = planner.run(bed, lambda b: b.z + rng.normal(0, NOISE, z.shape), WALLS, plan_rng, **how)
    else:
        acts, _ = planner.plan(sim.Bed(z, WALLS), plan_rng, MODES[mode])
        for a in acts:
            bed = bed.push(a)
    (m0, w0, r0), (m1, w1, r1) = planner.score(z), planner.score(bed.z)
    low = min((a[5:7].min() - sim.Params().blade / 2 * np.tan(np.radians(abs(a[7]))) for a in acts), default=np.nan)
    row = dict(mode=mode, seed=seed, height=mean, dig=real.dig, repose=real.repose, moving=real.moving, shift=real.shift, fitted_dig=fitted, flat=planner.flat(bed.z), strokes=len(acts), lowest_blade=low - mean, mean_before=m0, mean_after=m1,
               rmse_before=r0, rmse_after=r1, worst_before=w0, worst_after=w1,
               volume_error=abs(bed.map.sum() - first.map.sum()) / z.sum(), seconds=time.perf_counter() - t)
    row["on_wall_mL"], row["lost_mL"] = bed.amount()
    return row, np.array(acts), z, bed.z


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--modes", nargs="+", choices=MODES, default=list(MODES))
    ap.add_argument("--height", nargs=2, type=float, default=[19.0, 27.0], help="자갈 평균 높이의 범위 (BASE mm)")
    ap.add_argument("--dig", nargs=2, type=float, default=[sim.Params().dig] * 2, help="실제로 파고드는 깊이의 범위. 계획은 모른다")
    ap.add_argument("--repose", nargs=2, type=float, default=[sim.Params().repose] * 2, help="실제 안식각의 범위. 계획은 모른다")
    ap.add_argument("--moving", nargs=2, type=float, default=[sim.Params().moving] * 2, help="쓸기로 옮겨진 자갈의 실제 비탈의 범위. 계획은 모른다")
    ap.add_argument("--shift", nargs=2, type=float, default=[sim.Params().shift] * 2, help="자갈이 실제로 닿는 면이 날 중심보다 앞선 양의 범위. 계획은 모른다")
    ap.add_argument("--rough", nargs=2, type=float, help="쓸기 전 블록 폭 평균의 최대 차이의 범위 (mm). 주지 않으면 완만한 지형 그대로")
    ap.add_argument("--net", help="learn 이 만든 신경망으로 고른다 (--rescan 과 함께). 비우면 지금 방식")
    ap.add_argument("--policy", help="ppo 가 만든 정책으로 고른다 (--rescan 과 함께)")
    ap.add_argument("--look", type=int, default=6, help="벽까지 넣어 다시 계산할 후보 수 (--rescan 과 함께)")
    ap.add_argument("--rescan", action="store_true", help="한 번 쓸 때마다 다시 찍어 계획한다 (모든 방향)")
    ap.add_argument("--first", type=int, default=1000, help="첫 지형 번호. 0~99 는 계획 방식을 고를 때 썼다")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    log = open(os.path.join(a.out, "run.log"), "a", buffering=1)

    def say(text):
        print(text, flush=True)
        log.write(f"{datetime.now().astimezone().isoformat(timespec='seconds')} {text}\n")

    say(f"시작 지형 {a.first}~{a.first + a.n - 1} 자갈 높이={a.height} 파고듦={a.dig} 안식각={a.repose} 옮겨진 자갈의 비탈={a.moving} 닿는 면={a.shift} 거칠기={a.rough} 다시 찍기={a.rescan} 신경망={a.net} 후보={a.look} 정책={a.policy} walls={WALLS.tolist()} params={sim.Params()}")
    with ProcessPoolExecutor(a.jobs) as ex:
        res = list(ex.map(one, [(m, s, a.height, a.dig, a.repose, a.moving, a.shift, a.rough, a.rescan, a.net, a.look, a.policy) for m in a.modes for s in range(a.first, a.first + a.n)]))
    rows = [r[0] for r in res]
    with open(os.path.join(a.out, "result.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)
    summary = {}
    for m in a.modes:
        g = [r for r in rows if r["mode"] == m]
        summary[m] = dict(passed=int(sum(r["flat"] and r["lost_mL"] <= 0.1 for r in g)), n=a.n,
                          **{k: float(np.median([r[k] for r in g])) for k in ("strokes", "mean_before", "mean_after", "rmse_before", "rmse_after", "worst_after", "seconds", "on_wall_mL")},
                          on_wall_max=float(max(r["on_wall_mL"] for r in g)), lost_max=float(max(r["lost_mL"] for r in g)), lowest_blade=float(np.nanmin([r["lowest_blade"] for r in g])),
                          strokes_max=int(max(r["strokes"] for r in g)), mean_max=float(max(r["mean_after"] for r in g)), worst_max=float(max(r["worst_after"] for r in g)), volume_error_max=float(max(r["volume_error"] for r in g)))
        say(f"{m} {summary[m]}")
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    pick = sorted((r for r in res if r[0]["mode"] == a.modes[-1]), key=lambda r: -r[0]["worst_after"])
    pick = [pick[0], pick[len(pick) // 2]]
    fig, ax = plt.subplots(4, 1, figsize=(10, 11), layout="constrained")
    for i, (r, _, z0, z1) in enumerate(pick):
        for k, (z, n) in enumerate(((z0, "쓸기 전"), (z1, f"쓸기 {r['strokes']}번 뒤"))):
            im = ax[2 * i + k].imshow(z.T - z.mean(), origin="lower", extent=(0, 304, 0, 80), cmap="RdBu_r", vmin=-5, vmax=5)
            ax[2 * i + k].set(title=f"{('가장 나쁜', '중간')[i]} 지형 {r['seed']} · {n} · 가장 튀는 곳 {r[('worst_before', 'worst_after')[k]]:.1f} mm",
                              xlabel="길이 u (mm)", ylabel="폭 v (mm)")
    fig.colorbar(im, ax=ax, label="평균과의 높이 차 (mm)", shrink=0.6)
    fig.savefig(os.path.join(a.out, "result.png"), dpi=90)
    say("종료")


if __name__ == "__main__":
    main()
