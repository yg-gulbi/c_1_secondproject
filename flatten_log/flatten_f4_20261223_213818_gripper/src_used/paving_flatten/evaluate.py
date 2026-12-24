"""F3-5, F4-2: 무작위 지형에서 쓸기 계획 성적을 잰다. 자갈 높이는 고정하지 않고 지형마다 바꾼다.

python3 -m paving_flatten.evaluate --out 폴더 [--height 19 27] [--n 100] [--jobs 8] [--first 1000]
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


def one(job):
    mode, seed, height = job
    mean = np.random.default_rng(seed + 20000).uniform(*height)
    z = sim.terrain(np.random.default_rng(seed), mean)
    t = time.perf_counter()
    acts, beds = planner.plan(sim.Bed(z, WALLS), np.random.default_rng(seed + 10000), MODES[mode])
    (ok0, r0, w0), (ok1, r1, w1) = planner.score(z), planner.score(beds[-1].z)
    low = min((a[5:7].min() - sim.Params().blade / 2 * np.tan(np.radians(abs(a[7]))) for a in acts), default=np.nan)
    row = dict(mode=mode, seed=seed, height=mean, flat=planner.flat(beds[-1].z), strokes=len(acts), lowest_blade=low - mean, ok_before=ok0, ok_after=ok1,
               rmse_before=r0, rmse_after=r1, worst_before=w0, worst_after=w1,
               volume_error=abs(beds[-1].map.sum() - beds[0].map.sum()) / z.sum(), seconds=time.perf_counter() - t)
    row["on_wall_mL"], row["lost_mL"] = beds[-1].amount()
    return row, np.array(acts), z, beds[-1].z


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--modes", nargs="+", choices=MODES, default=list(MODES))
    ap.add_argument("--height", nargs=2, type=float, default=[19.0, 27.0], help="자갈 평균 높이의 범위 (BASE mm)")
    ap.add_argument("--first", type=int, default=1000, help="첫 지형 번호. 0~99 는 계획 방식을 고를 때 썼다")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    log = open(os.path.join(a.out, "run.log"), "a", buffering=1)

    def say(text):
        print(text, flush=True)
        log.write(f"{datetime.now().astimezone().isoformat(timespec='seconds')} {text}\n")

    say(f"시작 지형 {a.first}~{a.first + a.n - 1} 자갈 높이={a.height} walls={WALLS.tolist()} params={sim.Params()}")
    with ProcessPoolExecutor(a.jobs) as ex:
        res = list(ex.map(one, [(m, s, a.height) for m in a.modes for s in range(a.first, a.first + a.n)]))
    rows = [r[0] for r in res]
    with open(os.path.join(a.out, "result.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)
    summary = {}
    for m in a.modes:
        g = [r for r in rows if r["mode"] == m]
        summary[m] = dict(passed=int(sum(r["flat"] and r["lost_mL"] <= 0.1 for r in g)), n=a.n,
                          **{k: float(np.median([r[k] for r in g])) for k in ("strokes", "ok_before", "ok_after", "rmse_before", "rmse_after", "worst_after", "seconds", "on_wall_mL")},
                          on_wall_max=float(max(r["on_wall_mL"] for r in g)), lost_max=float(max(r["lost_mL"] for r in g)), lowest_blade=float(np.nanmin([r["lowest_blade"] for r in g])),
                          ok_worst=float(min(r["ok_after"] for r in g)), worst_max=float(max(r["worst_after"] for r in g)), volume_error_max=float(max(r["volume_error"] for r in g)))
        say(f"{m} {summary[m]}")
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    pick = sorted((r for r in res if r[0]["mode"] == a.modes[-1]), key=lambda r: r[0]["ok_after"])
    pick = [pick[0], pick[len(pick) // 2]]
    fig, ax = plt.subplots(4, 1, figsize=(10, 11), layout="constrained")
    for i, (r, _, z0, z1) in enumerate(pick):
        for k, (z, n) in enumerate(((z0, "쓸기 전"), (z1, f"쓸기 {r['strokes']}번 뒤"))):
            im = ax[2 * i + k].imshow(z.T - z.mean(), origin="lower", extent=(0, 304, 0, 80), cmap="RdBu_r", vmin=-5, vmax=5)
            ax[2 * i + k].set(title=f"{('가장 나쁜', '중간')[i]} 지형 {r['seed']} · {n} · ±1.5 mm 안 {r[('ok_before', 'ok_after')[k]]:.0%}",
                              xlabel="길이 u (mm)", ylabel="폭 v (mm)")
    fig.colorbar(im, ax=ax, label="평균과의 높이 차 (mm)", shrink=0.6)
    fig.savefig(os.path.join(a.out, "result.png"), dpi=90)
    say("종료")


if __name__ == "__main__":
    main()
