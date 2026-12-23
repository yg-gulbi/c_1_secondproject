"""C-1 run 121. Only the numerical planner is loaded. No ROS, USB or robot calls."""
import csv
import json
import os
import subprocess
import sys
import tempfile
from datetime import datetime
from pathlib import Path
from statistics import mean, pstdev

OUT = Path(__file__).resolve().parent
REPO = Path(os.environ["C1_REPO"]).expanduser().resolve() if os.getenv("C1_REPO") else None
REVISION = "67647404b5345a5641904ed2902ada42e3e504a1"
LOG = "d3261d9669b47d6ae080d0ca2bf77752fc00aeb5:logs/flatten/20261218_integration_flat/"
SRC = "ws_cobot1/src/paving_scraper"


def git(*args):
    return subprocess.check_output(["git", "-C", REPO, *args], text=True)


def replay():
    if REPO is None or not (REPO / ".git").exists():
        sys.exit("Set C1_REPO to the local Yarikkiri-Construction checkout. See READ_BEFORE_RUN.md.")
    head = git("rev-parse", "HEAD").strip()
    print("source", REPO, head, "data", LOG)
    if head != REVISION or git("status", "--porcelain", "--", SRC).strip():
        sys.exit(f"Expected {REVISION} with no changes under {SRC}. See READ_BEFORE_RUN.md.")
    sys.path.insert(0, str(REPO / SRC))
    from paving_scraper import flat_plan as fp

    raw = git("show", LOG + "c1_logs_precise/20261218_081921_precise.json")
    area = json.loads(raw)["areas"]["upper"]
    lines = git("show", LOG + "db_events_20261218_flat.txt").splitlines()
    events = [lines[i - 1] for i in (994, 1016, 1109, 1110, 1192, 1286, 1299)]
    assert all(" 121 " in s for s in events)
    print(*events, sep="\n")
    t = [datetime.fromisoformat(s.split()[0]) for s in events]
    total = (t[-1] - t[0]).total_seconds()
    probe = (t[2] - t[1] + (t[5] - t[4])).total_seconds()
    print("total_s", total, "probe_s", probe, "share_pct", round(100 * probe / total, 2))
    floor = area["floor_z"]
    config = fp.flat_config(floor)
    if sys.argv[1:] == ["--full"]:
        # Extend only the offline wall-clock limit to compare equal iteration counts.
        config["flat_anneal_max_s"] = 240.0
    elif sys.argv[1:]:
        raise ValueError("expected no arguments or --full")
    xs = fp.probe_xs(config)
    pre, post = area["before_points"], area["after_points"]
    for points in (pre, post):
        assert xs == [q["x"] for q in points] and len(points) == 30
    before, after = (fp.summarize(p, floor) for p in (pre, post))
    print("config", config)
    print("sd_mm", before["sd"], after["sd"], "noncontact_pre", [q["x"] for q in pre if q["stop_reason"] == "floor"])
    print("begin make_plan, historical contact inputs only", datetime.now().astimezone().isoformat())
    plan = fp.make_plan(pre, config)
    ref = area["plan"]
    keys = ("x0", "x1", "z")
    sweeps = [[s[k] for k in keys] for s in plan["sweeps"]]
    print("end make_plan", datetime.now().astimezone().isoformat(), plan["info"]["robust"])
    same = sweeps == [[s[k] for k in keys] for s in ref["sweeps"]]
    print("sweeps x0,x1,z", sweeps, "same_as_record", same, "predict_sd", plan["predict"]["sd"])
    target = ref["T"]
    assert len(fp.grid(xs, before["z"])) == 305 and plan["T_plan"] == target
    print("reference_T", target, "replayed_T", plan["T_plan"], "fixed band +/-1.5 mm")
    for offset in (0, -0.5, 0.5, -1, 1):
        z = [v + offset for v in after["z"]]
        outside = [int(x) for x, v in zip(xs, z) if abs(v - target) > 1.5]
        print("synthetic_post_offset_mm", offset, "sd", round(pstdev(z), 4), "outside", len(outside), outside)
    # Reconstruct each omitted sample using the existing interpolation and end rule.
    rows = []
    for i, (x, z) in enumerate(zip(xs, after["z"])):
        zz = after["z"]
        masked = fp.grid(xs[:i] + xs[i+1:], zz[:i] + zz[i+1:])
        estimate = masked[int(x - fp.WALL_X[0])]
        rows.append([int(x), pre[i]["stop_reason"], before["z"][i], z, round(z-target, 3),
                     round(estimate, 4), int(abs(z-target) > 1.5), int(abs(estimate-target) > 1.5)])
    print("single dropout, separate trials", len(rows), "missed", [r[0] for r in rows if r[-2:] == [1,0]],
          "false_alarm", [r[0] for r in rows if r[-2:] == [0,1]])
    print("max_reconstruction_error_mm", max(abs(r[3]-r[5]) for r in rows), "post_grid_mean_mm", mean(fp.grid(xs, after["z"])))
    with (OUT / "profile.csv").open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["x_mm","pre_reason","pre_planner_mm","post_contact_mm","post_minus_T_mm",
                    "post_if_this_x_missing_mm","outside_actual","outside_if_missing"])
        w.writerows(rows)
    print("verified contact summary, planner input and target. No camera images used.")


if __name__ == "__main__":
    sys.dont_write_bytecode = True
    with tempfile.TemporaryDirectory() as cache:
        os.environ["XDG_CACHE_HOME"] = cache
        replay()
