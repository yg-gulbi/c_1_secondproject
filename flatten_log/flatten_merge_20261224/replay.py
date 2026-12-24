"""2026-12-24 21:14 PPO 실기의 입력(사진, 높이 지도)을 코드에 다시 넣고, 그때 로봇이 낸 값과 비교한다. 로봇에는 연결하지 않는다.
사용: python -I replay.py 코드폴더 실험기록폴더(c1_logs) 결과.json PyTorch가_있는_python"""
import glob, json, os, sys, tempfile, types
code, logs, out, torch_python = sys.argv[1:5]
os.environ.pop("PYTHONNOUSERSITE", None)                     # 이 PC 의 PyTorch 는 사용자 폴더에 있다
sys.path[:0] = [code] + [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
import cv2
import numpy as np
from paving_flatten import choose, flatten_node, gap_node, planner, sand_sim as sim
assert gap_node.__file__.startswith(code), gap_node.__file__
tmp, got = tempfile.mkdtemp(), {"strokes": {}, "gaps": {}}

# 1. 정책이 고른 쓸기
run = f"{logs}/flatten/20261224_211407_312691"
me = types.SimpleNamespace(policy=f"{logs}/real_ppo/ppo_best.pt", python=torch_python, out=tmp)
for k in range(1, 16):
    d, plan = np.load(f"{run}/choose_{k}.npz"), json.load(open(f"{run}/plan_{k}.json"))
    p = sim.Params(clear=float(d["clear"]), dig=float(d["dig"]))
    act = choose.gentle(d["z"], flatten_node.Flatten.choose(me, d["z"], int(d["n"]), p, int(d["flip"])), p)
    got["strokes"][k] = {"act": act.tolist(), "logged": plan["act"], "score": planner.score(d["z"])[1]}

# 2. 사진에서 잰 날과 벽의 간격. GapNode.run 을 그대로 부르고 카메라와 로봇만 기록으로 바꾼다
for folder in sorted(glob.glob(f"{logs}/measure_gap/20261224_21*")):
    name, images = os.path.basename(folder), sorted(glob.glob(folder + "/color_*.png"))
    done = os.path.exists(folder + "/gap.json")
    ref = json.load(open(folder + "/gap.json")) if done else None
    base = ref or last
    g = gap_node.GapNode.__new__(gap_node.GapNode)
    text = []
    if done:
        tcp = ref["tcp"]
    else:                                                    # 실패한 기록에는 gap.json 이 없어 run.log 의 자세를 읽는다
        line = open(folder + "/run.log").read().splitlines()[0]
        tcp = json.loads(line.split("그리퍼 자세=")[1].split("]")[0] + "]")
    for k, v in dict(images=[cv2.imread(f) for f in images], frames=len(images), timeout=1.0, K=np.array(base["K"]), topic="replay", handeye=f"{logs}/T_gripper2camera.npy",
                     site=f"{code}/config/site.json", area_name="lower", bed=f"{logs}/real_ppo/bed_final4.json", plan=[0.0] * 3, out=tempfile.mkdtemp(dir=tmp),
                     log=text.append, read_pose=lambda tcp=tcp: list(tcp), create_subscription=lambda *a, **k: None, destroy_subscription=lambda *a: None).items():
        setattr(g, k, v)
    try:
        r = g.run()
        assert isinstance(r, dict), type(r)
        row = {"gap": list(r["gap_mm"].values()), "tip": r["tip"], "center": list(r["center"]), "yaw": r["yaw"], "studs": r["studs"]}
    except ValueError as e:
        row = {"error": str(e)}
    row["logged"] = {"gap": list(ref["gap_mm"].values()), "tip": ref["tip"], "center": ref["center"], "yaw": ref["yaw"], "studs": ref["studs"]} if done else {"error": open(folder + "/run.log").read().strip().splitlines()[-1]}
    got["gaps"][name], last = row, base
json.dump(got, open(out, "w"), ensure_ascii=False, indent=1)

far = lambda a, b: float(np.abs(np.subtract(a, b)).max())
print(f"코드 {code}")
print(f"쓸기 15개: 기록과의 차이 최대 {max(far(s['act'], s['logged']) for s in got['strokes'].values()):.2e} (mm, 도)")
ok = [r for r in got["gaps"].values() if "gap" in r and "gap" in r["logged"]]
print(f"간격 {len(ok)}/{len(got['gaps'])}번: 기록과의 차이 최대 간격 {max(far(r['gap'], r['logged']['gap']) for r in ok):.2e} mm, 날끝 {max(far(r['tip'], r['logged']['tip']) for r in ok):.2e}, 인도 {max(far(r['center'], r['logged']['center']) for r in ok):.2e} mm")
for n, r in got["gaps"].items():
    if "error" in r or "error" in r["logged"]:
        print(f"  {n}: 지금 {r.get('error', '성공')} | 그때 {r['logged'].get('error', '성공')}")
