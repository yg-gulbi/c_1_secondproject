"""F8-9 판정: 가상 로봇 기록에서 관절 6, 팔 거리, 실제 간격, 옆 이동 높이, 자리마다 걸린 시간을 구한다. python3 check_run.py run2"""
import csv, glob, json, sys, numpy as np
run = sys.argv[1]; f = glob.glob(run + "/node/*/robot.csv")[-1]; rows = list(csv.DictReader(open(f)))
col = lambda k: np.array([[float(r[f"{k}{i}"]) for i in range(1, 7)] for r in rows]); P, J, t, S = col("pose"), col("joint"), np.array([float(r["time"]) for r in rows]), [r["stage"] for r in rows]
d = np.hypot(np.hypot(P[:, 0], P[:, 1]), P[:, 2] + 214)
print(f"6번 축 {J[:, 5].min():.1f} ~ {J[:, 5].max():.1f}도, 3번 축 {J[:, 2].min():.1f} ~ {J[:, 2].max():.1f}도, 어깨-손목 최대 {d.max():.1f} mm")
for s in dict.fromkeys(S):
    k = [i for i, x in enumerate(S) if x == s]; print(f"  {s}: {t[k[-1]] - t[k[0]]:.0f}초, 6번 축 {J[k, 5].min():.0f} ~ {J[k, 5].max():.0f}도, 거리 {d[k].min():.0f} ~ {d[k].max():.0f}")
tr = np.load(run + "/trace.npz")["trace"]; side = np.hypot(*np.diff(tr[:, 1:3], axis=0).T); low = tr[1:, 7] > -5          # 날끝이 벽 돌기 윗면(35) 아래 (WALL 30.3 기준 깊이 -4.7)
print(f"날끝이 돌기 윗면보다 낮을 때 옆으로 움직인 최대 {side[low].max():.3f} mm / 0.02초")
asked = json.load(open(run + "/world.json"))["asked"]; res = json.load(open(glob.glob(run + "/node/*/result.json")[-1]))
real = [a for a in asked if "모서리" in a["text"]]
for r, a in zip(res, real): print(r["spot"], r["what"], "계획", {k: round(v, 1) for k, v in r["planned_mm"].items()}, "실제", [round(g, 2) for g in a["gaps"] if g < 10], "실제 깊이", round(a["deep"], 1), "최대 차이", round(max(abs(m - r["planned_mm"][w]) for w, m in r["measured_mm"].items()), 2))
