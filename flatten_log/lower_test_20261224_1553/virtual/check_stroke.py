"""쓸기에서 내리는 시간과 팔 거리, 비스듬히 움직인 구간. python3 check_stroke.py auto far_end3"""
import csv, glob, json, sys, numpy as np
for name in sys.argv[1:]:
    f = glob.glob(f"stroke/{name}/node/*/robot.csv"); f = [x for x in f if "쓸기" in open(x).read()][-1]; rows = [r for r in csv.DictReader(open(f)) if r["stage"] == "쓸기"]
    P = np.array([[float(r[f"pose{i}"]) for i in range(1, 7)] for r in rows]); t = np.array([float(r["time"]) for r in rows]); z = P[:, 2]
    act = json.load(open(f"stroke/{name}/world.json"))["act"]; end = act[5] + 47.3 - 9.7; j = np.flatnonzero(z < end + 0.1)[0]; i = np.flatnonzero(z[:j] > 82.5)[-1]
    k = np.flatnonzero(np.abs(np.gradient(z[i:j], t[i:j])) < 0.3); print(name, f"내리기 {z[i]:.1f} -> {z[j]:.1f} mm, {t[j] - t[i]:.1f}초 (멈춰서 힘을 재는 0.8초는 제외). 전에는 {(z[i] - z[j]) / 2:.1f}초 (2 mm/s)")
    W = np.load(f"stroke/{name}/world.npz")["trace"]; print("  어깨-손목 최대", np.hypot(np.hypot(W[:, 1], W[:, 2]), W[:, 3] + 214).max().round(1), "mm. 로봇에서 가장 먼 수평 거리", np.hypot(W[:, 1], W[:, 2]).max().round(1))
    side = np.hypot(*np.diff(W[:, 1:3], axis=0).T) > 0.02; low = side & (W[1:, 3] < 181.9) & (W[1:, 3] > end + 3); print("  쓸기가 아니면서 182 mm 아래에서 옆으로 움직인 높이", (W[1:, 3][low].min().round(1), W[1:, 3][low].max().round(1)) if low.any() else "없음")
