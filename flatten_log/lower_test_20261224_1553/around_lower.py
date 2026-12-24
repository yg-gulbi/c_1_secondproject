"""내리기 시험 여섯 자리에서 그리퍼·카메라가 인도 옆 물건과 닿는지. 모형은 around.py(2026-12-23), 물건 높이는 2026-12-24 아침 실제 영상. 로봇 없음."""
import json, os, sys, time
A = os.path.expanduser("~/cobot2_ws/log/flatten_f5_20261223_224130_one_stroke/around"); R = os.path.expanduser("~/cobot2_ws/log/real_stroke_20261224_104501"); sys.path[:0] = [A]
print(time.strftime("%F %T"), "시작", flush=True)
import around as ar, numpy as np
from paving_flatten import gripper, stroke_node as s, lower_node as ln, walkway
from paving_flatten.height_map import posx_to_matrix, transform
from paving_flatten.site import Area
raw = np.load(R + "/4_width/before/raw.npz", allow_pickle=True)
pts = transform(raw["points"].astype(float), np.array(json.load(open(R + "/4_width/before/result.json"))["T_base_cloud"]))      # 인도 둘레 30 mm 까지
print("점", pts.shape, "범위", pts.min(0).round(1), pts.max(0).round(1), flush=True)
B = json.load(open(R + "/config/bed_final2.json")); area = Area(304.79, 80.21, ((B["x0"] + B["x1"]) / 2, (B["y0"] + B["y1"]) / 2), B["yaw"])
H = np.full(ar.n, -99.); i = ((pts[:, :2] - (ar.x0, ar.y0)) / ar.c).astype(int); ok = ((pts[:, :2] > (ar.x0, ar.y0)) & (i < ar.n)).all(1); np.maximum.at(H, tuple(i[ok].T), pts[ok, 2] - gripper.CAMERA_HIGH)
print("아침 영상에서 잰 칸", (H > -99).sum(), "가장 높은 곳", H.max().round(1)); near30 = H > -99; H = np.where(near30, H, ar.H); print("아침 영상 밖은 12-23 20:47 영상으로 채움")
M = ar.grow(H, 10); print("물건을 옆으로 10 mm 넓혀 봄. 측정된 칸", (H > -99).mean().round(2), "가장 높은 곳", H.max().round(1), flush=True)
np.savez_compressed(os.path.dirname(os.path.abspath(__file__)) + "/around_lower.npz", H=H)
def worst(a, b, steps=15):
    best = (np.inf,)
    for t in np.linspace(0, 1, steps):
        q = np.array(a) + t * (np.array(b) - np.array(a)); q[3:] = a[3:]; p = ar.G @ posx_to_matrix(q)[:3, :3].T + q[:3]
        k = ((p[:, :2] - (ar.x0, ar.y0)) / ar.c).astype(int); inside = ((k >= 0) & (k < ar.n)).all(1); m = M[tuple(np.clip(k, 0, np.array(ar.n) - 1).T)]; g = np.where(inside, p[:, 2] - m, np.inf); j = g.argmin()
        if g[j] < best[0]: best = (g[j], str(ar.names[j]), p[j].round(0).tolist(), "물건 높이", m[j].round(0), "재지 못한 칸 위의 점", int((inside & (m <= -99)).sum()), "지도 밖의 점", int((~inside).sum()))
    return best
for n in ln.SPOTS:
    u, v, yaw = ln.spot(area, n); hi, lo = (gripper.from_stroke((u, v, u, v, yaw, h, h, 0.0), area)[0] for h in (s.UP, ln.WALL - ln.DEEP))
    for name, a, b in (("오르내리기", hi, lo), ("비스듬히", s.over(hi), hi)): print(n, ln.SPOTS[n][0], name, "높이 차 최소 mm", *worst(a, b), flush=True)
print(time.strftime("%F %T"), "끝")
