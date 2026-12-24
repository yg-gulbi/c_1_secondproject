"""오전 실제 쓸기 4번에서, 깊이 지도로 구한 자갈 3 mm 위까지 빠르게(20 mm/s) 내리고 그 아래만 2 mm/s 로 내렸다면 걸렸을 시간. 가속은 속도의 2배 (move 와 같음)."""
import json, time, numpy as np
print(time.strftime("%F %T"), "시작")
R = "/home/yg-gulbi/cobot2_ws/log/real_stroke_20261224_104501/"
def took(d, v):
    a = 2 * v
    return 2 * np.sqrt(d / a) if d < v * v / a else d / v + v / a
for d in ("1_length", "2_diagonal", "3_diagonal_retest", "4_width"):
    act, z = np.array(json.load(open(R + d + "/plan.json"))["act"]), np.load(R + d + "/plan.npz")["before"]
    u, v = (np.indices(z.shape) + .5) * 2; s, c = np.sin(np.radians(act[4])), np.cos(np.radians(act[4])); du, dv = u - act[0], v - act[1]
    k = (np.abs(du * s + dv * c) < 37.5 + 5) & (np.abs(du * c - dv * s) < 5)
    top = z[k].max(); near = max(top + 3 + 37.5 * np.tan(np.radians(abs(act[7]))), act[5]); near = min(near, 45)
    old, new = took(45 - act[5], 2), took(45 - near, 20) + (took(near - act[5], 2) if near > act[5] else 0)
    print(f"{d:18s} 날 높이 {act[5]:.1f}, 날 아래 자갈 최고 {top:.1f} -> {near:.1f} mm 까지 빠르게 | {old:.1f}초 -> {new:.1f}초")
print(time.strftime("%F %T"), "끝")
