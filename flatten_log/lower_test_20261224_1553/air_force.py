"""오전 실제 쓸기 4번에서 날을 내리는 동안(자갈에 닿기 전) 힘이 얼마나 변했는지 구한다. 기준은 sweep 과 같이 내리기 직전에 멈춰 있던 0.5초의 평균."""
import csv, json, time, numpy as np
print(time.strftime("%F %T"), "시작")
for d in ("1_length", "2_diagonal", "3_diagonal_retest", "4_width"):
    r = [x for x in csv.DictReader(open(f"{d}/robot.csv")) if x["stage"] == "쓸기"]
    t = np.array([float(x["time"]) for x in r])
    p = np.array([[float(x[f"pose{i}"]) for i in (1, 2, 3)] for x in r])
    f = np.array([[float(x[f"force{i}"]) for i in (1, 2, 3)] for x in r])
    plan = json.load(open(f"{d}/plan.json"))
    a = np.array(plan["gripper_poses"][0][:3])
    up = a[2] + 45 - plan["act"][5]
    near = np.linalg.norm(p - [a[0], a[1], up], axis=1)
    hold = np.flatnonzero(near < 0.3)
    if not len(hold):
        print(d, "멈춘 구간 없음, 가장 가까운 거리", near.min().round(2)); continue
    last = hold[-1]
    k = hold[t[hold] > t[last] - 0.5]
    rest = f[k].mean(0)
    end = np.flatnonzero((np.arange(len(t)) > last) & (p[:, 2] < a[2] + 0.1))[0]
    down = np.arange(last + 1, end + 1)
    e, depth = np.linalg.norm(f[down] - rest, axis=1), up - p[down, 2]
    print(d, f"기준 흔들림 {np.linalg.norm(f[k] - rest, axis=1).max():.2f} N | 내린 거리 {depth[-1]:.1f} mm, {t[down[-1]] - t[down[0]]:.1f}초, 표본 {len(down)}, 간격 {np.median(np.diff(t[down])) * 1000:.0f} ms")
    for lo, hi in ((0, 5), (5, 10), (10, 15), (15, 20), (20, 30)):
        q = (depth >= lo) & (depth < hi)
        if q.any():
            print(f"   {lo:2d}~{hi:2d} mm: 힘 변화 최대 {e[q].max():.2f}, 중앙 {np.median(e[q]):.2f} N")
print(time.strftime("%F %T"), "끝")
