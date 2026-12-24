"""실물에서 ±1.5 mm 안에 든 비율. 1차 쓸기 뒤 30점(접촉)과 오늘 블록이 눌러 둔 면(카메라)."""
import os, sys
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H)
import numpy as np
from data import load
r = []
for d in load():
    if len(d['x']) < 30: continue
    m = (d['x'] > 370) & (d['x'] < 645); a = d['after'][m]; e = a - a.mean(); r.append([np.mean(abs(e) <= t) for t in (1, 1.5, 2, 3)] + [e.std()]); print(f"{d['name']:12s} {m.sum()}점 표준편차 {e.std():.2f}  ±1 {r[-1][0]:.0%}  ±1.5 {r[-1][1]:.0%}  ±2 {r[-1][2]:.0%}  ±3 {r[-1][3]:.0%}")
print('평균', np.round(np.mean(r, 0), 3))
z = np.load(os.environ['D'] + '/bed_map.npz')['z']
for n, a, b in (('로봇 쪽 끝(블록이 있던 면)', 4, 30), ('먼 쪽 끝(블록이 있던 면)', 262, 298)):
    q = z[a//2:b//2, 3:37]; u, v = np.meshgrid(np.arange(q.shape[0]), np.arange(q.shape[1]), indexing='ij'); A = np.c_[u.ravel(), v.ravel(), np.ones(q.size)]; f = A @ np.linalg.lstsq(A, q.ravel(), rcond=None)[0]; e = q.ravel() - q.mean(); g = q.ravel() - f
    print(f'{n}: 칸 {q.size}  표준편차 {e.std():.2f} (기울기 빼면 {g.std():.2f})  ±1.5 안 {np.mean(abs(e) <= 1.5):.0%} (기울기 빼면 {np.mean(abs(g) <= 1.5):.0%})')
