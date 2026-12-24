"""오늘 찍은 실제 자갈에서 첫 쓸기를 고르는 과정을 planner.plan 과 같은 순서로 풀어 보여 준다. 로봇 명령 없음."""
import json, os, sys, time
import numpy as np
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from paving_flatten import planner, sand_sim as sim
O = os.path.dirname(os.path.abspath(__file__)); D = '/home/yg-gulbi/cobot2_ws/log/'
Z = np.load(D + 'live_height_20261223_204703/bed_map.npz')['z']; WALL = [29.9, 31.7, 30.1, 30.4]; print(time.strftime('%F %T'))
way = lambda a: np.degrees(np.arctan2(np.abs(a[..., 3] - a[..., 1]), np.abs(a[..., 2] - a[..., 0])))                       # 길이 방향 0도, 폭 방향 90도
kind = lambda w: np.where(w < 20, '길이', np.where(w > 70, '폭', '대각선'))
bed = sim.Bed(Z, WALL); rng = np.random.default_rng(0); p = bed.p
def rate(acts):
    out, peak = sim.sweep(bed.z, acts, p); return np.where((peak <= 15) & sim.fits(acts, p=p), planner.cost(out), np.inf)
a = planner.candidates(rng, Z.mean() + p.dig); c = rate(a); top = a[np.argsort(c)[:10]]; b = planner.refine(rng, top); d = rate(b)
A, C = np.concatenate([a, b]), np.concatenate([c, d]); pick = []
for i in np.argsort(C):
    if len(pick) == 6: break
    if all(np.abs(A[i] - A[k])[:5].max() > 15 for k in pick): pick.append(i)
new = [bed.push(A[i]) for i in pick]; worth = [float(planner.cost(n.z)) + n.amount()[0] + 10 * n.amount()[1] for n in new]; k = int(np.argmin(worth)); best = A[pick[k]]
same = planner.plan(sim.Bed(Z, WALL), np.random.default_rng(0), max_strokes=1)[0][0]; print('planner.plan 과 같은 쓸기인가', np.allclose(same, best))
print(f'점수(작을수록 평평) 지금 {float(planner.cost(Z)):.2f}, 무작위 300개 중 최고 {c.min():.2f}, 다듬은 200개 중 최고 {d.min():.2f}, 벽까지 넣어 고른 것 {worth[k]:.2f}')
print('최종 후보 6개 점수', np.round(worth, 2).tolist())
print(f'고른 쓸기: 날 각도 {best[4]:.0f}도, 이동 방향 {way(best):.0f}도(길이 0, 폭 90), 거리 {np.hypot(*(best[2:4]-best[:2])):.0f} mm, 높이 평균보다 {best[5]-Z.mean():+.1f} -> {best[6]-Z.mean():+.1f} mm, 기울기 {best[7]:.1f}도')
w = kind(way(a)); print('무작위 300개의 이동 방향별 최고 점수', {n: (int((w == n).sum()), round(float(c[w == n].min()), 2)) for n in ('길이', '대각선', '폭')})
R = json.load(open(D + 'flatten_f4_20261223_213818_gripper/real_gravel.json')); acts = np.array([x for r in R for x in r['acts']]); w = kind(way(acts)); print(f'오늘 자갈의 전체 계획 24개, 쓸기 {len(acts)}번의 이동 방향', {n: f'{(w == n).mean():.0%}' for n in ('길이', '대각선', '폭')}, '| 날 각도 |yaw| 중앙', np.median(np.abs(acts[:, 4])).round(0))
for y in (0, 30, 60, 90): h = 37.5 * np.cos(np.radians(y)) + 2.5 * np.sin(np.radians(y)) + 1; print(f'날 각도 {y}도: 폭 방향으로 움직일 수 있는 거리 {80 - 2 * h:.0f} mm')

import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams.update({'font.family': ['Noto Sans CJK JP', 'DejaVu Sans'], 'axes.unicode_minus': False, 'font.size': 11})
fig, ax = plt.subplots(3, 1, figsize=(11, 10.2), layout='constrained', sharex=True); lo, hi = np.percentile(Z, [1, 99]); INK, HOT = '#3d3d3a', '#d9480f'
def arrows(x, acts, color, lw, alpha=1.0):
    for q in acts: x.annotate('', q[2:4], q[:2], arrowprops=dict(arrowstyle='-|>', mutation_scale=9, color=color, lw=lw, alpha=alpha, shrinkA=0, shrinkB=0))
for x, z in zip(ax, (Z, Z, new[k].z)): im = x.imshow(z.T, origin='lower', extent=(0, 304, 0, 80), cmap='Blues', vmin=lo, vmax=hi); x.set_ylabel('폭 방향 (mm)')
arrows(ax[0], sim.limit(a)[:40], INK, 1.0, .75); ax[0].set_title('1. 시작점, 방향, 날 각도가 제각각인 후보 300개를 만든다 (그림에는 40개)', loc='left')
arrows(ax[1], sim.limit(b)[::4], INK, .8, .35); arrows(ax[1], top, HOT, 1.8); ax[1].set_title('2. 가장 평평해지는 10개(주황)를 남기고, 조금씩 바꾼 200개(회색, 그림에는 50개)를 더 해 본다', loc='left')
arrows(ax[2], [best], HOT, 2.2); t = np.radians(best[4]); h = 37.5 * np.array([np.sin(t), np.cos(t)])
for q, s, n in ((best[:2], (0, (4, 2)), '날의 시작 위치'), (best[2:4], '-', '날의 끝 위치')): ax[2].plot([q[0] - h[0], q[0] + h[0]], [q[1] - h[1], q[1] + h[1]], ls=s, color=HOT, lw=2.2, label=n)
ax[2].legend(loc='upper right', framealpha=.95); ax[2].set_title(f'3. 벽까지 넣어 다시 계산하고 1등을 고른다: 날 {best[4]:.0f}°, 이동 방향 {way(best):.0f}°. 배경은 쓸고 난 뒤의 예상 높이', loc='left'); ax[2].set_xlabel('인도 길이 방향 (mm)')
for x in ax: x.set_xlim(0, 304); x.set_ylim(0, 80)
fig.colorbar(im, ax=ax, label='자갈 높이 (카메라 기준 mm)', shrink=.6); fig.savefig(O + '/how_chosen.png', dpi=110)
