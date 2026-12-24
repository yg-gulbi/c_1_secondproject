"""모은 기록의 첫 지형 12개(번호 순서 그대로)와 실제로 찍은 자갈 2개를 같은 색 눈금으로 그린다."""
import sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, numpy as np
from matplotlib.colors import LinearSegmentedColormap
from paving_flatten import planner
print('시작', time.strftime('%F %T'))
plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'axes.unicode_minus': False, 'text.color': '#262626', 'axes.labelcolor': '#555555', 'xtick.color': '#777777', 'ytick.color': '#777777'})
D, L = '/home/yg-gulbi/cobot2_ws/log/rl_first_20261224_1410/', '/home/yg-gulbi/cobot2_ws/log/'
cmap = LinearSegmentedColormap.from_list('d', ['#0d366b', '#2a78d6', '#9ec5f4', '#efefef', '#f2a3a3', '#d03b3b', '#7a1a1a'])
panels = []
for k in range(100000, 100012):
    d = np.load(D + 'play0/%d.npz' % k); z = d['z'][0].astype(float)
    panels.append((z, '%d번  평균 %.0f mm · 최대 차이 %.0f mm · %d번 쓸어 끝' % (k - 99999, d['mean'][0], planner.score(z)[1], len(d['acts']))))
    print(k, bool(d['flat']), len(d['acts']), '최대 차이 %.1f' % planner.score(z)[1])
for f, key, name in (('live_height_20261223_204703/bed_map.npz', 'z', '12월 23일'), ('real_stroke_20261224_104501/1_length/result.npz', 'before', '12월 24일')):
    z = np.load(L + f)[key]; panels.append((z - z.mean(), '실제 자갈 %s  평균 %.0f mm · 최대 차이 %.0f mm' % (name, z.mean(), planner.score(z)[1])))
fig = plt.figure(figsize=(13.5, 9.6), facecolor='white')
g = fig.add_gridspec(6, 3, height_ratios=[1, 1, 1, 1, .32, 1], left=.045, right=.985, top=.885, bottom=.115, hspace=.62, wspace=.09)
for i, (z, t) in enumerate(panels):
    ax = fig.add_subplot(g[i // 3 if i < 12 else 5, i % 3 if i < 12 else i - 12])
    im = ax.imshow(z.T, origin='lower', extent=(0, 304, 0, 80), cmap=cmap, vmin=-12, vmax=12, aspect='equal', interpolation='nearest')
    ax.set_title(t, fontsize=9.5, loc='left', pad=4, color='#262626'); ax.set_xticks([0, 100, 200, 300]); ax.set_yticks([0, 80]); ax.tick_params(labelsize=7.5, length=2)
    for s in ax.spines.values(): s.set_color('#cccccc')
fig.text(.045, .955, '학습에 쓰는 자갈 지형 (시뮬레이션, 번호 순서대로 12개)', fontsize=15, weight='bold')
fig.text(.045, .925, '위에서 내려다본 인도 하나. 가로 304 mm, 세로 80 mm. 빨강은 평균보다 높은 곳, 파랑은 낮은 곳', fontsize=10.5, color='#555555')
fig.text(.045, .285, '비교: 카메라로 찍은 실제 자갈 (손으로 쌓은 것)', fontsize=12, weight='bold')
cax = fig.add_axes([.70, .175, .27, .018]); cb = fig.colorbar(im, cax=cax, orientation='horizontal', ticks=[-12, -6, 0, 6, 12]); cb.outline.set_visible(False)
cb.ax.tick_params(labelsize=8.5, length=2); cb.set_label('평균 높이와의 차이 (mm)', fontsize=9.5)
fig.savefig(D + 'maps.png', dpi=130); print('끝', time.strftime('%F %T'))
