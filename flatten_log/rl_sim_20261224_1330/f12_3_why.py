"""F12-3 불합격이 어떤 조건에 몰렸는지. 로봇 명령 없음."""
import csv, time
import numpy as np
print('시작', time.strftime('%F %T'))
r = list(csv.DictReader(open('/home/yg-gulbi/cobot2_ws/log/rl_sim_20261224_1330/f12_3/result.csv')))
g = {k: np.array([float(x[k]) for x in r]) for k in ('worst_before', 'height', 'dig', 'repose', 'moving', 'shift', 'strokes', 'lost_mL', 'on_wall_mL')}
flat = np.array([x['flat'] == 'True' for x in r]); ok = flat & (g['lost_mL'] <= 0.1)
for k, cut in (('worst_before', (2, 5, 8, 10, 12.1)), ('height', (19, 21, 23, 25, 27)), ('dig', (.5, 1.5, 2.5, 3.5)), ('moving', (12, 20, 29, 38)), ('shift', (0, 1, 2, 3)), ('repose', (26, 30, 34, 38))):
    print(k, ' | '.join('%g~%g: %d/%d, 쓸기 %g' % (a, b, ok[m].sum(), m.sum(), np.median(g['strokes'][m])) for a, b in zip(cut[:-1], cut[1:]) for m in [(g[k] >= a) & (g[k] < b)]))
print('평평하지 않음 %d (15번 다 씀 %d, 쓸 것이 없다고 멈춤 %d), 흘림 0.1 mL 초과 %d' % ((~flat).sum(), (~flat & (g['strokes'] == 15)).sum(), (~flat & (g['strokes'] < 15)).sum(), (g['lost_mL'] > .1).sum()))
print('끝', time.strftime('%F %T'))
