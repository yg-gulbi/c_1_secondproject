"""F12-4: F12-3 의 지형 100개가 정한 거칠기와 평균 높이에 맞는지. 로봇 명령 없음."""
import csv, time
import numpy as np
print('시작', time.strftime('%F %T'))
r = list(csv.DictReader(open('/home/yg-gulbi/cobot2_ws/log/rl_sim_20261224_1330/f12_3/result.csv')))
want = []
for x in r:
    more = np.random.default_rng(int(x['seed']) + 30000)
    assert more.uniform(12, 38) == float(x['moving']) and more.uniform(0, 3) == float(x['shift'])
    want.append(more.uniform(2, 12))
d = np.abs(np.array(want) - [float(x['worst_before']) for x in r])
print('지형 %d개, 정한 값 %.1f~%.1f mm, 차이 최대 %.3f mm, 중앙 %.4f mm' % (len(r), min(want), max(want), d.max(), np.median(d))); print('끝', time.strftime('%F %T'))
