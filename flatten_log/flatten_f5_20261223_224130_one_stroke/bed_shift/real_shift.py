"""20:47 실제 영상에서 인도 네모를 일부러 옮겨 넣고, bed_shift 가 옮긴 양을 맞게 구하는지 본다. 로봇 없음."""
import os, sys, time, warnings, types; warnings.filterwarnings('ignore'); D = os.environ['D'] = os.path.expanduser('~/cobot2_ws/log/live_height_20261223_204703'); sys.path.insert(0, D); os.chdir(os.path.expanduser('~/cobot2_ws/C_1_second_project')); sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
from base import *
from paving_flatten import height_map as hmap, height_map_node as node, site as sites
P = np.concatenate([base(d)[190:510, 270:1040].reshape(-1, 3) for d in depth[:10]]); P = P[np.isfinite(P).all(1)]; print(time.strftime('%F %T'), len(P), '점'); W = 80.21; Q = 304.79
def look(du, dv, dy):
    c = sites.Area(Q, W, (509.63, -116.12), 1.1).to_base(np.array([[Q / 2 + du, W / 2 + dv]]))[0]; a = sites.Area(Q, W, tuple(c), 1.1 + dy); loc = a.to_local(P); w = hmap.build(loc + [30, 30, 0], Q + 60, W + 60, margin=0, cell=1.0); return a, loc, w, hmap.bed_shift(w, 30, Q, W)
z = look(0, 0, 0)[3]; err = []
for m in ((0, 0, 0), (3, 0, 0), (0, 3, 0), (-4, -2, 0), (0, 0, 1.0), (2, -2, 0), (6, 5, 0)):
    s = look(*m)[3]; t = np.radians(m[2]) * 71.0; want = np.array([-m[0], -m[1] + t, -m[1] - t]); err.append(np.abs(s - want)); print('네모를 옮긴 양 (u, v, 각도)', m, '-> 구한 양', s.round(1).tolist(), ' 맞는 값', want.round(1).tolist(), '멈춤' if not (np.abs(s) <= 1.5).all() else '통과')
print('오차 최대', np.max(err).round(2), 'mm')
a, loc, w, s = look(0, 0, 0); node.save(hmap.build(loc, Q, W), w, a, os.path.dirname(os.path.abspath(sys.argv[0])) if False else os.path.expanduser(sys.argv[1]), {'z_max': 45.0}, None)
