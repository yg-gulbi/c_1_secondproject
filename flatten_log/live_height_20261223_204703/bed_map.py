"""실제 자갈을 height_map 프로그램에 넣어 인도 전체 높이 지도(152 x 40칸)를 만든다."""
import json, os, sys, time, warnings; warnings.filterwarnings('ignore'); D = os.environ['D']; sys.path.insert(0, D)
from base import *
from paving_flatten import site as sites, sand_sim as sim
print(time.strftime('%F %T'), '시작')
px = {'TL': (346, 292.5), 'TR': (954.5, 256), 'BR': (961, 417), 'BL': (357.5, 451)}; WALL_Z = 30.3          # 벽 윗면 안쪽 모서리 (±1 화소)
def at(p, z0): r = np.array([(p[0]-K[0,2])/K[0,0], (p[1]-K[1,2])/K[1,1], 1.0]) @ T[:3,:3].T; return (T[:3,3] + r*(z0-T[2,3])/r[2])[:2]
q = {k: at(p, WALL_Z) for k, p in px.items()}; n = np.linalg.norm; L1, L2, W1, W2 = n(q['TR']-q['TL']), n(q['BR']-q['BL']), n(q['TL']-q['BL']), n(q['TR']-q['BR'])
yaw = np.degrees([np.arctan2(*(q[b]-q[a])[::-1]) for a, b in (('TL', 'TR'), ('BL', 'BR'))]); c = np.mean(list(q.values()), 0); L_, W_ = (L1+L2)/2, (W1+W2)/2
print('안쪽 길이', L1.round(1), L2.round(1), ' 폭', W1.round(1), W2.round(1), ' 가운데', c.round(1), ' 각도', yaw.round(2))
area = sites.register(sites.load('ws_cobot2/src/paving_flatten/config/site.json', 'lower'), {'x0': c[0]-L_/2, 'x1': c[0]+L_/2, 'y0': c[1]-W_/2, 'y1': c[1]+W_/2, 'yaw': yaw.mean()}); print('도면에 맞춘 구역', area)
pts = np.concatenate([base(d)[230:470, 320:990].reshape(-1, 3) for d in depth]); t = time.time()
h = hm.build(area.to_local(pts), area.length, area.width); g = hm.plan_grid(h, sim.SHAPE, sim.CELL); print(f'확인된 칸 {h.known:.1%} 유효 {h.valid} 계획 지도 {g.shape} 계산 {time.time()-t:.2f}초 점 {len(pts)}개')
each_g = np.stack([hm.plan_grid(hm.build(area.to_local(base(d)[230:470, 320:990].reshape(-1, 3)), area.length, area.width, min_points=1), sim.SHAPE, sim.CELL) for d in depth]); print('한 장씩 만든 지도의 칸별 흔들림', np.std(each_g, 0).mean().round(2), 'mm')
s = g[1:-1, 1:-1]; A = 304 * 80 / 1000
print('높이 평균 %.2f  중앙 %.2f  최저 %.1f  최고 %.1f  표준편차 %.2f' % (s.mean(), np.median(s), s.min(), s.max(), s.std()), ' 인도 1 mm =', round(A, 1), 'mL')
for k, a, b in (('로봇 쪽 끝 (원래 면)', 4, 30), ('로봇 쪽 더미', 45, 90), ('드러난 바닥', 125, 170), ('먼 쪽 더미', 215, 245), ('먼 쪽 끝 (원래 면)', 262, 298)):
    z = g[a//2:b//2, 5:35]; print(f'{k:16s} u {a}~{b}: 중앙 {np.median(z):.1f}  5~95% {np.percentile(z,5):.1f}~{np.percentile(z,95):.1f}')
np.savez_compressed(D + '/bed_map.npz', z=g, cell=sim.CELL, center=area.center, yaw=area.yaw, size=(area.length, area.width), state=h.state, raw=h.z)
json.dump({'corners_px': px, 'corners_base': {k: v.tolist() for k, v in q.items()}, 'length': [L1, L2], 'width': [W1, W2], 'center': c.tolist(), 'yaw': yaw.tolist(), 'mean': float(s.mean())}, open(D + '/bed_map.json', 'w'), indent=1)
