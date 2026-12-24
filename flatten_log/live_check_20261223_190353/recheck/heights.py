"""19:03 에 찍은 깊이 3장을 옛 보정값과 새 보정값으로 다시 계산한다. 새 촬영이나 로봇 명령 없음."""
import json, os, sys
D = os.environ['D']; sys.path[:0] = [D + '/ref', 'ws_cobot2/src/paving_flatten']
import numpy as np, jhk_bed as jb
from paving_flatten import height_map as hm
L = json.load(open(D + '/live.json')); K = np.array(L['info']['k']).reshape(3, 3); depth = np.load(D + '/depth.npz')['depth']
box = {'책상 위쪽': (150, 1200, 95, 160), '책상 오른쪽': (1120, 1270, 240, 700), '도로판 왼쪽': (300, 450, 520, 640), '도로판 오른쪽': (700, 1040, 480, 600),
       '바깥 벽 윗면(+Y)': (400, 930, 235, 262), '도로 쪽 벽 윗면(-Y)': (360, 980, 452, 480), '로봇 쪽 벽 윗면': (285, 322, 300, 480), '먼 쪽 벽 윗면': (955, 1000, 285, 415),
       '깔린 블록 윗면': (350, 930, 320, 425)}
for name, f in (('옛 보정값', D + '/ref/handeye.npy'), ('새 보정값', D + '/recheck/handeye_a90600d.npy')):
    he = np.load(f); T = hm.posx_to_matrix(L['posx_before'][:6]) @ he; print('==', name, he[:3, 3].round(2))
    for k, (u0, u1, v0, v1) in box.items():
        m = np.zeros_like(depth[0]); q = []
        for d in depth:
            x = m.copy(); x[v0:v1, u0:u1] = d[v0:v1, u0:u1]; q.append(jb.points_in_base(x, K, T))
        q = np.concatenate(q); z = q[:, 2]; keep = np.abs(z - np.median(z)) < 15; q = q[keep]; c0 = q.mean(0)
        for _ in range(4):
            A = np.c_[q[:, :2] - c0[:2], np.ones(len(q))]; c = np.linalg.lstsq(A, q[:, 2], rcond=None)[0]; e = q[:, 2] - A @ c; q = q[np.abs(e) < 3 * max(e.std(), .3)]
        print(f'{k:14s} 가운데 X{c0[0]:.0f} Y{c0[1]:.0f}  Z 중앙값 {np.median(z[keep]):5.1f}  5~95% {np.percentile(z[keep], 5):5.1f}~{np.percentile(z[keep], 95):5.1f}  X기울기 {np.degrees(np.arctan(c[0])):5.2f}°')
