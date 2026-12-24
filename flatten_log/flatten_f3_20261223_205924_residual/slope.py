"""오늘 찍은 실제 더미가 버티고 있는 비탈의 각도. 안식각은 적어도 이 값 이상이다."""
import os
import numpy as np
D = os.environ['D']; z = np.load(D + '/bed_map.npz')['z']; C = 2.0
for L in (5, 8, 10):                                                     # 10, 16, 20 mm 떨어진 두 점 (알갱이 3~7 mm 보다 길게)
    gu = (z[L:, L // 2:-(L - L // 2)] - z[:-L, L // 2:-(L - L // 2)]) / (L * C); gv = (z[L // 2:-(L - L // 2), L:] - z[L // 2:-(L - L // 2), :-L]) / (L * C)
    s = np.degrees(np.arctan(np.hypot(gu, gv))); print(f'기준 길이 {L*2} mm: 각도 중앙 {np.median(s):.0f}°  90% {np.percentile(s, 90):.0f}°  97% {np.percentile(s, 97):.0f}°  99% {np.percentile(s, 99):.0f}°  최대 {s.max():.0f}°')
p = z[:, 5:35].mean(1); u = (np.arange(152) + .5) * 2
for a, b, n in ((70, 135, '로봇 쪽 더미에서 구멍으로'), (165, 240, '구멍에서 먼 쪽 더미로')):
    i = (u >= a) & (u <= b); g = np.convolve(p, np.ones(3) / 3, 'same'); d = (g[8:] - g[:-8]) / 16; k = np.abs(np.where(i[4:-4], d, 0)).argmax(); print(n, f'가장 가파른 16 mm: u {u[4:-4][k]:.0f}, {np.degrees(np.arctan(abs(d[k]))):.0f}°')
