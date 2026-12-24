import os, sys; D = os.environ['D']; sys.path.insert(0, D)
from base import *
import cv2, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']; plt.rcParams['axes.unicode_minus'] = False
print('카메라 위치', T[:3, 3].round(1), '아래로 향한 각', round(float(np.degrees(np.arccos(-T[2, 2]))), 2), '도')
print('장마다 흔들림(같은 화소 표준편차 중앙값)', round(float(np.nanmedian(np.nanstd(each, 0))), 2), 'mm')
box = {'책상 오른쪽': (1110, 1270, 330, 480), '책상 오른쪽 아래': (880, 1040, 560, 710), '도로판 왼쪽': (330, 560, 120, 230), '도로판 오른쪽': (700, 1000, 100, 200)}
for k, (a, b, c, d) in box.items():
    q = B[c:d, a:b].reshape(-1, 3); q = q[np.isfinite(q[:, 2])]; z = q[:, 2]; q = q[np.abs(z - np.median(z)) < 8]
    A = np.c_[q[:, :2] - q[:, :2].mean(0), np.ones(len(q))]; c_ = np.linalg.lstsq(A, q[:, 2], rcond=None)[0]
    print(f'{k:12s} X{q[:,0].mean():.0f} Y{q[:,1].mean():.0f}  Z 중앙 {np.median(z):.1f}  5~95% {np.percentile(z,5):.1f}~{np.percentile(z,95):.1f}  기울기 X {np.degrees(np.arctan(c_[0])):.2f}° Y {np.degrees(np.arctan(c_[1])):.2f}°')
im = cv2.cvtColor(cv2.imread(D + '/color.jpg'), cv2.COLOR_BGR2RGB)
fig, ax = plt.subplots(2, 1, figsize=(12.8, 9.6), layout='constrained')
ax[0].imshow(im[200:500, 270:1080], extent=(270, 1080, 500, 200)); s = ax[1].imshow(B[200:500, 270:1080, 2], extent=(270, 1080, 500, 200), cmap='turbo', vmin=8, vmax=60); fig.colorbar(s, ax=ax[1], label='BASE 높이 (mm)')
fig.savefig(D + '/look.png', dpi=100)
