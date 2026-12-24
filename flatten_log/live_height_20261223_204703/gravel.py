"""자갈이 깔린 부분과 돌기가 드러난 부분, 벽 윗면의 높이를 잰다. 화소 위치는 color.jpg 에서 읽은 값."""
import csv, json, os, sys, warnings; warnings.filterwarnings('ignore'); D = os.environ['D']; sys.path.insert(0, D)
from base import *
import cv2, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']; plt.rcParams['axes.unicode_minus'] = False
Z = B[..., 2]; H, W = Z.shape; im = cv2.imread(D + '/color.jpg'); hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
def poly(p, shrink=1.0):
    p = np.array(p, float); c = p.mean(0); m = np.zeros((H, W), np.uint8); cv2.fillPoly(m, [np.round(c + (p - c) * shrink).astype(int)], 1); return m > 0
def strip(a, b, half):
    a, b = np.array(a, float), np.array(b, float); d = (b - a) / np.linalg.norm(b - a); n = np.array([-d[1], d[0]]) * half; return poly([a - n, b - n, b + n, a + n])
bed = poly([(356, 295), (949, 262), (956, 410), (362, 446)]); core = cv2.erode(bed.astype(np.uint8), np.ones((13, 13))) > 0        # 벽에서 6화소(3 mm) 안쪽
green = (hsv[..., 0] > 65) & (hsv[..., 0] < 95) & (hsv[..., 1] > 110) & bed
patch = poly([(585, 285), (722, 280), (720, 395), (592, 398)]); near = cv2.dilate(patch.astype(np.uint8), np.ones((31, 31))) > 0
left, right = core & (u < 560) & ~near, core & (u > 745) & ~near
walls = {'도로 쪽 벽': strip((300, 276), (975, 240), 9), '바깥쪽 벽': strip((368, 467), (890, 434), 9), '로봇 쪽 벽': strip((313, 285), (322, 465), 18), '먼 쪽 벽': strip((972, 265), (977, 400), 9)}
reg = {**walls, '자갈 (로봇 쪽 절반)': left, '자갈 (먼 쪽 절반)': right, '돌기 드러난 곳 전체': cv2.erode(patch.astype(np.uint8), np.ones((9, 9))) > 0,
       '책상': poly([(1110, 330), (1270, 330), (1270, 480), (1110, 480)]), '도로판': poly([(330, 120), (1000, 100), (1000, 190), (330, 220)])}
rows = []; print('카메라', T[:3, 3].round(1), ' 같은 화소 장간 흔들림', np.nanmedian(np.nanstd(each, 0)).round(2), 'mm')
for k, m in reg.items():
    z = Z[m]; z = z[np.isfinite(z)]; rows.append([k, *np.nanmean(B[m][:, :2], 0).round(1), *np.round([np.median(z), z.mean(), z.std(), np.percentile(z, 1), np.percentile(z, 99)], 2), len(z)])
    print(f'{k:16s} Z 중앙 {rows[-1][3]:6.2f} 평균 {rows[-1][4]:6.2f} 표준편차 {rows[-1][5]:.2f}  1~99% {rows[-1][6]:.1f}~{rows[-1][7]:.1f}  {len(z)}화소')
# 초록 돌기 하나하나
c = cv2.HoughCircles(cv2.GaussianBlur(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), (3, 3), 0), cv2.HOUGH_GRADIENT, 1, 22, param1=80, param2=12, minRadius=6, maxRadius=12)
c = [x for x in (c[0] if c is not None else []) if patch[int(x[1]), int(x[0])] and green[int(x[1])-4:int(x[1])+5, int(x[0])-4:int(x[0])+5].mean() > .8]
s = np.array([np.nanmean(Z[int(y)-3:int(y)+4, int(x)-3:int(x)+4]) for x, y, _ in c]); print('돌기', len(c), '개 가운데 높이', np.sort(s).round(1).tolist(), '중앙', np.median(s).round(2), '표준편차', s.std().round(2))
w = csv.writer(open(D + '/gravel.csv', 'w')); w.writerow(['이름', 'X', 'Y', 'Z중앙', 'Z평균', 'Z표준편차', 'Z1%', 'Z99%', '화소수']); w.writerows(rows)
json.dump({'studs': [[float(a), float(b), float(z)] for (a, b, _), z in zip(c, s)]}, open(D + '/studs.json', 'w'))
fig, ax = plt.subplots(2, 1, figsize=(12.8, 9.2), layout='constrained'); e = (270, 1080, 500, 200)
ax[0].imshow(cv2.cvtColor(im, cv2.COLOR_BGR2RGB)[200:500, 270:1080], extent=e); [ax[0].plot(a, b, 'w+', ms=8) for a, b, _ in c]
q = ax[1].imshow(Z[200:500, 270:1080], extent=e, cmap='turbo', vmin=10, vmax=36); fig.colorbar(q, ax=ax[1], label='BASE 높이 (mm)'); ax[1].contour(u[200:500, 270:1080], v[200:500, 270:1080], bed[200:500, 270:1080], [.5], colors='w', linewidths=1)
fig.savefig(D + '/gravel_look.png', dpi=100)
