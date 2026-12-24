"""벽 네 면, 블록 12개, 틈으로 보이는 모래의 높이를 잰다. 화소 위치는 color.jpg 에서 눈으로 읽은 값."""
import csv, os, sys; D = os.environ['D']; sys.path.insert(0, D)
from base import *
import cv2, warnings; warnings.filterwarnings('ignore')
Z = B[..., 2]; H, W = Z.shape
def poly(p, shrink=1.0):
    p = np.array(p, float); c = p.mean(0); m = np.zeros((H, W), np.uint8); cv2.fillPoly(m, [np.round(c + (p - c) * shrink).astype(int)], 1); return m > 0
def strip(a, b, half):
    a, b = np.array(a, float), np.array(b, float); d = (b - a) / np.linalg.norm(b - a); n = np.array([-d[1], d[0]]) * half; return poly([a - n, b - n, b + n, a + n])
rows = []
def put(name, m):
    q = B[m]; q = q[np.isfinite(q[:, 2])]; z = q[:, 2]; t = np.nanmedian(each[:, m], 1)
    rows.append([name, *q[:, :2].mean(0).round(1), round(float(np.median(z)), 2), round(float(np.percentile(z, 5)), 2), round(float(np.percentile(z, 95)), 2), round(float(np.nanstd(t)), 2), len(z)]); return z
walls = {'도로 쪽 벽': strip((300, 276), (975, 240), 9), '바깥쪽 벽': strip((368, 467), (890, 434), 9), '로봇 쪽 벽': strip((313, 285), (322, 465), 18), '먼 쪽 벽': strip((972, 265), (977, 400), 9),
         '2단 벽돌(파랑)': poly([(911, 421), (971, 418), (975, 479), (915, 482)], .75)}
for k, m in walls.items(): put(k, m)
top = [(345,292),(398,289),(450,287),(499,285),(549,283),(601,279),(652,276),(703,275),(754,272),(803,268),(855,265),(905,259),(956,256)]
bot = [(352,445),(403,441),(454,439),(504,437),(554,435),(606,431),(656,428),(708,427),(758,425),(808,419),(859,417),(909,411),(960,408)]
bl = []
for i in range(12):
    m = poly([top[i], top[i+1], bot[i+1], bot[i]], .72); z = put(f'블록 {i+1}', m); q = B[m]; A = np.c_[q[:, :2] - q[:, :2].mean(0), np.ones(len(q))]; c = np.linalg.lstsq(A, q[:, 2], rcond=None)[0]; bl.append((np.median(z), *np.degrees(np.arctan(c[:2]))))
put('블록 전체', poly([top[0], top[-1], bot[-1], bot[0]], .9))
put('책상', poly([(1110,330),(1270,330),(1270,480),(1110,480)])); put('도로판', poly([(330,120),(1000,100),(1000,190),(330,220)]))
w = csv.writer(open(D + '/heights.csv', 'w')); w.writerow(['이름', 'X', 'Y', 'Z중앙', 'Z5%', 'Z95%', '장간표준편차', '화소수']); w.writerows(rows)
for r in rows: print(f'{r[0]:14s} X{r[1]:6.1f} Y{r[2]:7.1f}  Z {r[3]:6.2f}  (5~95% {r[4]:.1f}~{r[5]:.1f})  장마다 ±{r[6]:.2f}  {r[7]}화소')
bl = np.array(bl); print('블록 사이 높이 차', bl[:, 0].min().round(1), '~', bl[:, 0].max().round(1), ' 기울기 X', bl[:, 1].min().round(2), '~', bl[:, 1].max().round(2), ' Y', bl[:, 2].min().round(2), '~', bl[:, 2].max().round(2))
# 벽돌 돌기(스터드)와 돌기 사이 면의 높이를 나눠 본다
g = cv2.cvtColor(cv2.imread(D + '/color.jpg'), cv2.COLOR_BGR2GRAY); wall1 = walls['도로 쪽 벽'] | walls['바깥쪽 벽'] | walls['로봇 쪽 벽'] | walls['먼 쪽 벽']
c = cv2.HoughCircles(cv2.GaussianBlur(g, (3, 3), 0), cv2.HOUGH_GRADIENT, 1, 22, param1=80, param2=14, minRadius=7, maxRadius=12)[0]
c = np.array([x for x in c if wall1[int(x[1]), int(x[0])]]); P = np.array([Z[int(round(y))-20:int(round(y))+21, int(round(x))-20:int(round(x))+21] for x, y, _ in c]); P = P[np.isfinite(P).all((1, 2))]
rel = P - np.median(P, (1, 2), keepdims=True); yy, xx = np.mgrid[-20:21, -20:21]; r = np.hypot(xx, yy); M = rel.mean(0)
print('돌기', len(P), '개 평균: 가운데', M[r < 5].mean().round(2), ' 가장자리 옆(12~15화소)', M[(r > 12) & (r < 15)].mean().round(2), 'mm  돌기 가운데 높이 중앙값', np.median(P[:, 20, 20]).round(2))
# 틈으로 보이는 바닥
for k, m in {'도로 쪽 틈': strip((690, 268), (800, 262), 3), '바깥쪽 틈': strip((400, 449), (470, 445), 3), '바깥쪽 틈2': strip((680, 431), (800, 425), 3)}.items():
    z = Z[m]; print(k, '가장 낮은 5%', np.nanpercentile(z, 5).round(1), ' 중앙', np.nanmedian(z).round(1))
# 벽 안쪽 모서리 → 길이, 폭, 위치
def at(p, z0): r = np.array([(p[0]-K[0,2])/K[0,0], (p[1]-K[1,2])/K[1,1], 1.0]) @ T[:3,:3].T; return (T[:3,3] + r*(z0-T[2,3])/r[2])[:2]
q = np.array([at(p, 31.0) for p in ((345,290),(957,253),(962,411),(353,447))]); n = np.linalg.norm; print('안쪽 모서리', q.round(1).tolist()); print('길이', n(q[0]-q[1]).round(1), n(q[3]-q[2]).round(1), '폭', n(q[0]-q[3]).round(1), n(q[1]-q[2]).round(1), '가운데', q.mean(0).round(1), '각도', [round(float(np.degrees(np.arctan2(*(b-a)[::-1]))), 2) for a, b in ((q[0], q[1]), (q[3], q[2]))])
