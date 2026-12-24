"""쓸기 도중 그리퍼·카메라가 인도 옆 물건(롤러, 블록)과 닿는지. 형상은 로봇 모형(URDF)의 메시, 물건 높이는 2026-12-23 20:47 영상. 로봇 없음."""
import os, sys, time, warnings, xml.etree.ElementTree as E; warnings.filterwarnings('ignore')
D = os.environ['D'] = os.path.expanduser('~/cobot2_ws/log/live_height_20261223_204703'); R = os.path.expanduser('~/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten'); os.chdir(os.path.expanduser('~/cobot2_ws/C_1_second_project')); sys.path[:0] = [D, R, R + '/test']
from base import *
from scipy.ndimage import maximum_filter
from scipy.spatial.transform import Rotation as Ro
from ament_index_python.packages import get_package_share_directory as share
from paving_flatten import site as sites, sand_sim as sim, planner, gripper, height_map as hm
from paving_flatten.evaluate import WALLS
here = os.path.dirname(os.path.abspath(__file__)); print(time.strftime('%F %T'))
# ---- 그리퍼 모형: 플랜지(link_6) 좌표의 점
r = E.parse(here + '/robot.urdf').getroot(); J = {j.find('child').get('link'): j for j in r.findall('joint')}
def org(o):
    T = np.eye(4)
    if o is not None: T[:3, 3] = [float(x) for x in o.get('xyz', '0 0 0').split()]; T[:3, :3] = Ro.from_euler('xyz', [float(x) for x in o.get('rpy', '0 0 0').split()]).as_matrix()
    return T
def pose(link, q):
    T = np.eye(4)
    while link != 'link_6':
        j = J[link]; A = org(j.find('origin'))
        if j.get('type') == 'revolute':
            m = j.find('mimic'); a = q * (float(m.get('multiplier')) if m is not None else 1); X = np.eye(4); X[:3, :3] = Ro.from_rotvec(a * np.array([float(x) for x in j.find('axis').get('xyz').split()])).as_matrix(); A = A @ X
        T, link = A @ T, j.find('parent').get('link')
    return T
def stl(f):
    b = open(f, 'rb').read(); n = int(np.frombuffer(b[80:84], '<u4')[0]); return np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([('n', '<f4', 3), ('t', '<f4', (3, 3)), ('a', '<u2')]))['t'].astype(float)
def fill(t, d=.003):                                                    # 삼각형 면을 3 mm 간격의 점으로
    out = [t.reshape(-1, 3)]; n = np.ceil(np.linalg.norm(np.stack([t[:, 1] - t[:, 0], t[:, 2] - t[:, 0], t[:, 2] - t[:, 1]], 1), axis=2).max(1) / d).astype(int)
    for k in np.unique(np.clip(n, 1, 60)):
        a, b = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing='ij'); ok = a + b <= k; a, b = a[ok] / k, b[ok] / k; s = t[np.clip(n, 1, 60) == k]; out.append((s[:, None, 0] + a[None, :, None] * (s[:, None, 1] - s[:, None, 0]) + b[None, :, None] * (s[:, None, 2] - s[:, None, 0])).reshape(-1, 3))
    return np.concatenate(out)
def model(q):
    P = {}
    for l in r.findall('link'):
        n = l.get('name')
        if n in J and (n.startswith('rg2') or n in ('bracket_link', 'camera_link')):
            for v in l.findall('collision'):
                g = v.find('geometry')[0]
                if g.tag == 'mesh': f = g.get('filename')[10:].split('/', 1); p = fill(stl(share(f[0]) + '/' + f[1]))
                else: h = np.array([float(x) for x in g.get('size').split()]) / 2; p = np.stack(np.meshgrid(*[np.linspace(-x, x, max(2, int(2 * x / .003) + 1)) for x in h], indexing='ij'), -1).reshape(-1, 3)
                T = pose(n, q) @ org(v.find('origin')); P[n] = p @ T[:3, :3].T * 1000 + T[:3, 3] * 1000
    return P
open_y = lambda q: [np.ptp(np.concatenate([model(q)[k] for k in ('rg2_left_inner_finger', 'rg2_right_inner_finger')])[:, i]) for i in (0, 1)]
def width(q):                                                           # 두 손가락 끝(가장 아래 8 mm) 사이의 빈 폭
    P = model(q); a, b = P['rg2_left_inner_finger'], P['rg2_right_inner_finger']; m = max(a[:, 2].max(), b[:, 2].max()) - 8; i = int(np.argmax(np.abs(a.mean(0) - b.mean(0))[:2])); a, b = a[a[:, 2] > m, i], b[b[:, 2] > m, i]
    return max(a.min() - b.max(), b.min() - a.max()), i, m + 8
qs = np.linspace(-.5, 1.1, 33); ws = [width(q)[0] for q in qs]; q0 = np.interp(19.6, *zip(*sorted(zip(ws, qs)))); w, axis, tip = width(q0)
print(f'손가락 사이 {w:.1f} mm 일 때 관절 {q0:.3f} rad, 손가락이 벌어지는 축 = 공구 {"XY"[axis]}, 플랜지에서 손가락 끝까지 {tip:.1f} mm (팀 기준 228)')
P = model(q0); C = pose('camera_color_optical_frame', q0)[:3, 3] * 1000 - [0, 0, 228]; print('모형의 카메라 자리', C.round(1), '보정 행렬', np.load(D + '/ref/handeye_jhk.npy')[:3, 3].round(1))
G = np.concatenate(list(P.values())); names = np.concatenate([[k] * len(v) for k, v in P.items()]); G[:, 2] -= 228                 # 그리퍼 기준점(플랜지 + 228 mm)이 0. 이 폭에서 손가락 끝은 그보다 아래
keep = np.unique((G // 4).astype(int), axis=0, return_index=True)[1]; G, names = G[keep], names[keep]                 # 4 mm 간격으로 솎음
print('그리퍼 기준점에서 위로 올라간 높이마다 그리퍼의 반폭 mm (공구 X, 공구 Y)'); up = -G[:, 2]
for a in range(-20, 200, 20):
    s = (up >= a) & (up < a + 20); print(f'  {a:3d}~{a + 20:3d}: X {np.abs(G[s, 0]).max():.0f}, Y {np.abs(G[s, 1]).max():.0f}' if s.any() else f'  {a}: 없음')
# ---- 물건: 로봇 높이 = 카메라 높이 - 9.7
Q = np.concatenate([base(d).reshape(-1, 3) for d in depth[:6]]); Q = Q[np.isfinite(Q).all(1)]; Q = Q[np.random.default_rng(0).permutation(len(Q))]; x0, y0, c = 240., -300., 2.; n = (260, 260)
i = ((Q[:, :2] - (x0, y0)) / c).astype(int); ok = ((Q[:, :2] > (x0, y0)) & (i < n)).all(1); H = np.full(n, -99.); np.maximum.at(H, tuple(i[ok].T), Q[ok, 2] - 9.7); area = sites.Area(304.79, 80.21, (509.63, -116.12), 1.1)
def near(act, M, steps=9):
    """쓸기 동안 그리퍼 점의 높이 - 그 자리 물건의 높이(M). 가장 작은 값과 그 부분."""
    a, b = map(np.array, gripper.from_stroke(act, area)); best = (np.inf,); rot = G @ hm.posx_to_matrix(a)[:3, :3].T
    for s in np.linspace(0, 1, steps):
        p = rot + a[:3] + s * (b[:3] - a[:3]); k = ((p[:, :2] - (x0, y0)) / c).astype(int); ok = ((k >= 0) & (k < n)).all(1); g = np.where(ok, p[:, 2] - M[tuple(np.clip(k, 0, np.array(n) - 1).T)], np.inf); j = g.argmin()
        if g[j] < best[0]: best = (g[j], names[j], p[j].round(0).tolist())
    return best
roller = H.copy(); X, Y = np.meshgrid(x0 + c * np.arange(n[0]), y0 + c * np.arange(n[1]), indexing='ij'); mask = (X > 480) & (X < 552) & (Y < -178); print('롤러 최고 (로봇 높이)', H[mask].max().round(1)); H2 = np.where(mask, -99, H)
grow = lambda h, side: maximum_filter(h, size=2 * int(side / c) + 1)                 # 물건을 옆으로 side mm 넓혀 본다
if __name__ == '__main__':
    Z = np.load(D + '/bed_map.npz')['z']; p = sim.Params(clear=5.0); bed = sim.Bed(Z, WALLS, p); M = grow(H, 10); M2 = grow(H2, 10); print('그리퍼 점', len(G), '개, 물건은 옆으로 10 mm 넓혀 봄')
    for way, lim in (('길이', (0, 20)), ('대각선', (20, 70)), ('폭', (70, 90))):
        t = time.time(); act = planner.plan(bed, np.random.default_rng(0), max_strokes=1, way=lim)[0][0]; g = near(act, M, 25); print(way, np.round(act, 1).tolist(), f'미는 양 {sim.sweep(Z, act, p)[1][0]:.1f} mL, 계획 {time.time() - t:.0f}초, 물건과의 높이 차 최소 {g[0]:.0f} mm ({g[1]}, {g[2]})', flush=True)
    A = planner.candidates(np.random.default_rng(1), Z.mean() + 1.5, 4000, True); A = sim.limit(A, p=p); A = A[sim.fits(A, p=p) & (np.minimum(A[:, 5], A[:, 6]) > 17)][:400]; g = np.array([[near(a, m)[0] for m in (M, M2)] for a in A])
    b = g[:, 0].argmin(); print(f'무작위 쓸기 {len(A)}개: 닿는 쓸기 {np.sum(g[:, 0] < 0)}개, 롤러를 빼면 {np.sum(g[:, 1] < 0)}개. 높이 차 최소 {g[:, 0].min():.0f} / {g[:, 1].min():.0f} mm. 가장 가까운 쓸기 {np.round(A[b], 1).tolist()} {near(A[b], M, 25)[1:]}')
