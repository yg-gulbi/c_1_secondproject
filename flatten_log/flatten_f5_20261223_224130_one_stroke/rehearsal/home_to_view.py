"""홈 자세에서 찍는 자리까지 관절이 함께 움직일 때 그리퍼 기준점(플랜지 + 228 mm)의 자리. 로봇 모형(URDF)으로 계산. 로봇 없음."""
import os, xml.etree.ElementTree as E, numpy as np
from scipy.spatial.transform import Rotation as Ro
J = {j.get('name'): j for j in E.parse(os.path.dirname(os.path.abspath(__file__)) + '/../around/robot.urdf').getroot().findall('joint')}
def fk(q):
    T = np.eye(4)
    for i, a in enumerate(np.radians(q), 1):
        o = J[f'joint_{i}'].find('origin'); A = np.eye(4); A[:3, 3] = [float(x) * 1000 for x in o.get('xyz').split()]; A[:3, :3] = Ro.from_euler('xyz', [float(x) for x in o.get('rpy').split()]).as_matrix(); B = np.eye(4); B[:3, :3] = Ro.from_euler('z', a).as_matrix(); T = T @ A @ B
    return T[:3, 3] + 228 * T[:3, 2], np.degrees(np.arccos(np.clip(-T[2, 2], -1, 1)))
view = np.array([-21.386, 37.004, 26.924, .307, 116.135, -21.147]); print('찍는 자리', fk(view)[0].round(1), '(실제 539.2, -206.2, 274.7)')
for name, q in (('홈 0,0,90,0,90,0', [0, 0, 90, 0, 90, 0]), ('곧게 선 자세 0,0,0,0,0,0', [0] * 6)):
    P = np.array([[*fk(np.array(q) + s * (view - q))[0], fk(np.array(q) + s * (view - q))[1]] for s in np.linspace(0, 1, 101)]); k = P[:, 2].argmin(); print(name, '출발', P[0, :3].round(0), '가장 낮은 곳', P[k, :3].round(0), f'(전체의 {k}%), 그리퍼가 아래에서 기운 각도 최대 {P[:, 3].max():.0f}도, 시간 약 {np.abs(view - q).max() / 10 + 1:.0f}초')
