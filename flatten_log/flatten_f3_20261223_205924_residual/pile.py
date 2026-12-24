"""쓰는 도중 날 앞 더미가 날끝보다 얼마나 높아지는지."""
import json, os, sys
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, 'ws_cobot2/src/paving_flatten')
import numpy as np
from paving_flatten import sand_sim as sim
D = os.environ['D']; Z = np.load(D + '/bed_map.npz')['z']; Q = json.load(open(D + '/real_plan_wall_full.json'))['runs']; U, V = np.meshgrid(*((np.arange(n) + .5) * 2 for n in sim.SHAPE), indexing='ij')
def one(r):
    b = sim.Bed(Z, [29.9, 31.7, 30.1, 30.4]); out = []
    def see(new, p):
        s = np.radians(p[4]); du, dv = U - p[2], V - p[3]; m = (np.abs(du * np.cos(s) - dv * np.sin(s)) < 6) & (np.abs(du * np.sin(s) + dv * np.cos(s)) < 37.5); out.append((float(new.z[m].max() - p[6]), float(new.z.max() - 30.1)))
    for a in r['acts']: b = b.push(a, see=see)
    return np.max(out, 0)
if __name__ == '__main__':
    with ProcessPoolExecutor(6) as ex: H = np.array(list(ex.map(one, Q)))
    print('계획 24개, 날에 붙은 더미가 날끝보다 높은 최대값: 중앙 %.1f 최대 %.1f mm | 벽 윗면보다 높은 최대값: 중앙 %.1f 최대 %.1f mm' % (np.median(H[:, 0]), H[:, 0].max(), np.median(H[:, 1]), H[:, 1].max()))
