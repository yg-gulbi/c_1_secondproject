"""real_like 가 실제 쓸기 4번을 얼마나 맞히는지. 한 번을 빼고 맞춘 값으로 그 한 번을 채점. fit2.py 의 자료와 채점 칸을 그대로 쓴다."""
import itertools, sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/adapt_20261224_1225')
from real_like import *
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/sim_fit_20261224_1110')
import fit2
W, DIGS = fit2.W, (2.4, 2.6, 2.8, 3.0, 3.2, 3.4)


def go(k, p):
    b, a, act, m, _ = fit2.DATA[k]
    return RealBed(b, W, p).push(act).z


def err(j):
    (shift, moving), k = j
    b, a, act, m, _ = fit2.DATA[k]
    return [float(np.sqrt(((go(k, Real(clear=0, shift=shift, moving=moving, dig=g)) - a)[m] ** 2).mean())) for g in DIGS]


if __name__ == '__main__':
    print('시작', time.strftime('%F %T'))
    # 1) 새 값을 끄면 저장소 모델과 같은 결과인가
    for k in range(4):
        b, a, act, m, _ = fit2.DATA[k]
        x = sim.Bed(b, W, sim.Params(clear=0)).push(act).z
        y = RealBed(b, W, Real(clear=0)).push(act).z
        print(fit2.N[k], '값을 끈 상태에서 저장소 모델과의 최대 차이 %.4f mm' % np.abs(x - y).max(), '총량 차이 %.1e' % abs(RealBed(b, W, Real(clear=0, shift=3, moving=16, dig=3)).push(act).map[1:-1, 1:-1].sum() / RealBed(b, W, Real()).map[1:-1, 1:-1].sum() - 1))
    G = list(itertools.product((0, 2, 3, 4), (8, 12, 16, 20, 24, 32)))
    with ProcessPoolExecutor(12) as ex:
        E = np.array(list(ex.map(err, [(g, k) for g in G for k in range(4)], chunksize=2))).reshape(len(G), 4, len(DIGS))
    f = E.mean(1)
    for x in np.argsort(f.ravel())[:5]:
        i, j = np.unravel_index(x, f.shape)
        print('가장 잘 맞음 shift %g moving %g dig %g 평균 %.3f' % (*G[i], DIGS[j], f[i, j]), np.round(E[i, :, j], 2))
    tot = []
    for k in range(4):
        t = np.delete(E, k, 1).mean(1)
        i, j = np.unravel_index(t.argmin(), t.shape)
        tot.append(E[i, k, j])
        print('뺀 쓸기', fit2.N[k], '고른 값', G[i], DIGS[j], '오차 %.2f' % E[i, k, j])
    print('한 번씩 빼고 채점한 평균 %.2f mm (각도 하나로 둔 모델 1.10, 지금 저장소 1.63)' % np.mean(tot))
    # 2) 쓸지 않은 곳이 무너지는 양
    for k in range(4):
        b, a, act, m, _ = fit2.DATA[k]
        z = go(k, Real(clear=0, shift=3, moving=14, dig=3))
        far = ~m
        print(fit2.N[k], '쓸지 않은 곳의 변화 최대 %.2f mm (실제 기록의 상위 1%% %.2f)' % (np.abs(z - b)[far].max(), np.percentile(np.abs(a - b)[far], 99)))
    print('끝', time.strftime('%F %T'))
