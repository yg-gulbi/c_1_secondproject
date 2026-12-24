"""F3-4. 1차 실기의 쓸기를 그대로 넣고 쓸고 난 높이를 예측한다. 한 실기를 빼고 값을 고른 뒤 뺀 실기로 채점한다."""
import itertools, os, sys, time, types
from concurrent.futures import ProcessPoolExecutor
H = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [H, 'ws_cobot2/src/paving_flatten']
import numpy as np
import paving_flatten.sand_sim as sim
from data import load
src = open(sim.__file__).read(); old = "rest = np.where(f > 0, f * np.minimum(total, h) + (1 - f) * old, total)"; assert src.count(old) == 1
src = src.replace(old, "g = np.minimum(total, h); g = np.where(g > old, old + (1 - (1 - FILL) ** (STEP / CELL)) * (g - old), g); rest = np.where(f > 0, f * g + (1 - f) * old, total)")
S = types.ModuleType('sim_fill'); sys.modules['sim_fill'] = S; S.FILL = 1.0; exec(compile(src, 'sim_fill', 'exec'), S.__dict__)
X0 = 354.6; U = (np.arange(S.SHAPE[0]) + .5) * S.CELL + X0; D = [d for d in load() if len(d['x']) >= 11]
def job(c):
    how, rep, dig, fill, k = c; d = D[k]; p = S.Params(repose=rep, dig=dig); S.FILL = fill
    z = np.repeat(np.interp(U, d['x'], d['before'])[:, None], S.SHAPE[1], 1); b = S.Bed(z, [31.2] * 4, p)
    for x0, x1, h in d['strokes']:
        a = [x0 - X0, 40, x1 - X0, 40, 0, h, h, 0]
        if how == 'sweep': z = S.step(z, a, p)[0]
        else: b = b.push(a, 6.0, 40); z = b.z
    i = np.clip(((d['x'] - X0) // S.CELL).astype(int), 0, S.SHAPE[0] - 1); return c, z[i][:, 3:-3].mean(1) - d['after'], b.amount()
if __name__ == '__main__':
    t = time.time(); how = sys.argv[1]
    G = list(itertools.product((14, 20, 26, 32), (0, .5, 1, 1.5, 2, 2.5, 3), (1.0, .7, .4))) if how == 'sweep' else [(r, d, 1.0) for r in (20, 32) for d in (0, 1, 1.5, 2)] + [(32, 1.5, .5)]
    jobs = sorted(((how, *g, k) for g in G for k in range(len(D))), key=lambda c: -len(D[c[-1]]['strokes']))
    with ProcessPoolExecutor(int(sys.argv[2])) as ex: R = list(ex.map(job, jobs, chunksize=1))
    E = {g: [None] * len(D) for g in G}
    for c, e, m in R: E[c[1:4]][c[4]] = e
    rm = lambda e: float(np.sqrt(np.mean(np.square(np.concatenate(e))))); best = sorted(G, key=lambda g: rm(E[g]))
    print(how, '설정', len(G), '초', round(time.time() - t))
    for g in best[:6] + [g for g in G if g[1:] == (0, 1.0) and g[0] == 32]: print(f'  안식각 {g[0]} 파고듦 {g[1]} 채움 {g[2]}: 오차 {rm(E[g]):.2f} 치우침 {np.concatenate(E[g]).mean():+.2f} 실기별', [round(rm([e]), 2) for e in E[g]])
    out = []
    for k in range(len(D)):
        g = min(G, key=lambda g: rm([e for i, e in enumerate(E[g]) if i != k])); out.append(E[g][k]); print(f"  뺀 실기 {D[k]['name']}: 고른 값 {g} → 오차 {rm([E[g][k]]):.2f} (지금 모델 {rm([E[(32, 0, 1.0)][k]]):.2f})")
    print(f'  한 실기씩 빼고 채점한 오차 {rm(out):.2f}  지금 모델 {rm(E[(32, 0, 1.0)]):.2f}')
    if how != 'sweep': print('  1차 벽 위/밖 최대', np.max([m for *_, m in R], 0).round(3))
    np.save(f'{H}/fit_{how}.npy', np.array([(g, [e.tolist() for e in E[g]]) for g in G], dtype=object), allow_pickle=True)
