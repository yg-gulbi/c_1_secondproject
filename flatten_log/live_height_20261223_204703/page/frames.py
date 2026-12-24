"""쓸기마다 6 mm 간격 장면을 파이썬 계산(Bed.push)에서 바로 만든다. frames.py <계획 번호> <쓸기 번호>
한 장면 = 벽 윗면까지 168 x 56칸. 인도 안은 (목표와의 높이 차 + 15 mm) x 5, 벽 위는 얹힌 두께 mm x 25."""
import json, os, sys
D = os.environ['D']; sys.path.insert(0, 'ws_cobot2/src/paving_flatten'); H = os.path.dirname(os.path.abspath(__file__))
import numpy as np
from paving_flatten import planner, sand_sim as sim
k, i = map(int, sys.argv[1:]); r = json.load(open(H + '/runs.json'))[k]; Z = np.load(D + '/bed_map.npz')['z']; T = r['target']
def shot(b):
    m = b.map[1:-1, 1:-1]; f = b.floor[1:-1, 1:-1]; top = np.isfinite(f)
    return np.clip(np.where(top, (m - np.where(top, f, 0)) * 25, (m - T + 15) * 5), 0, 255).round().astype(np.uint8)
b = sim.Bed(Z, r['wall'])
for a in r['acts'][:i]: b = b.push(a)
film = [shot(b)]; after = b.push(r['acts'][i], see=lambda new, pose: film.append(shot(new)))
np.concatenate([x.ravel() for x in film + [shot(after)]]).tofile(f'{H}/f_{k}_{i}.bin'); json.dump(dict(n=len(film), ok=float(planner.score(after.z, T)[0]), amount=after.amount()), open(f'{H}/f_{k}_{i}.json', 'w'))
