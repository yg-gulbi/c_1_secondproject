"""날과 벽 사이를 5 mm 띄우면(첫 실기 조건) 여러 번 쓰는 전체 평탄화가 얼마나 나빠지는가. 쓸 때마다 다시 찍는 방식, 자갈 성질은 모름. 같은 지형으로 1 mm 와 비교."""
import sys, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from paving_flatten import evaluate as e, planner, sand_sim as sim
P = sim.Params
def go(j):
    seed, clear = j; sim.Params = lambda **k: P(**{'clear': clear, **k})
    r = e.one(('full', seed, [19.0, 27.0], [0.5, 2.5], [26.0, 38.0], True)); return clear, r[0]
if __name__ == '__main__':
    print(time.strftime('%F %T')); seeds = range(1000, 1000 + int(sys.argv[1]))
    with ProcessPoolExecutor(int(sys.argv[2])) as ex: res = list(ex.map(go, [(s, c) for s in seeds for c in (5.0, 3.0)]))
    for c in (5.0, 3.0):
        g = [r for k, r in res if k == c]; print(f"벽과 {c:.0f} mm: 합격 {sum(r['flat'] and r['lost_mL'] <= 0.1 for r in g)}/{len(g)}, ±1.5 mm 안 중앙 {np.median([r['ok_after'] for r in g]):.1%} 최저 {min(r['ok_after'] for r in g):.1%}, 블록 폭 오차 중앙 {np.median([r['worst_after'] for r in g]):.2f} mm, 쓸기 {np.median([r['strokes'] for r in g]):.0f}번", flush=True)
