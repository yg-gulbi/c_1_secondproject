"""규칙 방식 계획이 실제로 어떤 방향을 고르는가. 무작위 지형 24개의 전체 계획. 로봇 없음."""
import sys, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import WALLS
def go(s):
    z = sim.terrain(np.random.default_rng(s), np.random.default_rng(s + 20000).uniform(19, 27)); return np.array(planner.plan(sim.Bed(z, WALLS), np.random.default_rng(s + 10000))[0]).reshape(-1, 8)
if __name__ == '__main__':
    print(time.strftime('%F %T'))
    with ProcessPoolExecutor(10) as ex: a = np.concatenate(list(ex.map(go, range(1000, 1024))))
    d = a[:, 2:4] - a[:, :2]; w = np.degrees(np.arctan2(np.abs(d[:, 1]), np.abs(d[:, 0]))); n = np.column_stack([np.cos(np.radians(a[:, 4])), -np.sin(np.radians(a[:, 4]))])
    slant = np.degrees(np.arccos(np.clip(np.abs((d * n).sum(1)) / np.maximum(np.hypot(*d.T), 1e-9), 0, 1)))
    print(f'쓸기 {len(a)}번: 이동 방향 길이(20도 미만) {(w < 20).mean():.0%}, 대각선(20~70도) {((w >= 20) & (w <= 70)).mean():.0%}, 폭(70도 초과) {(w > 70).mean():.0%}')
    print('날 각도 |yaw|: 10도 미만', f'{(abs(a[:, 4]) < 10).mean():.0%}', '10~70도', f'{((abs(a[:, 4]) >= 10) & (abs(a[:, 4]) <= 70)).mean():.0%}', '70도 초과', f'{(abs(a[:, 4]) > 70).mean():.0%}', '중앙', np.median(abs(a[:, 4])).round(0))
    print('날이 이동 방향에 직각에서 벗어난 각도: 중앙', np.median(slant).round(0), '10도 넘음', f'{(slant > 10).mean():.0%}', '| 이동 거리 중앙', np.median(np.hypot(*d.T)).round(0), 'mm')
