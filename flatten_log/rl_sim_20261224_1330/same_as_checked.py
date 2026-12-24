"""저장소에 옮긴 계산이, 실제 쓸기 4번과 비교해 확인한 real_like.py 와 같은가. 옮기기 전 저장소 모델과도 같은가(새 값을 끄면). 로봇 명령 없음."""
import importlib.util, subprocess, sys, time, types
import numpy as np
print('시작', time.strftime('%F %T'))
R = '/home/yg-gulbi/cobot2_ws/C_1_second_project/'
sys.path.insert(0, R + 'ws_cobot2/src/paving_flatten')
from paving_flatten import planner, sand_sim as new
old = types.ModuleType('old_sim'); sys.modules['old_sim'] = old
exec(subprocess.run(['git', '-C', R, 'show', 'HEAD:ws_cobot2/src/paving_flatten/paving_flatten/sand_sim.py'], capture_output=True, text=True, check=True).stdout, old.__dict__)
# real_like 를 옛 모델 위에서 그대로 읽는다
src = open('/home/yg-gulbi/cobot2_ws/log/adapt_20261224_1225/real_like.py').read()
src = src.replace('from paving_flatten import planner, sand_sim as sim', 'import old_sim as sim')
like = types.ModuleType('like'); sys.modules['like'] = like; exec(src, like.__dict__)
W = [29.9, 31.7, 30.1, 30.4]
rng = np.random.default_rng(0); worst = [0, 0, 0, 0]
for k in range(60):
    z = old.terrain(np.random.default_rng(k), 23.0) if k % 2 else np.load('/home/yg-gulbi/cobot2_ws/log/live_height_20261223_204703/bed_map.npz')['z']
    a = planner.candidates(rng, 25.0, 1)[0]
    g = dict(dig=rng.uniform(.5, 3.5), moving=rng.uniform(12, 32), shift=rng.uniform(0, 3), repose=rng.uniform(32, 38))
    x, y = new.Bed(z, W, new.Params(**g)).push(a), like.RealBed(z, W, like.Real(**g)).push(a)
    worst[0] = max(worst[0], np.abs(x.map - y.map).max())
    worst[1] = max(worst[1], np.abs(new.sweep(z, a, new.Params(**g))[0] - like.sweep(z, a, like.Real(**g))[0]).max())
    off = dict(dig=1.5, repose=32.0)
    x, y = new.Bed(z, W, new.Params(**off, moving=90, shift=0)).push(a), old.Bed(z, W, old.Params(**off)).push(a)
    worst[2] = max(worst[2], np.abs(x.map - y.map).max())
    worst[3] = max(worst[3], abs(x.map.sum() / new.Bed(z, W).map.sum() - 1))
print('확인한 모델과의 최대 차이: 벽까지 넣은 계산 %.1e mm, 빠른 계산 %.1e mm' % tuple(worst[:2]))
print('새 값을 끄면 옮기기 전 저장소 모델과의 최대 차이 %.1e mm' % worst[2]); print('끝', time.strftime('%F %T'))
