"""same_straight 의 차이가 어느 쓸기에서 왜 나는지. 로봇 명령 없음."""
import sys, time, types, subprocess
import numpy as np
print('시작', time.strftime('%F %T'))
R = '/home/yg-gulbi/cobot2_ws/C_1_second_project/'; sys.path.insert(0, R + 'ws_cobot2/src/paving_flatten')
from paving_flatten import planner, sand_sim as new
old = types.ModuleType('old_sim'); sys.modules['old_sim'] = old
exec(subprocess.run(['git', '-C', R, 'show', '55622d6:ws_cobot2/src/paving_flatten/paving_flatten/sand_sim.py'], capture_output=True, text=True, check=True).stdout, old.__dict__)
like = types.ModuleType('like'); sys.modules['like'] = like
exec(open('/home/yg-gulbi/cobot2_ws/log/adapt_20261224_1225/real_like.py').read().replace('from paving_flatten import planner, sand_sim as sim', 'import old_sim as sim'), like.__dict__)
W, rng = [29.9, 31.7, 30.1, 30.4], np.random.default_rng(0)
for k in range(12):
    z = old.terrain(np.random.default_rng(k), 23.0); g = dict(dig=rng.uniform(.5, 3.5), moving=rng.uniform(12, 32), shift=rng.uniform(0, 3), repose=rng.uniform(32, 38))
    a = planner.candidates(rng, 25.0, 1)[0]; a[4] = 90 * (k % 2); a[2 if k % 2 else 3] = a[0 if k % 2 else 1]; a = new.limit(a)[0]
    f = lambda **h: (np.abs(new.Bed(z, W, new.Params(**{**g, **h})).push(a).z - like.RealBed(z, W, like.Real(**{**g, **h})).push(a).z).max(), np.abs(new.sweep(z, a, new.Params(**{**g, **h}))[0] - like.sweep(z, a, like.Real(**{**g, **h}))[0]).max())
    print(k, 'yaw', a[4], '길이 %.0f' % np.hypot(*(a[2:4] - a[:2])), '차이(벽, 빠른) %.1e %.1e' % f(), '| 닿는 면 0 %.1e %.1e' % f(shift=0.0), '| 비탈을 안식각과 같게 %.1e %.1e' % f(moving=g['repose']), '| 앞 %s' % np.round(new.ahead(a[None])[0], 3))
print('끝', time.strftime('%F %T'))
