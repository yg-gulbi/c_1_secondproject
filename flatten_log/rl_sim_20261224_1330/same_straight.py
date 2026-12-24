"""same_as_checked_2 의 차이가 비스듬한 쓸기에서 닿는 면을 덜 앞세운 것(ahead 의 배율) 때문인지. 로봇 명령 없음."""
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
keep = new.ahead
def full(a):                                        # 배율을 뺀 이전 방식
    q = keep(a); return q / np.maximum(np.linalg.norm(q, axis=1), 1e-9)[:, None]
def gap(n, straight):
    w, m = 0, []
    for k in range(n):
        z = old.terrain(np.random.default_rng(k), 23.0); g = dict(dig=rng.uniform(.5, 3.5), moving=rng.uniform(12, 32), shift=rng.uniform(0, 3), repose=rng.uniform(32, 38))
        a = planner.candidates(rng, 25.0, 1)[0]
        if straight:
            a[4] = 90 * (k % 2); a[2 if k % 2 else 3] = a[0 if k % 2 else 1]; a = new.limit(a)[0]
        if np.hypot(*(a[2:4] - a[:2])) < 1:             # 날을 내리기만 하는 쓸기. 앞쪽이 정해지지 않아 일부러 다르게 했다
            continue
        d = np.abs(new.Bed(z, W, new.Params(**g)).push(a).z - like.RealBed(z, W, like.Real(**g)).push(a).z); w = max(w, d.max()); m.append(d.mean())
    return '움직인 쓸기 %d번, 최대 %.1e mm, 지형 평균 차이의 최대 %.3f mm' % (len(m), w, max(m))
print('똑바로 미는 쓸기:', gap(60, True)); print('비스듬한 것까지, 지금:', gap(80, False))
new.ahead = full; print('비스듬한 것까지, 배율을 빼면:', gap(80, False)); print('끝', time.strftime('%F %T'))
