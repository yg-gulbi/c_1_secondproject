# F14-1 이 어긋나는 쓸기 찾기: 뒤집은 쓸기의 결과와 뒤집은 결과의 차이를 쓸기별로 본다
import sys, numpy as np, torch
sys.path.insert(0, 'test')
from datetime import datetime
from paving_flatten import ppo, sand_sim as sim, sand_torch as st
from test_ppo import codes
print('시작', datetime.now())
torch.manual_seed(0); torch.set_printoptions(precision=6, sci_mode=False)
code, h = codes(torch, ppo, 200, torch.float64), torch.full((200,), 25.0, dtype=torch.float64)
acts = ppo.decode(code, h)
z = torch.tensor(np.stack([sim.terrain(np.random.default_rng(k), 24.0) for k in range(10)])).repeat(20, 1, 1)
p = st.Gravel(sim.Params(), 200, dtype=torch.float64)
want = st.sweep(z, acts, p)[0]
for axis in (0, 1):
    z2, code2 = ppo.flip(z, code, axis); a2 = ppo.decode(code2, h)
    d = (st.sweep(z2, a2, p)[0].flip(axis + 1) - want).abs()
    size = (304, 80)[axis]
    mir = acts.clone(); mir[:, [axis, axis + 2]] = size - mir[:, [axis, axis + 2]]; mir[:, 4] *= -1; mir[:, 7] *= (1, -1)[axis]
    same = torch.minimum((mir - a2).abs().amax(1), torch.stack([(mir[:, 4] - a2[:, 4]).abs() - 180, (mir[:, 7] + a2[:, 7]).abs()], 1).abs().amax(1))
    worst = d.amax((1, 2)); bad = (worst > 0.01).nonzero()[:, 0]
    print('축', axis, '어긋난 쓸기', len(bad), '/ 200, 쓸기 값 자체의 차이 최대 %.2g' % same.max())
    for i in bad[:12].tolist():
        l = st.limit(acts[i:i+1], p[i:i+1])[0]
        print(' ', i, '차이 %.3f' % worst[i], '칸 수', int((d[i] > 0.01).sum()), np.round(acts[i].numpy(), 3).tolist(), '벽 안으로', np.round(l[:4].numpy(), 3).tolist(), '길이 %.6f' % (l[2:4] - l[:2]).norm(), '/1.25 = %.9f' % ((l[2:4] - l[:2]).norm() / 1.25))
print('끝', datetime.now())
