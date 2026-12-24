# learn.judge 를 left() 로 나눈 뒤에도 값이 같은지 (고치기 전 식과 비교)
import sys, numpy as np, torch
from datetime import datetime
from paving_flatten import learn, planner, sand_sim as sim
from paving_flatten.evaluate import WALLS
print('시작', datetime.now()); net = learn.Net(); net.load_state_dict(torch.load(sys.argv[1], weights_only=True)); net.eval(); new = learn.judge(sys.argv[1])
def old(bed):
    if planner.flat(bed.z, planner.STOP): return 0.0
    mean = bed.z.mean(); z = (bed.z - mean).astype(np.float32)[None]
    with torch.no_grad(): return max(1.0, float(net(torch.from_numpy(z), torch.from_numpy(learn.features(z, mean)))[0]))
rng = np.random.default_rng(0); r = []
for s in range(40):
    b = sim.Bed(planner.rough(sim.terrain(rng, rng.uniform(19, 27)), rng.uniform(0.5, 12)), WALLS); r.append((old(b), new(b)))
r = np.array(r); print('지형 40개: 차이 최대 %.2g번, 0 인 지형 %d / %d개, 값의 범위 %.1f~%.1f' % (np.abs(r[:, 0] - r[:, 1]).max(), (r[:, 0] == 0).sum(), (r[:, 1] == 0).sum(), r.min(), r.max())); print('끝', datetime.now())
