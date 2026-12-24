"""시뮬레이션 한 번에 걸리는 시간. 다른 시험이 14개 도는 중에 코어 하나로 잰 값이라 실제보다 느리다."""
import sys, time
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/log/adapt_20261224_1225')
from closed_loop import *
print('시작', time.strftime('%F %T'))
rng = np.random.default_rng(1); z = sim.terrain(np.random.default_rng(1000), 23)
old, new = sim.Params(), Real(shift=2.5, moving=14.0, dig=2.9)
a = planner.candidates(rng, 23 + 2.9, 500)
L = np.hypot(a[:, 2] - a[:, 0], a[:, 3] - a[:, 1]); print('후보 쓸기 길이 중앙 %.0f mm' % np.median(L))
for name, p, B in (('저장소 값', old, sim.Bed), ('오늘 잰 값', new, RealBed)):
    t = time.perf_counter(); sim.sweep(z, a, p); f = (time.perf_counter() - t) / 500
    bed = B(z, WALLS, p); t = time.perf_counter(); [bed.push(x) for x in a[:30]]; g = (time.perf_counter() - t) / 30
    t = time.perf_counter(); planner.plan(bed, np.random.default_rng(0), max_strokes=1); h = time.perf_counter() - t
    print(f'{name}: 빠른 계산 {f*1000:.2f} ms/번, 벽까지 넣은 계산 {g*1000:.0f} ms/번, 쓸기 하나 고르기 {h:.1f} 초')
import torch
print('torch', torch.__version__, 'cuda', torch.cuda.is_available())
torch.set_num_threads(1)
net = torch.nn.Sequential(torch.nn.Conv2d(1, 16, 5, 2, 2), torch.nn.ReLU(), torch.nn.Conv2d(16, 32, 3, 2, 1), torch.nn.ReLU(), torch.nn.Conv2d(32, 64, 3, 2, 1), torch.nn.ReLU(), torch.nn.Flatten(), torch.nn.Linear(64 * 19 * 5, 128), torch.nn.ReLU(), torch.nn.Linear(128, 1))
x = torch.randn(500, 1, 152, 40)
with torch.no_grad(): net(x); t = time.perf_counter(); net(x); print('작은 신경망으로 지형 500개 채점 %.0f ms' % ((time.perf_counter() - t) * 1000))
opt = torch.optim.Adam(net.parameters()); x = x[:256]; t = time.perf_counter()
for _ in range(5): opt.zero_grad(); (net(x) ** 2).mean().backward(); opt.step()
print('학습 한 걸음(256개) %.0f ms' % ((time.perf_counter() - t) / 5 * 1000)); print('끝', time.strftime('%F %T'))
