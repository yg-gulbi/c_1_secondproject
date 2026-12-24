"""sim_arms 의 로봇 순서에 '실제 파임 = 믿은 깊이 + bias ± jit' 를 넣는다. bias None 이면 sim_arms 와 같다. 간격 1.0/2.4 무작위 지형도 함께."""
import json, time, numpy as np
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import replace
import sim_arms as S
from paving_flatten import planner, sand_sim as sim
def run(job):
    name, clear, kind, seed, bias, jit = job
    if bias is None: return name, S.one((clear, 'robot', kind, seed))
    r2 = np.random.default_rng(seed + 50000); real_push = sim.Bed.push; belief = {}
    # 로봇 순서는 그대로 두고, 세계를 미는 순간의 dig 만 바꾼다. 세계의 Bed 는 moving 값이 기본(14)이 아닌 것으로 구분
    gentle = S.gentle
    def g(m, a, p): belief['d'] = p.dig; return gentle(m, a, p)
    S.gentle = g
    def push(self, act, *k, **kw):
        if self.p.moving != sim.Params().moving: self = _with(self, belief['d'] + bias + r2.normal(0, jit))
        return real_push(self, act, *k, **kw)
    def _with(b, d):
        import copy; c = copy.copy(b); c.p = replace(b.p, dig=d); return c
    sim.Bed.push = push; cd = S.cut_depth; S.cut_depth = lambda *a: None      # 믿은 깊이는 3.2 로 둔다 (실기에서도 3.1~3.24 에 머묾)
    try: return name, S.one((clear, 'robot', kind, seed))
    finally: sim.Bed.push, S.gentle, S.cut_depth = real_push, gentle, cd
if __name__ == '__main__':
    t = time.time(); jobs = []
    for i in range(8):
        jobs += [('실제지형 2.4, 더 파임 0.25±0.2', 2.4, 'real', 1000+i, .25, .2), ('실제지형 2.4, 더 파임 0±0.2', 2.4, 'real', 1000+i, 0., .2)]
    for i in range(20): jobs += [('무작위 2.4', 2.4, 'rand', 1000+i, None, 0), ('무작위 1.0', 1.0, 'rand', 1000+i, None, 0)]
    out = {}
    with ProcessPoolExecutor(15) as ex:
        for f in as_completed([ex.submit(run, j) for j in jobs]):
            n, r = f.result(); out.setdefault(n, []).append(r); json.dump(out, open('sim_bias.json', 'w'), ensure_ascii=False)
    for n, r in out.items():
        print(f"{n}: 합격 {sum(x['flat'] and x['spill']<=.1 for x in r)}/{len(r)}, 평평 {sum(x['flat'] for x in r)}, 흘림 {sum(x['spill']>.1 for x in r)}, 쓸기 중앙 {np.median([x['strokes'] for x in r])} 최대 {max(x['strokes'] for x in r)}, 최종 차이 중앙 {np.median([x['final'] for x in r]):.2f} 최대 {max(x['final'] for x in r):.2f}, 옆으로도 움직인 쓸기 {np.mean([x['v_free'] for x in r]):.0%}")
    print(f'{time.time()-t:.0f}초')
