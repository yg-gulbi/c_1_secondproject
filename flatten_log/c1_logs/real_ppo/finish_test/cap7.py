# 실제처럼 덜 메워지고 울퉁불퉁한 자갈에서 지금 프로그램이 어떻게 되는지
import sys,os,copy,time,numpy as np,torch
sys.path[:0]=['.','/tmp/claude-1000/s/869695534381/scratchpad']
from dataclasses import replace
from concurrent.futures import ProcessPoolExecutor
torch.set_num_threads(1)
import realbed
from paving_flatten import choose,planner,sand_sim as sim
from paving_flatten.evaluate import WALLS,NOISE
from paving_flatten.ppo import picker
MODEL=os.path.expanduser('~/c1_logs/real_ppo/ppo_best.pt'); H=os.path.expanduser('~/c1_logs/flatten/')
MAPS=[H+'20261224_211407_312691/map_0/map.npz',H+'20261224_211407_312691/map_3/map.npz',H+'20261224_202451_671638/map_0/map.npz',H+'20261224_202451_671638/map_3/map.npz']
def one(job):
    (how,rough),m,seed=job; r=np.random.default_rng(100*m+seed); Z=np.load(MAPS[m])['plan_z'].astype(float); pick=picker(MODEL,WALLS)
    w=realbed.Bed(Z,WALLS,sim.Params(clear=1.0,repose=32,moving=r.uniform(14,25),shift=r.uniform(0,2.5))); w.rough,w.rng=rough,r; base=w.p
    see=lambda b:b.z+r.normal(0,.2,b.z.shape); z=see(w); worst=[]; p,got=sim.Params(clear=2.4,dig=choose.DEPTH),[choose.DEPTH]*3
    if how=='3.45': p=replace(p,dig=3.45)
    for n in range(16):
        worst.append(round(float(planner.score(z)[1]),1))
        if planner.flat(z,planner.STOP) or n==15: break
        act=choose.gentle(z,pick(sim.Bed(z,WALLS,p),n),p); w=copy.copy(w); w.p=replace(base,dig=3.2+r.normal(0,.12)); w=w.push(act); b,z=z,see(w)
        if how=='지금':
            c=choose.cut_depth(b,z,act); got+=[c] if c is not None else []; p=replace(p,dig=float(np.clip(np.mean(got),2.5,3.8)))
    return (how,rough),m,planner.flat(w.z),len(worst)-1,w.amount(),worst
if __name__=='__main__':
    L=[('지금',0.0),('지금',.65),('3.45',.65)]
    with ProcessPoolExecutor(11) as ex: R=list(ex.map(one,[(c,m,s) for c in L for m in range(4) for s in range(3)]))
    for c in L:
        g=[x for x in R if x[0]==c]; print(f"{c}: 평평해짐 {sum(x[2] for x in g)}/{len(g)}, 쓸기 중앙값 {np.median([x[3] for x in g]):.0f} 최대 {max(x[3] for x in g)}, 벽 위 최대 {max(x[4][0] for x in g):.2f}")
        for x in g[:4]+g[6:7]: print('    ',x[1],x[5])
