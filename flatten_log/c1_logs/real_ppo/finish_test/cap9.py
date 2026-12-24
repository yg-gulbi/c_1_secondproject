import sys,os,copy,time,numpy as np
sys.path[:0]=['.','/tmp/claude-1000/s/869695534381/scratchpad']
from dataclasses import replace
from concurrent.futures import ProcessPoolExecutor
import realbed,finish2 as F
from paving_flatten import planner,sand_sim as sim
from paving_flatten.evaluate import WALLS
H=os.path.expanduser('~/c1_logs/flatten/20261224_211407_312691/'); DIG=[float(x) for x in os.environ.get('DIG','3.45').split(',')]; YAW=[float(x) for x in os.environ.get('YAW','20').split(',')]
def one(job):
    dig,yaw,m,seed=job; r=np.random.default_rng(100*m+seed); q=np.random.default_rng(seed); Z=np.load(H+f'map_{m}/map.npz')['plan_z'].astype(float)
    w=realbed.Bed(Z,WALLS,sim.Params(clear=1.0,repose=32,moving=r.uniform(14,25),shift=r.uniform(0,2.5))); w.rough,w.rng=.65,r; base=w.p; see=lambda b:b.z+r.normal(0,.2,b.z.shape); z=see(w); worst,tt=[],[]; p=sim.Params(clear=2.4,dig=dig)
    for n in range(16):
        worst.append(round(float(planner.score(z)[1]),2))
        if planner.flat(z,planner.STOP) or n==15: break
        t=time.time(); act,v,v0=F.finish(z,p,q,yaw); tt.append(time.time()-t); w=copy.copy(w); w.p=replace(base,dig=3.2+r.normal(0,.12)); w=w.push(act); z=see(w)
    return (dig,yaw),m,planner.flat(w.z,1.0),worst[-1]<=.95,len(worst)-1,w.amount(),worst,np.mean(tt or [0])
if __name__=='__main__':
    M=(4,8,13,15); L=[(d,y) for d in DIG for y in YAW]
    with ProcessPoolExecutor(12) as ex: R=list(ex.map(one,[(*c,m,s) for s in range(3) for c in L for m in M]))
    for c in L:
        g=[x for x in R if x[0]==c]; print(f"깊이 {c[0]} 각도 {c[1]}: 합격으로 끝남 {sum(x[3] for x in g)}/{len(g)} (진짜로도 1 mm 안 {sum(x[2] for x in g)}), 쓸기 중앙값 {np.median([x[4] for x in g]):.0f} 최대 {max(x[4] for x in g)}, 벽 위 최대 {max(x[5][0] for x in g):.2f} 밖 {max(x[5][1] for x in g):.2f}, 고르는 시간 {np.mean([x[7] for x in g]):.1f}초")
        for x in g[:6]: print('    ',x[1],x[6])
