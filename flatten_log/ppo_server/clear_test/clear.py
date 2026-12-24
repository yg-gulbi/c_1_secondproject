# 로봇이 벽과 띄우는 간격(clear)에 따라 정책이 몇 개나 합격하는지. 지형 2000번부터
import os,sys,time,functools,numpy as np
from concurrent.futures import ProcessPoolExecutor
from paving_flatten import evaluate as ev,planner,sand_sim as sim
O=os.path.dirname(os.path.abspath(__file__))
def go(j):
    c,s=j; P=sim.Params; from paving_flatten.ppo import picker; f=picker(O+'/ppo_best.pt',ev.WALLS)
    rng,more=np.random.default_rng(s+20000),np.random.default_rng(s+30000)
    mean=rng.uniform(19,27); real=P(dig=rng.uniform(.5,3.5),repose=rng.uniform(26,38),moving=more.uniform(12,38),shift=more.uniform(0,3),clear=c)
    z=planner.rough(sim.terrain(np.random.default_rng(s),mean),more.uniform(2,12)); b=sim.Bed(z,ev.WALLS,real)
    from dataclasses import replace
    a,b,_=planner.run(b,lambda b:b.z+rng.normal(0,.3,z.shape),ev.WALLS,rng,pick=lambda bed,n:f(sim.Bed(bed.z,ev.WALLS,replace(bed.p,clear=c)),n))
    return c,planner.flat(b.z) and b.amount()[1]<=.1,len(a),planner.score(b.z)[1]
if __name__=="__main__":
    N=int(sys.argv[1]); C=[1.,2.,3.,5.]
    with ProcessPoolExecutor(6) as ex: R=list(ex.map(go,[(c,2000+k) for k in range(N) for c in C]))
    for c in C:
        r=[x for x in R if x[0]==c]; print(f"간격 {c:g} mm: 합격 {sum(x[1] for x in r)}/{N}, 쓸기 중앙 {np.median([x[2] for x in r]):g}, 남은 최대 차이 중앙 {np.median([x[3] for x in r]):.2f} mm")
