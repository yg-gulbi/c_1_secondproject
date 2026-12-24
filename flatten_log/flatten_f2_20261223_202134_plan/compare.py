import sys,time,numpy as np
from concurrent.futures import ProcessPoolExecutor
from paving_flatten import planner as pl,sand_sim as sim
V={'rmse':dict(wide=0.),'wide1':dict(wide=1.),'wide3':dict(wide=3.),'wide1_beam3':dict(wide=1.,beam=3)}
def one(j):
    n,s=j; z=sim.terrain(np.random.default_rng(s)); a,m=pl.plan(z,14.,np.random.default_rng(s+10000),**V[n]); return n,s,len(a),float(pl.score(m[-1],14.)[0])
if __name__=='__main__':
    t=time.time(); S=[1,3,6,8,17,18,24,25,26,28,30,32,36,39,42,43,44,45,52,54,0,2,4,97]
    with ProcessPoolExecutor(13) as ex: R=list(ex.map(one,[(n,s) for s in S for n in V]))
    for n in V:
        r=[x for x in R if x[0]==n]; o=np.array([x[3] for x in r]); print(n,'pass',(o>=.95).sum(),'/',len(o),'median',np.median(o).round(3),'worst',o.min().round(3),'strokes',np.median([x[2] for x in r]))
    print('sec',round(time.time()-t))
