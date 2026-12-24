import sys,time,numpy as np,matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from paving_flatten import planner,sand_sim as sim
s=int(sys.argv[1]); z=sim.terrain(np.random.default_rng(s)); t=time.time(); a,m=planner.plan(z,14.,np.random.default_rng(0))
print(s,len(a),round((time.time()-t)/max(1,len(a)),2),[round(float(planner.score(x,14.)[0]),3) for x in m]); print(np.round(a,1))
f,ax=plt.subplots(5,1,figsize=(9,12))
for q,k in zip(ax,(0,1,3,7,len(m)-1)):
    k=min(k,len(m)-1); q.imshow(m[k].T-14,origin='lower',extent=(0,304,0,80),cmap='RdBu_r',vmin=-4,vmax=4); q.set_title(k)
f.tight_layout(); f.savefig(sys.argv[2],dpi=70)
