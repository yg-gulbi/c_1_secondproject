import sys,json,numpy as np
from dataclasses import replace
from scipy.ndimage import shift as sh
from paving_flatten import sand_sim as sim
from paving_flatten.evaluate import WALLS
O=sys.argv[1]; act=np.array(json.load(open(O+"/result.json"))["act"]); d=np.load(O+"/result.npz"); b,a,e,f=(d[k] for k in ("before","after","expect","fitted")); u=(np.arange(152)+.5)*2; v=(np.arange(40)+.5)*2
m=(u>118)&(u<170); print("profile across width, mean over u 118-170 (mm)"); print("v     ",v[4:].astype(int).tolist()[::2])
for n,z in (("before",b),("after",a),("expect",e),("fitted",f)): print(f"{n:7s}",z[m].mean(0)[4:][::2].round(1).tolist())
p=sim.Params(clear=5.); cells=abs(e-b)>.5; best=[]
for du in (-3,0,3):
    for dv in (-6,-4.5,-3,-1.5,0,1.5):
        for dig in (1,1.5,2,2.5,3):
            q=act.copy(); q[[0,2]]+=du; q[[1,3]]+=dv; z=sim.Bed(b,WALLS,replace(p,dig=dig,clear=1.)).push(q).z; ce=cells; best.append((np.sqrt(((a-z)[ce]**2).mean()),du,dv,dig))
best.sort(); print("best blade offsets (rms,du,dv,dig)",[tuple(np.round(x,2).tolist()) for x in best[:5]]); print("no offset best",tuple(np.round(min(x for x in best if x[1]==0 and x[2]==0),2).tolist()))
