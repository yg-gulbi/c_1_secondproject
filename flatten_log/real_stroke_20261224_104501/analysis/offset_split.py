"""Offline: does one blade offset fixed in the gripper frame explain both strokes?"""
import os,json,glob,itertools,numpy as np
os.environ["OMP_NUM_THREADS"]="1"
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from paving_flatten import sand_sim as sim,height_map as h
from paving_flatten.evaluate import WALLS
S={}
for k,g in (("diag1","*_104813_*"),("retest","*_105652_*")):
    O=glob.glob(os.path.expanduser("~/c1_logs/one_stroke/"+g))[0]; d=np.load(O+"/result.npz"); r=json.load(open(O+"/result.json")); q=json.load(open(O+"/plan.json"))["gripper_poses"][0]; R=h.posx_to_matrix(q)[:2,:2]; y=np.radians(.18); L=np.array([[np.cos(y),np.sin(y)],[-np.sin(y),np.cos(y)]])@R
    b,a,e=d["before"],d["after"],d["expect"]; f=d["fitted"]; S[k]=(b,a,(abs(e-b)>.5)|(abs(f-b)>.5)|(abs(a-b)>1.2),np.array(r["act"]),L)
def run(j):
    k,ox,oy,dig=j; b,a,c,act,L=S[k]; q=act.copy(); s=L@[ox,oy]; q[:2]+=s; q[2:4]+=s
    try: z=sim.Bed(b,WALLS,replace(sim.Params(),dig=dig,clear=0.)).push(q).z
    except Exception: return j,np.nan
    return j,float(((a-z)[c]**2).mean())
if __name__=="__main__":
    Y=np.arange(-9,9.1,1.); D=(1.5,2.,2.5,3.); G=[(k,0,float(y),g) for k in S for y in Y for g in D]
    with ProcessPoolExecutor(10) as p: E=dict(p.map(run,G,chunksize=4))
    o={}
    for k in S:
        c=np.array([min(E[(k,0,float(y),g)] for g in D) for y in Y]); j=int(c.argmin()); j=min(max(j,2),len(Y)-3); q=np.polyfit(Y[j-2:j+3],c[j-2:j+3],2); o[k]=-q[1]/2/q[0]; w=Y[c<c.min()*1.1]; a=S[k][3]; m=np.array([a[2]-a[0],a[3]-a[1]]); f=float(S[k][4][:,1]@m/np.linalg.norm(m)); n=np.sign(f)
        print(k,"best tool-y offset %.1f mm (within 10%% of best: %.0f..%.0f) rms best %.2f none %.2f; push component along tool y %.2f"%(o[k],w.min(),w.max(),c.min()**.5,c[list(Y).index(0.)]**.5,f)); o[k+"n"]=n
    r=o["retest"]-3.9; d=o["diag1"]; A=np.array([[1,o["diag1n"]],[1,o["retestn"]]]); s=np.linalg.solve(A,[d,r]); print("true blade offset in tool y %.1f mm, extra forward shift of gravel %.1f mm"%tuple(s))
