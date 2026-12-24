"""Offline: does one blade offset fixed in the gripper frame explain both strokes?"""
import os,json,glob,itertools,numpy as np
os.environ["OMP_NUM_THREADS"]="1"
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from paving_flatten import sand_sim as sim,height_map as h
from paving_flatten.evaluate import WALLS
S={}
for k,g in (("retry",os.path.basename(sorted(glob.glob(os.path.expanduser("~/c1_logs/one_stroke/*/result.npz")))[-1][:-11])),):
    O=glob.glob(os.path.expanduser("~/c1_logs/one_stroke/"+g))[0]; d=np.load(O+"/result.npz"); r=json.load(open(O+"/result.json")); q=json.load(open(O+"/plan.json"))["gripper_poses"][0]; R=h.posx_to_matrix(q)[:2,:2]; L=(lambda y:np.array([[np.cos(y),np.sin(y)],[-np.sin(y),np.cos(y)]]))(np.radians(.18))@R
    b,a,e=d["before"],d["after"],d["expect"]; f=d["fitted"]; S[k]=(b,a,(abs(e-b)>.5)|(abs(f-b)>.5)|(abs(a-b)>1.2),np.array(r["act"]),L)
def run(j):
    k,ox,oy,dig=j; b,a,c,act,L=S[k]; q=act.copy(); s=L@[ox,oy]; q[:2]+=s; q[2:4]+=s
    try: z=sim.Bed(b,WALLS,replace(sim.Params(),dig=dig,clear=0.)).push(q).z
    except Exception: return j,np.nan
    return j,float(((a-z)[c]**2).mean())
if __name__=="__main__":
    G=[(k,x,y,g) for k in S for x in (-3,0,3) for y in (-9,-6,-3,0,3,6) for g in (1.5,2.,2.5,3.)]
    with ProcessPoolExecutor(10) as p: E=dict(p.map(run,G,chunksize=4))
    for k in S:
        print(k,"tool y axis in sidewalk (u,v)",S[k][4][:,1].round(2),"cells",int(S[k][2].sum()))
        for y in (-9,-6,-3,0,3,6): print("   along-blade-plate offset tool y",y,"best rms",round(min(E[(k,x,y,g)] for x in (-3,0,3) for g in (1.5,2.,2.5,3.))**.5,2)," at tool x 0:",round(min(E[(k,0,y,g)] for g in (1.5,2.,2.5,3.))**.5,2))
    J=sorted((sum(min(E[(k,x,y,g)] for g in (1.5,2.,2.5,3.)) for k in S)/2,x,y) for x in (-3,0,3) for y in (-9,-6,-3,0,3,6)); print("both strokes, best (rms,tool x,tool y)",[(round(m**.5,2),x,y) for m,x,y in J[:4]],"no offset",[round(m**.5,2) for m,x,y in J if x==0 and y==0])
