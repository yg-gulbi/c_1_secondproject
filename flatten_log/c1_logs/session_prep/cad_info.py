import numpy as np,os,sys
def load(p):
    b=open(p,"rb").read(); n=int.from_bytes(b[80:84],"little")
    if len(b)==84+50*n: return np.frombuffer(b[84:],np.dtype([("n","<f4",3),("v","<f4",(3,3)),("a","<u2")]))["v"].astype(float)
    return np.array([l.split()[1:] for l in b.decode().splitlines() if l.strip().startswith("vertex")],float).reshape(-1,3,3)
D=os.path.expanduser("~/c1_logs/session_prep/cad/")
for f in ("rg2_scraper_v5","rg2_scraper_stand_v1"):
    t=load(D+f+".stl"); v=t.reshape(-1,3); print(f,"triangles",len(t),"min",v.min(0).round(2),"max",v.max(0).round(2))
    if "v5" in f:
        for ax in range(3):
            print(" axis",ax,"slices (pos: extents of other axes)")
            for c in np.linspace(v[:,ax].min()+.3,v[:,ax].max()-.3,14):
                P=[]
                for i,j in ((0,1),(1,2),(2,0)):
                    a,b=t[:,i],t[:,j]; m=(a[:,ax]-c)*(b[:,ax]-c)<0; s=((c-a[m,ax])/(b[m,ax]-a[m,ax]))[:,None]; P.append(a[m]+s*(b[m]-a[m]))
                P=np.concatenate(P); o=[k for k in range(3) if k!=ax]
                if len(P): print("  ",round(c,1),[f"{'xyz'[k]} {P[:,k].min():.1f}..{P[:,k].max():.1f}" for k in o])
