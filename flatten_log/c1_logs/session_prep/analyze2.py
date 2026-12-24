import sys,json,os,csv,numpy as np
from dataclasses import replace
from scipy.ndimage import binary_dilation,shift as sh
from scipy.optimize import minimize
from paving_flatten import sand_sim as sim,site,height_map as h
from paving_flatten.evaluate import WALLS
O=sys.argv[1]; r=json.load(open(O+"/result.json")); d=np.load(O+"/result.npz"); b,a,e,f=(d[k] for k in ("before","after","expect","fitted")); C=.004; R={}
rows=list(csv.DictReader(open(O+"/robot.csv"))); F=np.array([[float(x[f"force{i}"]) for i in (1,2,3)] for x in rows]); st=np.array([x["stage"] for x in rows]); P=np.array([[float(x[f"pose{i}"]) for i in (1,2,3)] for x in rows])
w=np.where(st=="쓸기")[0]; z=P[w,2]; low=w[z<P[w,2].min()+1]; air=[i for i in w if P[i,2]>90 ]; base=F[[i for i in w if 95<P[i,2]<115]].mean(0) if any(95<P[i,2]<115 for i in w) else F[w[0]]
R["force_max_change_N"]=float(np.linalg.norm(F[low]-F[low[0]-15:low[0]-10].mean(0),axis=1).max()); print("sweep samples",len(low),"max force change while sweeping N",round(R["force_max_change_N"],1),"track y",P[low,1].min().round(2),P[low,1].max().round(2),"z",P[low,2].min().round(2),P[low,2].max().round(2))
ch=binary_dilation(abs(e-b)>.3,iterations=5)|binary_dilation(abs(f-b)>.3,iterations=5); un=~ch; off=float(np.median((a-b)[un])); print("untouched cells",int(un.sum()),"after-before median",round(off,2),"mean",(a-b)[un].mean().round(2),"rms",np.sqrt(((a-b)[un]**2).mean()).round(2))
D=a-b; print("volume mL total",(D.sum()*C).round(1),"untouched part",(D[un].sum()*C).round(1),"swept part",(D[ch].sum()*C).round(1),"swept part, height offset removed",((D[ch]-off).sum()*C).round(1),"model swept part (expect, fitted)",((e-b)[ch].sum()*C).round(1),((f-b)[ch].sum()*C).round(1))
u=(np.arange(b.shape[0])+.5)*2; v=(np.arange(b.shape[1])+.5)*2; act=r["act"]; m=(u>act[0]-20)&(u<act[2]+20)
for n,s in (("scraper-holder side band v 0-10",v<10),("middle v 10-70",(v>10)&(v<70)),("road side band v 70-80",v>70)): print(n,"mL real",((a-b-off)[np.ix_(m,s)].sum()*C).round(1),"expected",((e-b)[np.ix_(m,s)].sum()*C).round(1),"fitted",((f-b)[np.ix_(m,s)].sum()*C).round(1),"mean height real/fitted",(a-off)[np.ix_(m,s)].mean().round(1),f[np.ix_(m,s)].mean().round(1))
cells=abs(e-b)>.5; q=(a-f)[cells]; print("changed cells",int(cells.sum()),"after-fitted mean",q.mean().round(2),"sd",q.std().round(2),"error_fitted with offset removed",np.sqrt(((a-off-f)[cells]**2).mean()).round(2))
# flat swept surface vs blade height
ins=np.zeros_like(cells); ins[np.ix_((u>95)&(u<140),(v>18)&(v<62))]=1; ins[np.ix_((u>205)&(u<235),(v>18)&(v<62))]=1; ins&=cells; print("swept surface height mean",a[ins].mean().round(2),"sd",a[ins].std().round(2),"blade",round(np.mean(act[5:7]),2),"below blade",round(np.mean(act[5:7])-a[ins].mean(),2))
def wallvol(k):
    i=json.load(open(f"{O}/{k}/result.json")); ar=site.Area if 0 else None; p=h.transform(np.load(f"{O}/{k}/raw.npz")["points"].astype(float),np.array(i["T_base_cloud"])); A=site.register(site.load(os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/site.json"),"lower"),json.load(open(os.path.expanduser("~/c1_logs/session_prep/bed_final2.json")))); g=h.build(A.to_local(p)+[30,30,0],A.length+60,A.width+60,margin=0,cell=2.,z_max=60.); return g,A
g0,A=wallvol("before"); g1,_=wallvol("after"); U,V=g0.u-30,g0.v-30; dz=g1.z-g0.z
for n,s in (("road-side wall top",(V>A.width+3)&(V<A.width+14)),("holder-side wall top",(V<-3)&(V>-14))): x=dz[np.ix_((U>5)&(U<A.length-5),s)]; print(n,"height change median",np.nanmedian(x).round(2),"mean",np.nanmean(x).round(2),"volume mL",(np.nansum(x)*C).round(1),"cells raised >2mm",int((x>2).sum()))
def tr(p,ref,zz): return None
fit=lambda q:((sh(f,q,order=1,mode="nearest")-(a-off))[cells]**2).mean(); s=min((minimize(fit,[x,y],method="Nelder-Mead") for x in (-1,0,1) for y in (-1,0,1)),key=lambda t:t.fun); print("pattern offset real vs fitted: u",round(2*s.x[0],1),"v",round(2*s.x[1],1),"rms",round(s.fun**.5,2))
