import os,json,glob,numpy as np
from paving_flatten import site,height_map as h
W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/"); a=site.register(site.load(W+"site.json","lower"),json.load(open(os.path.expanduser("~/c1_logs/session_prep/layout_now/bed_photo.json"))))
t=np.arange(-12,15.1,1.5)
def face(z,s,full=False):
    i=np.argsort(s); i=i[(s[i]>-13)&(s[i]<16)]; ok=np.isfinite(z[:,i]).mean(1)>.8; z=z[ok][:,i]
    H=np.array([np.interp(t,s[i][np.isfinite(r)],r[np.isfinite(r)]) for r in z]).reshape(-1,len(t)); wl,lo=np.median(H[:,:5],1),np.median(H[:,-5:],1); g=wl-lo>=4; h_,half=H[g],((wl+lo)/2)[g]; k=np.argmax(h_<half[:,None],1); q=k>0; h_,half,k=h_[q],half[q],k[q]
    if len(h_)<10: return np.nan,len(h_)
    A,B=h_[np.arange(len(h_)),k-1],h_[np.arange(len(h_)),k]; e=t[k-1]+1.5*(A-half)/(A-B); return np.median(e),len(e),np.percentile(e,[25,75]).round(1)
ds=sorted(glob.glob(os.path.expanduser("~/c1_logs/one_stroke/*/before")))[3:]
P0=[]
for d in ds:
    info=json.load(open(d+"/result.json")); p=h.transform(np.load(d+"/raw.npz")["points"].astype(float),np.array(info["T_base_cloud"])); P0.append(p)
def rep(name,p):
    w=h.build(a.to_local(p)+[30,30,0],a.length+60,a.width+60,margin=0,cell=1.,z_max=45.); u,v=w.u-30,w.v-30; print("==",name,"n",len(p),"finite",round(float(np.isfinite(w.z).mean()),3),"shift",h.bed_shift(w,30,a.length,a.width).round(2))
    for nm,part in (("left half",(u>10)&(u<a.length/2)),("right half",(u>a.length/2)&(u<a.length-10))):
        for side,s in (("robot-side wall",v),("road-side wall",a.width-v)): r=face(w.z[part],s); print("  ",nm,side,"edge",np.round(r[0],2),"rows",r[1],"25-75%",r[2] if len(r)>2 else "")
for d,p in zip(ds,P0): rep(d.split("/")[-2][9:15],p)
rep("last 4 captures pooled",np.concatenate(P0))
print("poses",[np.round(json.load(open(d+"/result.json"))["tcp"],2).tolist() for d in ds])
