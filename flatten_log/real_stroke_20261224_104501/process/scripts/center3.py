import os,json,numpy as np
from paving_flatten import height_map as h
S=os.path.expanduser("~/c1_logs/session_prep/"); K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); HE=np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")); P=h.posx_to_matrix([573.25,-226.8,55.92,170.6,179.02,82.32]); v,u=np.mgrid[:720,:1280]
for n in ("layout_pre","layout_above","layout_low"):
    D=S+n+"/"; F=h.posx_to_matrix(json.load(open(D+"live.json"))["flange"][:6]); G=np.eye(4); G[2,3]=228; T=F@G@HE; d=np.load(D+"depth.npz")["depth"].astype(float); d[d==0]=np.nan; d=np.nanmedian(d,0)
    B=np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1)@T[:3,:3].T+T[:3,3]; L=(B-P[:3,3])@P[:3,:3]; m=(abs(L[...,0])<45)&(abs(L[...,1])<32)&(B[...,2]>40)&(B[...,2]<110)
    z=B[...,2][m]
    if len(z)<200: print(n,"too few points",len(z)); continue
    top=np.percentile(z,90); t=m&(abs(B[...,2]-top)<4); s=L[t]
    # edges of the top plate along the jaw axis, row by row along tool y
    W=[(np.percentile(s[a,0],2),np.percentile(s[a,0],98)) for y in np.arange(-12,10,2) for a in [abs(s[:,1]-y)<1.5] if a.sum()>40]; W=np.array(W)
    if len(W)==0: print(n,"no rows"); continue
    c=W.mean(1); print(n,"top z",top.round(1),"rows",len(W),"edges",np.median(W,0).round(1),"width",np.median(np.ptp(W,1)).round(1),"centre toward sidewalk mm",(-np.median(c)).round(1),"spread",c.std().round(1),"image row max",np.where(t)[0].max())
