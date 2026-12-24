import os,json,numpy as np
from paving_flatten import height_map as h
S=os.path.expanduser("~/c1_logs/session_prep/"); K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); HE=np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")); v,u=np.mgrid[:720,:1280]
P=json.load(open(sorted(__import__("glob").glob(os.path.expanduser("~/c1_logs/one_stroke/*/plan.json")))[-1]))["gripper_poses"]
B=[]
for n in ("layout_after_diagonal","layout_above"):
    D=S+n+"/"; F=h.posx_to_matrix(json.load(open(D+"live.json"))["flange"][:6]); G=np.eye(4); G[2,3]=228; T=F@G@HE; d=np.load(D+"depth.npz")["depth"].astype(float); d[d==0]=np.nan; d=np.nanmedian(d,0); q=(np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1)@T[:3,:3].T+T[:3,3]).reshape(-1,3); q=q[np.isfinite(q).all(1)&(q[:,0]>430)&(q[:,0]<640)&(q[:,1]>-290)&(q[:,1]<-60)]; q[:,2]-=9.7; B.append(q)
B=np.concatenate(B)
for lo,hi in ((40,60),(60,80),(80,100),(100,125)):
    s=B[(B[:,2]>=lo)&(B[:,2]<hi)]; print("robot height",lo,hi,"points",len(s),"x",np.percentile(s[:,0],[1,99]).round(0) if len(s)>50 else "","closest-to-sidewalk y",np.percentile(s[:,1],99).round(1) if len(s)>50 else "")
for w in np.linspace(0,1,5):
    T=h.posx_to_matrix(list(np.array(P[0])+w*(np.array(P[1])-P[0]))); L=(B-T[:3,3])@T[:3,:3]; up=-L[:,2]; c=(B[:,2]>40)&(up>-10); L,up=L[c],up[c]; r=[]
    for a,b,hx,hy in ((-10,30,22,14),(30,75,45,16),(75,150,75,38)):  # generous boxes: fingertips, closed fingers/knuckles, body
        m=(up>=a)&(up<b); dx=np.maximum(abs(L[m,0])-hx,0); dy=np.maximum(abs(L[m,1])-hy,0); r.append(round(float(np.percentile(np.hypot(dx,dy),.5)),1) if m.sum()>20 else "none")
    print("TCP y",round(T[1,3],1),"gap to nearest object mm: fingertips",r[0],"fingers",r[1],"body",r[2])
