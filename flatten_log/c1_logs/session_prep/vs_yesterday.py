import os, json, numpy as np, cv2
from paving_flatten import site, height_map as h
D=os.path.expanduser("~/c1_logs/session_prep/"); Y=os.path.expanduser("~/c_1_flatten/c_1_secondproject/flatten_log/live_height_20261223_204703/"); W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/")
G=lambda p:cv2.cvtColor(cv2.imread(p),cv2.COLOR_BGR2GRAY)
y=G(Y+"color.jpg"); T={"first today":G(D+"view_before_fix.png"),"now":G(D+"view.png")}
R={"table screw":(1040,512,1114,586),"steel plate left":(20,200,270,480),"scraper holder":(742,462,848,636),"sidewalk left end":(284,266,346,418),"sidewalk right end":(990,220,1046,312)}
for k,(x0,y0,x1,y1) in R.items():
    for n,t in T.items():
        m=30; X0,Y0,X1,Y1=max(x0-m,0),max(y0-m,0),min(x1+m,1280),min(y1+m,720)
        r=cv2.matchTemplate(t[Y0:Y1,X0:X1],y[y0:y1,x0:x1],cv2.TM_CCOEFF_NORMED); _,s,_,p=cv2.minMaxLoc(r); d=np.array([X0+p[0]-x0,Y0+p[1]-y0]); print(f"{k:20s} {n:12s} px {d.tolist()} ~mm {(d*.463).round(1).tolist()} score {s:.2f}")
# yesterday's depth through the same wall fit used by the program
L=json.load(open(Y+"live.json")); K=np.array(L["info"]["k"]).reshape(3,3); z=np.load(Y+"depth.npz")["depth"].astype(float); z[z==0]=np.nan
F=h.posx_to_matrix(L["flange"][:6]); Q=np.eye(4); Q[2,3]=228; M=F@Q@np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")); v,u=np.mgrid[:720,:1280]
P=[]
for d in z:
    p=np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1)[180:540,260:1060].reshape(-1,3); p=p[np.isfinite(p[:,2])]; P.append(p@M[:3,:3].T+M[:3,3])
P=np.concatenate(P); b=json.load(open(W+"bed_lower.json")); base=site.load(W+"site.json","lower")
for i in range(5):
    a=site.register(base,b); w=h.build(a.to_local(P)+[30,30,0],a.length+60,a.width+60,margin=0,cell=1.,z_max=45.); s=h.bed_shift(w,30,a.length,a.width); print("yesterday fit",i,"center",np.round(a.center,2),"yaw",round(a.yaw,2),"shift",s.round(2))
    if np.isnan(s).any(): break
    c=a.to_base([[a.length/2+s[0],a.width/2+s[1:].mean()]])[0]; b={"x0":c[0]-a.length/2,"x1":c[0]+a.length/2,"y0":c[1]-a.width/2,"y1":c[1]+a.width/2,"yaw":a.yaw+float(np.degrees((s[2]-s[1])/(a.length/2-10)))}
