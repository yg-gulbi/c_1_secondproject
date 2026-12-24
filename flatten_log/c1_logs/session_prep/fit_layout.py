import os, json, numpy as np, cv2
from paving_flatten import site, height_map as h
from paving_flatten.stroke_node import PICK
D=os.path.expanduser("~/c1_logs/session_prep/layout_now/"); Y=os.path.expanduser("~/c_1_flatten/c_1_secondproject/flatten_log/live_height_20261223_204703/"); W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/")
K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); HE=np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")); S=4   # px per mm
def cam(p): F=h.posx_to_matrix(json.load(open(p+"live.json"))["flange"][:6]); G=np.eye(4); G[2,3]=228; return F@G@HE
Ty,Tn=cam(Y),cam(D); iy,inn=cv2.imread(Y+"color.jpg"),cv2.imread(D+"color.png")
def ortho(im,T,z,x0,x1,y0,y1):
    X,Yy=np.meshgrid(np.arange(x0,x1,1/S),np.arange(y0,y1,1/S)); P=np.stack([X,Yy,np.full_like(X,z)],-1)-T[:3,3]; q=(P@T[:3,:3])@K.T
    return cv2.remap(im,(q[...,0]/q[...,2]).astype(np.float32),(q[...,1]/q[...,2]).astype(np.float32),cv2.INTER_LINEAR)
def rigid(z,box,mask,name):
    x0,x1,y0,y1=box; a,b=(cv2.cvtColor(ortho(i,T,z,*box),cv2.COLOR_BGR2GRAY).astype(np.float32) for i,T in ((iy,Ty),(inn,Tn)))
    a,b=(cv2.GaussianBlur(q,(0,0),2) for q in (a,b)); best=None
    for dy in range(-10,5,2):
        for rot in (-2,-1,0,1):
            c0=np.array([a.shape[1],a.shape[0]])/2; r=np.radians(rot); M=np.array([[np.cos(r),-np.sin(r),0],[np.sin(r),np.cos(r),0]],np.float32); M[:,2]=c0-M[:,:2]@c0+[0,dy*S]
            try: cc,M=cv2.findTransformECC(a,b,M,cv2.MOTION_EUCLIDEAN,(3,200,1e-7),mask(x0,x1,y0,y1).astype(np.uint8),5)
            except cv2.error: continue
            if best is None or cc>best[0]: best=(cc,M)
    cc,M=best; ang=np.degrees(np.arctan2(M[1,0],M[0,0]))
    f=lambda p:(M[:,:2]@((np.array(p)-[x0,y0])*S)+M[:,2])/S+[x0,y0]
    print(f"{name}: correlation {cc:.3f} rotation {ang:.2f} deg"); return f,ang
def grid(x0,x1,y0,y1): return np.meshgrid(np.arange(x0,x1,1/S),np.arange(y0,y1,1/S))
def wall(*b):
    X,Yy=grid(*b); r=np.radians(1.1); u=(X-509.63)*np.cos(r)+(Yy+116.12)*np.sin(r); v=-(X-509.63)*np.sin(r)+(Yy+116.12)*np.cos(r); return ((abs(u)>153)|(abs(v)>41))&(abs(u)<183)&(abs(v)<56)&~((u>110)&(v<-41))
f,ang=rigid(30.3,(320,700,-190,-40),wall,"sidewalk walls")
c=f([509.63,-116.12]); bed={"x0":c[0]-152.395,"x1":c[0]+152.395,"y0":c[1]-40.105,"y1":c[1]+40.105,"yaw":1.1+ang}; print("bed center",c.round(2),"yaw",round(1.1+ang,2)); json.dump(bed,open(D+"bed_photo.json","w"),indent=1)
print("fixed screw check (should be 0):",end=" "); g,_=rigid(0,(665,725,-270,-190),lambda *b:np.ones(grid(*b)[0].shape),"screw"); print((g([695,-230])-[695,-230]).round(2))
for z in (20,60):
    g,r=rigid(z,(540,612,-285,-165),lambda *b:np.ones(grid(*b)[0].shape),f"holder at z={z}"); p=g(PICK[:2]); print("   PICK old",PICK[:2],"-> new",p.round(2),"shift",(p-PICK[:2]).round(2),"turn",round(r,2))
def height(p,T):
    d=np.load(p+"depth.npz")["depth"].astype(float); d[d==0]=np.nan; d=np.nanmedian(d,0); v,u=np.mgrid[:720,:1280]; q=np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1); return q@T[:3,:3].T+T[:3,3]
for n,p,T in (("yesterday",Y,Ty),("now",D,Tn)):
    B=height(p,T).reshape(-1,3); s=B[(B[:,0]>545)&(B[:,0]<610)&(B[:,1]<-175)&(B[:,1]>-280)&(B[:,2]>40)&(B[:,2]<140)]; top=s[s[:,2]>np.percentile(s[:,2],99)-6]; print(n,"holder top height",np.percentile(top[:,2],50).round(1),"top centre",((top[:,:2].min(0)+top[:,:2].max(0))/2).round(1),"size",np.ptp(top[:,:2],0).round(1),"points",len(top))
o=np.vstack([cv2.flip(ortho(i,T,30.3,320,700,-290,-40),0) for i,T in ((iy,Ty),(inn,Tn))]); cv2.imwrite(D+"ortho_yesterday_now.png",o)
q=[]; a=site.register(site.load(W+"site.json","lower"),bed); Ti=np.linalg.inv(Tn)
for u,v in ((0,0),(a.length,0),(a.length,a.width),(0,a.width)): x=K@(Ti@[*a.to_base([[u,v]])[0],30.3,1])[:3]; q.append(x[:2]/x[2])
im=inn.copy(); cv2.polylines(im,[np.round(q).astype(int)],True,(0,160,0),1); cv2.imwrite(D+"bed_photo.png",im)
