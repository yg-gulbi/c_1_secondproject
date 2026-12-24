import os,json,numpy as np,cv2
from paving_flatten import height_map as h
D=os.path.expanduser("~/c1_logs/session_prep/layout_above/"); K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); F=h.posx_to_matrix(json.load(open(D+"live.json"))["flange"][:6]); G=np.eye(4); G[2,3]=228; T=F@G@np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")); Ti=np.linalg.inv(T); im=cv2.imread(D+"color.png")
P=h.posx_to_matrix([573.25,-226.8,55.92,170.6,179.02,82.32])
def px(q): x=K@(Ti@[*q,1])[:3]; return tuple(int(round(v)) for v in x[:2]/x[2])
# grasp frame at pick depth in CAMERA height (+9.7): centre, jaw axis candidates x (red) and y (blue), +-49 mm opening, +-9.8 mm grip
for up,w in ((9.7,2),(35,1)):
    for ax,c in ((0,(0,0,255)),(1,(255,80,0))):
        for r in (49,9.8):
            a,b=[P[:3,3]+[0,0,up]+s*r*P[:3,ax] for s in (-1,1)]; cv2.line(im,px(a),px(b),c,w)
            for q in (a,b): cv2.circle(im,px(q),5,c,2)
cv2.imwrite(D+"overlay.png",im)
d=np.load(D+"depth.npz")["depth"].astype(float); d[d==0]=np.nan; d=np.nanmedian(d,0); v,u=np.mgrid[:720,:1280]; q=np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1); B=(q@T[:3,:3].T+T[:3,3]); L=(B-P[:3,3])@P[:3,:3]
m=(abs(L[...,0])<60)&(abs(L[...,1])<60)&(B[...,2]>40)
for lo in range(40,95,5):
    s=L[m&(B[...,2]>=lo)&(B[...,2]<lo+5)]; 
    if len(s)>150: print("camera z",lo,"n",len(s),"tool x 2-98%",np.percentile(s[:,0],[2,98]).round(1),"tool y",np.percentile(s[:,1],[2,98]).round(1))
