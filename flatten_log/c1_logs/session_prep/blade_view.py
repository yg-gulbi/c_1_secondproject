import os,numpy as np,cv2
D=os.path.expanduser("~/c1_logs/session_prep/layout_held/"); K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); Ti=np.linalg.inv(np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy"))); im=cv2.imread(D+"color.png")
def px(p): x=K@(Ti@[*p,1])[:3]; return tuple(int(round(v)) for v in x[:2]/x[2])
for z,c in ((47.3,(0,0,255)),(20,(0,255,255))):
    cv2.line(im,px((-37.5,0,z)),px((37.5,0,z)),c,2)
    for y in (-10,-5,5,10): cv2.line(im,px((-4,y,z)),px((4,y,z)),c,1); 
    print("z",z,"centre px",px((0,0,z)),"y+5",px((0,5,z)),"y-5",px((0,-5,z)),"ends",px((-37.5,0,z)),px((37.5,0,z)))
g=cv2.convertScaleAbs(im,alpha=1.6,beta=25); cv2.imwrite(D+"blade.png",cv2.resize(g[420:720,480:1050],None,fx=2.2,fy=2.2,interpolation=cv2.INTER_CUBIC))
r=cv2.imread(D+"color.png"); cv2.imwrite(D+"blade_raw.png",cv2.resize(cv2.convertScaleAbs(r,alpha=2.2,beta=30)[420:720,480:1050],None,fx=2.2,fy=2.2,interpolation=cv2.INTER_CUBIC))
d=np.nanmedian(np.where((q:=np.load(D+"depth.npz")["depth"].astype(float))>0,q,np.nan),0); v,u=np.mgrid[:720,:1280]; T=np.linalg.inv(Ti); L=np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1)@T[:3,:3].T+T[:3,3]
m=(abs(L[...,0])<50)&(abs(L[...,1])<40)&(L[...,2]>-20)&(L[...,2]<60)
for z in range(-20,60,10):
    s=L[m&(L[...,2]>=z)&(L[...,2]<z+10)]
    if len(s)>100: print("tool z",z,"n",len(s),"x",np.percentile(s[:,0],[2,98]).round(1),"y",np.percentile(s[:,1],[2,98]).round(1))
