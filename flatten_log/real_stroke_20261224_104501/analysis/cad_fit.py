import os,sys,numpy as np,cv2
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation as Ro
sys.path.insert(0,os.path.expanduser("~/c1_logs/session_prep")); D=os.path.expanduser("~/c1_logs/session_prep/")
b=open(D+"cad/rg2_scraper_v5.stl","rb").read(); t=np.frombuffer(b[84:],np.dtype([("n","<f4",3),("v","<f4",(3,3)),("a","<u2")]))["v"].astype(float)
# CAD (X thickness, Y blade width, Z up from tip) -> tool (x along blade, y thickness, z down), tip at 47.3
V=np.stack([t[...,1],t[...,0],47.3-t[...,2]],-1); K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); Ti=np.linalg.inv(np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy"))); g=cv2.cvtColor(cv2.imread(D+"layout_held/color.png"),cv2.COLOR_BGR2GRAY); im=cv2.imread(D+"layout_held/color.png")
r0,r1,c0,c1=648,706,560,985; dark=(cv2.GaussianBlur(g,(3,3),0)<75)[r0:r1,c0:c1]; S=2
grip=np.array([0,0,0.])
def mask(q):
    dx,dy,dz,pitch,yaw=q; P=(V-grip)@Ro.from_euler("xz",[pitch,yaw],degrees=True).as_matrix().T+grip+[dx,dy,dz]; C=P@Ti[:3,:3].T+Ti[:3,3]; p=C@K.T; p=p[...,:2]/p[...,2:]
    m=np.zeros(((r1-r0)*S,(c1-c0)*S),np.uint8); cv2.fillPoly(m,[],1); pts=np.round((p-[c0,r0])*S*16).astype(np.int32)
    for a in pts: cv2.fillConvexPoly(m,a,1,shift=4)
    return cv2.resize(m.astype(np.float32),(c1-c0,r1-r0),interpolation=cv2.INTER_AREA)
W=np.ones_like(dark,float)
def cost(q): return float((W*abs(mask(q)-dark)).mean())
def fit(free,starts):
    best=None
    for s in starts:
        z=np.zeros(5); 
        f=lambda p:cost(np.put(z,free,p) or z)
        r=minimize(f,s,method="Nelder-Mead",options=dict(maxiter=130,initial_simplex=np.array([s]+[np.array(s)+np.eye(len(s))[i]*(3 if free[i]<3 else 2) for i in range(len(s))]),xatol=.05,fatol=1e-6))
        if best is None or r.fun<best.fun: best=r
    z=np.zeros(5); z[free]=best.x; return z,best.fun
print("cost at assumed position",round(cost(np.zeros(5)),4))
for n,free,st in (("dx,dy",[0,1],[(0,-4)]),("dx,dy,dz",[0,1,2],[(0,-4,0),(0,-4,-8)]),("dx,dy,dz,pitch,yaw",[0,1,2,3,4],[(0,-4,0,0,0),(0,-3,-5,0,0)])):
    q,f=fit(free,st); print(n,"-> dx %.1f dy %.1f dz %.1f mm pitch %.1f yaw %.1f deg"%tuple(q),"cost",round(f,4)); P=Ro.from_euler("xz",q[3:],degrees=True).apply([0,0,47.3])+q[:3]; print("    blade tip in gripper frame",P.round(1))
m=(mask(q)>.5).astype(np.uint8); o=im.copy(); 
for M,c in ((m,(0,255,0)),((mask(np.zeros(5))>.5).astype(np.uint8),(0,0,255))):
    k,_=cv2.findContours(M,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE); cv2.drawContours(o,[a+[c0,r0] for a in k],-1,c,1)
cv2.imwrite(D+"layout_held/cad_fit.png",cv2.resize(cv2.convertScaleAbs(o,alpha=1.5,beta=20)[600:720,540:1000],None,fx=2.6,fy=2.6))
