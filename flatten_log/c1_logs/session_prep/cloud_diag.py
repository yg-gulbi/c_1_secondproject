import os,json,glob,numpy as np
from scipy.ndimage import shift as sh, gaussian_filter
from scipy.optimize import minimize
from paving_flatten import site,sand_sim as sim,height_map as h
W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/"); S=os.path.expanduser("~/c1_logs/session_prep/"); a=site.register(site.load(W+"site.json","lower"),json.load(open(S+"layout_now/bed_photo.json")))
ds=sorted(glob.glob(os.path.expanduser("~/c1_logs/one_stroke/*/before")))[3:]; M={}
g=lambda p: h.plan_grid(h.build(a.to_local(p),a.length,a.width,z_max=45.),sim.SHAPE,sim.CELL)
for d in ds:
    i=json.load(open(d+"/result.json")); T=np.array(i["T_base_cloud"]); print(d.split("/")[-2][9:15],"cloud frame",i["cloud_frame"],"T xyz",T[:3,3].round(2),"stamps",np.round(np.array(i["stamp"])%1000,2)); M[d.split("/")[-2][9:15]]=g(h.transform(np.load(d+"/raw.npz")["points"].astype(float),T))
K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); HE=np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")); v,u=np.mgrid[180:540,260:1060]
for n in ("layout_back","layout_after_abort"):
    D=S+n+"/"; F=h.posx_to_matrix(json.load(open(D+"live.json"))["flange"][:6]); G=np.eye(4); G[2,3]=228; T=F@G@HE; P=[]
    for d in np.load(D+"depth.npz")["depth"][:,180:540,260:1060].astype(float): P.append((np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1)[d>0])@T[:3,:3].T+T[:3,3])
    M["aligned "+n[7:]]=g(np.concatenate(P))
ref=M["103950"]; s=(slice(6,-6),slice(5,-5))
for k,z in M.items():
    f=lambda q:((sh(z,q[:2],order=1,mode="nearest")-ref-q[2])[s]**2).mean(); r=min((minimize(f,[x,y,0],method="Nelder-Mead",options=dict(maxiter=300)) for x in (-1,0,1) for y in (-1,0,1)),key=lambda r:r.fun); e=(z-ref)[s]
    U,V=np.mgrid[:z.shape[0],:z.shape[1]]; A=np.c_[np.ones(z.size),U.ravel()*2-152,V.ravel()*2-40]; c=np.linalg.lstsq(A,(z-ref).ravel(),rcond=None)[0]
    print(f"{k:24s} vs 103950: mean {e.mean():+.2f} rms {np.sqrt((e**2).mean()):.2f} max {abs(e).max():.2f} | gravel pattern shift u {-2*r.x[0]:+.2f} v {-2*r.x[1]:+.2f} mm z {r.x[2]:+.2f} rms after {np.sqrt(r.fun):.2f} | tilt over length {c[1]*304:+.2f} width {c[2]*80:+.2f} mm")
