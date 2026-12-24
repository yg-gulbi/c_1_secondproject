import os,json,numpy as np
from paving_flatten import site,planner,sand_sim as sim,height_map as h
D=os.path.expanduser("~/c1_logs/session_prep/layout_back/"); W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/")
K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); F=h.posx_to_matrix(json.load(open(D+"live.json"))["flange"][:6]); G=np.eye(4); G[2,3]=228; T=F@G@np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy"))
v,u=np.mgrid[180:540,260:1060]; P=[]
for d in np.load(D+"depth.npz")["depth"][:,180:540,260:1060].astype(float):
    q=np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1)[d>0]; P.append(q@T[:3,:3].T+T[:3,3])
P=np.concatenate(P); a=site.register(site.load(W+"site.json","lower"),json.load(open(os.path.expanduser("~/c1_logs/session_prep/layout_now/bed_photo.json")))); l=a.to_local(P); w=h.build(l+[30,30,0],a.length+60,a.width+60,margin=0,cell=1.,z_max=45.)
print("photo bed, wall shift from depth",h.bed_shift(w,30,a.length,a.width).round(2)); g=h.plan_grid(h.build(l,a.length,a.width,z_max=45.),sim.SHAPE,sim.CELL); print("gravel mean",g.mean().round(2),"dev",[round(float(x),2) for x in planner.score(g)[:2]])
U,V,z=w.u-30,w.v-30,w.z; iv=(V>5)&(V<a.width-5); r=np.nanmedian(z[(U>a.length+5)&(U<a.length+12)][:,iv],0)-np.nanpercentile(z[(U>a.length-14)&(U<a.length-5)][:,iv],90,0); print("right end wall minus gravel: median",np.nanmedian(r).round(1),"under 5 mm",(r<5).mean().round(2))
