import os,json,time,numpy as np,rclpy
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
from paving_flatten.height_map_node import tf_to_matrix
from paving_flatten import height_map as h
D=os.path.expanduser("~/c1_logs/session_prep/layout_above/")
rclpy.init(); n=rclpy.create_node("prep_tf"); b=Buffer(); l=TransformListener(b,n); t=time.time()
while time.time()-t<3: rclpy.spin_once(n,timeout_sec=.1)
fr=sorted(x.split()[1] for x in b.all_frames_as_string().splitlines() if x.startswith("Frame")); print(fr)
F=h.posx_to_matrix(json.load(open(D+"live.json"))["flange"][:6]); G=np.eye(4); G[2,3]=228
root="base_link" if "base_link" in fr else fr[0]
tips=[f for f in fr if any(k in f for k in ("finger","knuckle","tip"))]
for f in tips+["link_6"]:
    try: T=tf_to_matrix(b.lookup_transform(root,f,Time()).transform); print(f,"base",T[:3,3].round(1),"in tool frame",(np.linalg.inv(F@G)@T)[:3,3].round(1))
    except Exception as e: print(f,type(e).__name__)
# highest thing under the open fingers at the pick pose, camera heights
K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); T=F@G@np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")); d=np.load(D+"depth.npz")["depth"].astype(float); d[d==0]=np.nan; d=np.nanmedian(d,0); v,u=np.mgrid[:720,:1280]
B=np.stack([(u-K[0,2])/K[0,0]*d,(v-K[1,2])/K[1,1]*d,d],-1)@T[:3,:3].T+T[:3,3]; P=h.posx_to_matrix([573.25,-226.8,55.92,170.6,179.02,82.32]); L=(B-P[:3,3])@P[:3,:3]
for nme,a,c in (("tool x",0,1),("tool y",1,0)):
    for s in (-1,1):
        m=(s*L[...,a]>25)&(s*L[...,a]<75)&(abs(L[...,c])<18); print(nme,"side",s,"highest object (robot height mm)",(np.nanpercentile(B[...,2][m],99.5)-9.7).round(1),"points",int(m.sum()))
n.destroy_node(); rclpy.shutdown()
