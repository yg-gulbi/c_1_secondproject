import os, json, numpy as np, cv2
from paving_flatten import site, height_map as h
from paving_flatten.stroke_node import PICK
D=os.path.expanduser("~/c1_logs/session_prep/"); W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/")
K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); HE=np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy"))
O=os.path.expanduser("~/c1_logs/one_stroke/"); R={"before_fix":(O+"20261224_102055_973912/before/","view_before_fix.png"),"after_fix":(O+"20261224_102411_235706/before/","view.png")}
crops=[]
for k,(d,f) in R.items():
    info=json.load(open(d+"result.json")); T=h.posx_to_matrix(info["tcp"])@HE; Ti=np.linalg.inv(T); im=cv2.imread(D+f)
    px=lambda p:(lambda x:x[:2]/x[2])(K@(Ti@[*p,1])[:3])
    q=[px([PICK[0],PICK[1],z]) for z in (10,60,100)]; print(k,"PICK px at z=10,60,100:",np.round(q).tolist())
    for z,c in ((10,(255,0,255)),(60,(0,0,255)),(100,(0,255,255))): cv2.drawMarker(im,tuple(int(v) for v in px([PICK[0],PICK[1],z])),c,cv2.MARKER_CROSS,24,2)
    # base coordinates of image points at z=60 -> scale
    for uv in ((600,480),(800,480),(800,640)):
        r=T[:3,:3]@np.linalg.solve(K,[*uv,1.]); o=T[:3,3]; print("  px",uv,"-> base xy at z=60",(o+r*(60-o[2])/r[2])[:2].round(1))
    crops.append(cv2.resize(im[440:680,540:900],None,fx=2,fy=2)); cv2.putText(crops[-1],k,(10,40),0,1.2,(0,0,255),3)
    # iterate bed fit
    raw=np.load(d+"raw.npz")["points"].astype(float); TT=np.array(info["T_base_cloud"]); a=site.register(site.load(W+"site.json","lower"),json.load(open(W+"bed_lower.json")))
    for i in range(5):
        l=a.to_local(h.transform(raw,TT)); w=h.build(l+[30,30,0],a.length+60,a.width+60,margin=0,cell=1.,z_max=45.); s=h.bed_shift(w,30,a.length,a.width); print("  fit",i,"center",np.round(a.center,2),"yaw",round(a.yaw,2),"shift",s.round(2))
        c=a.to_base([[a.length/2+s[0],a.width/2+s[1:].mean()]])[0]; b={"x0":c[0]-a.length/2,"x1":c[0]+a.length/2,"y0":c[1]-a.width/2,"y1":c[1]+a.width/2,"yaw":a.yaw+np.degrees((s[2]-s[1])/(a.length/2-10))}
        a=site.register(site.load(W+"site.json","lower"),b)
cv2.imwrite(D+"dock_compare.png",np.hstack(crops))
