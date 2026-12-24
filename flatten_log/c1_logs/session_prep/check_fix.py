"""Offline check of the newest capture: bed fit, holder shift versus the photo before the fix, gravel margin."""
import os, sys, json, numpy as np, cv2
from paving_flatten import site, planner, sand_sim as sim, height_map as h
from paving_flatten.stroke_node import PICK
D=os.path.expanduser("~/c1_logs/session_prep/"); W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/")
d=sys.argv[1]+"/before/"; info=json.load(open(d+"result.json")); T=np.array(info["T_base_cloud"]); raw=np.load(d+"raw.npz")["points"].astype(float)
base=site.load(W+"site.json","lower"); b=json.load(open(W+"bed_lower.json")); fits=[]
for i in range(8):
    a=site.register(base,b); l=a.to_local(h.transform(raw,T)); w=h.build(l+[30,30,0],a.length+60,a.width+60,margin=0,cell=1.,z_max=45.); s=h.bed_shift(w,30,a.length,a.width)
    print("fit",i,"center",np.round(a.center,2),"yaw",round(a.yaw,2),"shift",s.round(2)); fits.append((np.abs(s).max(),b,a,l,w))
    if np.isnan(s).any(): break
    c=a.to_base([[a.length/2+s[0],a.width/2+s[1:].mean()]])[0]; b={"x0":c[0]-a.length/2,"x1":c[0]+a.length/2,"y0":c[1]-a.width/2,"y1":c[1]+a.width/2,"yaw":a.yaw+float(np.degrees((s[2]-s[1])/(a.length/2-10)))}
_,b,a,l,w=min((f for f in fits if np.isfinite(f[0])),key=lambda f:f[0]); json.dump(b,open(D+"bed_fit.json","w"),indent=1)
g=h.plan_grid(h.build(l,a.length,a.width,z_max=45.),sim.SHAPE,sim.CELL)
print("best fit",b); print("gravel mean",g.mean().round(2),"block (mean,max) dev",[round(float(v),2) for v in planner.score(g)[:2]],"1-99%",np.percentile(g,[1,99]).round(1),"sixths",[round(float(p.mean()-g.mean()),1) for p in np.array_split(g,6,0)])
u,v,z=w.u-30,w.v-30,w.z
def edge(wall,sand,name,ax):
    m=np.nanmedian(wall,ax)-np.nanpercentile(sand,90,ax); m=m[np.isfinite(m)]; print(name,"wall minus gravel mm: median",np.median(m).round(1),"10% low",np.percentile(m,10).round(1),"share under 5 mm",(m<5).mean().round(2))
iu=(u>5)&(u<a.length-5); iv=(v>5)&(v<a.width-5)
edge(z[iu][:,(v>-12)&(v<-5)],z[iu][:,(v>5)&(v<14)],"near side",1); edge(z[iu][:,(v>a.width+5)&(v<a.width+12)],z[iu][:,(v>a.width-14)&(v<a.width-5)],"far side",1)
edge(z[(u>-12)&(u<-5)][:,iv],z[(u>5)&(u<14)][:,iv],"left end",0); edge(z[(u>a.length+5)&(u<a.length+12)][:,iv],z[(u>a.length-14)&(u<a.length-5)][:,iv],"right end",0)
A=cv2.imread(D+"view_before_fix.png"); B=cv2.imread(D+"view.png"); ga,gb=(cv2.cvtColor(x,cv2.COLOR_BGR2GRAY) for x in (A,B))
def match(name,x0,y0,x1,y1,m=45):
    r=cv2.matchTemplate(gb[y0-m:y1+m,x0-m:x1+m],ga[y0:y1,x0:x1],cv2.TM_CCOEFF_NORMED); _,s,_,p=cv2.minMaxLoc(r); dx,dy=p[0]-m,p[1]-m; print(name,"moved px",(dx,dy),"~mm image x,y",(round(dx*.463,1),round(dy*.463,1)),"score",round(s,3))
match("scraper holder",742,462,848,636); match("table reference (screw)",1040,512,1114,586)
K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); Ti=np.linalg.inv(h.posx_to_matrix(info["tcp"])@np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")))
def px(x,y,zz): q=K@(Ti@[x,y,zz,1])[:3]; return tuple(int(round(t)) for t in q[:2]/q[2])
for im in (A,B): cv2.drawMarker(im,px(PICK[0],PICK[1],60),(0,0,255),cv2.MARKER_CROSS,24,2)
cv2.imwrite(D+"dock_check.png",np.hstack([cv2.resize(x[440:680,540:900],None,fx=2,fy=2) for x in (A,B)]))
cv2.polylines(B,[np.array([px(*a.to_base([[p,q]])[0],30) for p,q in ((0,0),(a.length,0),(a.length,a.width),(0,a.width))])],True,(0,160,0),2); cv2.imwrite(D+"check_photo.png",B)
