import os, json, numpy as np, cv2, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from paving_flatten import site, planner, height_map as h
W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/"); D=os.path.expanduser("~/c1_logs/session_prep/"); O=os.path.expanduser("~/c1_logs/one_stroke/20261224_102055_973912/")
base=site.load(W+"site.json","lower"); old=site.register(base,json.load(open(W+"bed_lower.json"))); new=site.register(base,json.load(open(O+"bed_found.json")))
info=json.load(open(O+"before/result.json")); K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]])
Ti=np.linalg.inv(h.posx_to_matrix(info["tcp"])@np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")))
cor=lambda a:[a.to_base([[u,v]])[0] for u,v in ((0,0),(a.length,0),(a.length,a.width),(0,a.width))]
im=cv2.imread(D+"view.png")
for a,c in ((old,(0,0,255)),(new,(0,160,0))):
    q=[]
    for p in cor(a):
        x=(Ti@[p[0],p[1],30,1])[:3]; x=K@x; q.append(x[:2]/x[2])
    cv2.polylines(im,[np.round(q).astype(int)],True,c,2)
cv2.imwrite(D+"bed_compare_photo.png",im)
raw=np.load(O+"before/raw.npz")["points"].astype(float); T=np.array(info["T_base_cloud"])
def shift(a):
    l=a.to_local(h.transform(raw,T)); w=h.build(l+[30,30,0],a.length+60,a.width+60,margin=0,cell=1.0,z_max=45.); return l,w,h.bed_shift(w,30,a.length,a.width)
fig,ax=plt.subplots(2,1,figsize=(11,8),layout="constrained")
for x,a,t in ((ax[0],old,"saved bed_lower.json"),(ax[1],new,"new bed_found.json")):
    l,w,s=shift(a); print(t,"wall shift mm (u, near v, far v)",s.round(2)); im=x.imshow(w.z.T,origin="lower",extent=(-30,a.length+30,-30,a.width+30),vmin=15,vmax=35); x.add_patch(plt.Rectangle((0,0),a.length,a.width,fill=False,ec="red",lw=1.5)); x.set_title(f"{t}: wall shift {s.round(1).tolist()} mm"); fig.colorbar(im,ax=x,label="mm")
fig.savefig(D+"bed_compare_map.png",dpi=120)
hm=h.build(l,new.length,new.width,z_max=45.); from paving_flatten import sand_sim as sim
g=h.plan_grid(hm,sim.SHAPE,sim.CELL); print("gravel mean",g.mean().round(2),"block-width (mean,max) deviation mm",[round(float(v),2) for v in planner.score(g)[:2]],"cell range 1-99%",np.percentile(g,[1,99]).round(1))
e=g-g.mean(); print("mean by length sixths",[round(float(p.mean()),1) for p in np.array_split(e,6,0)])
