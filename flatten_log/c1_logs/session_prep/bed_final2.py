import os,json,glob,numpy as np,cv2
from paving_flatten import site,height_map as h
S=os.path.expanduser("~/c1_logs/session_prep/"); W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/"); base=site.load(W+"site.json","lower")
P=[]
for d in sorted(glob.glob(os.path.expanduser("~/c1_logs/one_stroke/*/before")))[-3:]:
    i=json.load(open(d+"/result.json")); assert "공장" in i["T_color_cloud_from"]; P.append(h.transform(np.load(d+"/raw.npz")["points"].astype(float),np.array(i["T_base_cloud"])))
def sh(b,p): a=site.register(base,b); w=h.build(a.to_local(p)+[30,30,0],a.length+60,a.width+60,margin=0,cell=1.,z_max=45.); return a,h.bed_shift(w,30,a.length,a.width)
photo=json.load(open(S+"layout_now/bed_photo.json")); b=photo; A=np.concatenate(P); best=None
for k in range(6):
    a,s=sh(b,A); 
    if best is None or abs(s).max()<best[0]: best=(abs(s).max(),b,a,s)
    c=a.to_base([[a.length/2+s[0],a.width/2+s[1:].mean()]])[0]; b={"x0":c[0]-a.length/2,"x1":c[0]+a.length/2,"y0":c[1]-a.width/2,"y1":c[1]+a.width/2,"yaw":a.yaw+.7*float(np.degrees((s[2]-s[1])/(a.length/2-10)))}
dep=best[1]; print("height-map bed center",np.round(best[2].center,2),"yaw",round(best[2].yaw,2),"residual",best[3].round(2))
mid={k:(photo[k]+dep[k])/2 for k in photo}; json.dump(mid,open(S+"bed_final2.json","w"),indent=1)
K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); D=S+"layout_after_diagonal/"; F=h.posx_to_matrix(json.load(open(D+"live.json"))["flange"][:6]); G=np.eye(4); G[2,3]=228; Ti=np.linalg.inv(F@G@np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy"))); im=cv2.imread(D+"color.png"); big=cv2.resize(im,None,fx=4,fy=4,interpolation=cv2.INTER_CUBIC); pa=site.register(base,photo)
for n,q,c in (("photo",photo,(0,170,0)),("height",dep,(255,0,255)),("middle",mid,(255,0,0))):
    a=site.register(base,q); C=a.to_base([[0,0],[a.length,0],[a.length,a.width],[0,a.width]]); print(n,"center",np.round(a.center,2),"yaw",round(a.yaw,2),"shift per capture",[sh(q,p)[1].round(2).tolist() for p in P],"corner distance from photo mm",np.linalg.norm(C-pa.to_base([[0,0],[a.length,0],[a.length,a.width],[0,a.width]]),axis=1).round(2))
    x=[K@(Ti@[*p,30.3,1])[:3] for p in C]; cv2.polylines(big,[np.array([(y[:2]/y[2]+.5)*4 for y in x]).round().astype(int)],True,c,2)
cr=lambda x,y:big[y*4:(y+45)*4,x*4:(x+170)*4]; cv2.imwrite(S+"bed_final2.png",np.vstack([np.hstack([cr(330,270),cr(810,250)]),np.hstack([cr(330,420),cr(810,410)])]))
