"""네 번의 쓸기를 같은 방법으로 비교한다. 입력: 각 폴더의 result.json, result.npz, robot.csv. 로봇은 쓰지 않는다."""
import csv,json,sys,os,numpy as np
from scipy.ndimage import binary_dilation
root=sys.argv[1]; out=[]
u,v=np.meshgrid((np.arange(152)+.5)*2,(np.arange(40)+.5)*2,indexing="ij")
for name in ("1_length","2_diagonal","3_diagonal_retest","4_width"):
    O=f"{root}/{name}"; r=json.load(open(O+"/result.json")); d=np.load(O+"/result.npz"); b,a,e,f=(d[k] for k in ("before","after","expect","fitted")); act=r["act"]
    ch=binary_dilation((abs(e-b)>.3)|(abs(f-b)>.3)|(abs(a-b)>1.2),iterations=2); off=float(np.median((a-b)[~ch])); w=binary_dilation(ch,iterations=2)
    m=np.array([act[2]-act[0],act[3]-act[1]]); m/=np.hypot(*m); y=np.radians(act[4]); n=np.array([np.cos(y),-np.sin(y)]); n*=np.sign(n@m); s=np.array([-n[1],n[0]])      # n: 날에 수직인 앞쪽, s: 앞을 볼 때 왼쪽
    p=(u-act[2])*n[0]+(v-act[3])*n[1]; q=(u-act[2])*s[0]+(v-act[3])*s[1]; ahead=w&(p>2.5)&(abs(q)<45); left=w&(q>38); right=w&(q<-38)
    vol=lambda z,k:float(((z-b)[k]).sum()*.004); real=a-off
    def reach(z):                                                            # 날 끝선 앞에 새로 쌓인 자갈의 평균 거리
        g=np.clip((z-b)[ahead]-.5,0,None); return float((g*p[ahead]).sum()/g.sum()) if g.sum()>5 else None
    F=list(csv.DictReader(open(O+"/robot.csv"))); st=[x["stage"] for x in F]; G=np.array([[float(x[f"force{i}"]) for i in (1,2,3)] for x in F]); P=np.array([[float(x[f"pose{i}"]) for i in (1,2,3)] for x in F]); k=[i for i in range(len(F)) if st[i]=="쓸기"]; zmin=P[k,2].min(); low=[i for i in k if P[i,2]<zmin+1.5]
    sw=low[0]; ref=G[max(sw-15,0):max(sw-10,1)].mean(0)
    out.append(dict(name=name,dig=round(r["dig"],1),error_expected=round(r["error_expected"],2),error_fitted=round(r["error_fitted"],2),error_unchanged=round(r["error_unchanged"],2),volume_change_mL=round(r["volume_change_mL"],1),force_change_max_N=round(float(np.linalg.norm(G[low]-ref,axis=1).max()),1),height_offset_untouched_mm=round(off,2),
        ahead_mL={"real":round(vol(real,ahead),1),"fitted":round(vol(f,ahead),1),"expected":round(vol(e,ahead),1)},ahead_distance_mm={"real":reach(real),"fitted":reach(f)},left_mL={"real":round(vol(real,left),1),"fitted":round(vol(f,left),1)},right_mL={"real":round(vol(real,right),1),"fitted":round(vol(f,right),1)},left_is=f"u {s[0]:+.2f} v {s[1]:+.2f}",passed=bool(r["error_fitted"]<2.07 and r["error_fitted"]<r["error_unchanged"]),flat=[np.round(r["flat_before"],2).tolist(),np.round(r["flat_after"],2).tolist()]))
    for c in ("real","fitted"):
        t=out[-1]["ahead_distance_mm"]; t[c]=None if t[c] is None else round(t[c],1)
json.dump(out,open(root+"/compare.json","w"),ensure_ascii=False,indent=1)
for o in out: print(json.dumps(o,ensure_ascii=False))
