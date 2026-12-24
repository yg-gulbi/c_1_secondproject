import json,os,sys
D=os.environ['D']; sys.path[:0]=[D+'/ref','ws_cobot2/src/paving_flatten']
import numpy as np, jhk_bed as jb
from paving_flatten import height_map as hm
L=json.load(open(D+'/live.json')); K=np.array(L['info']['k']).reshape(3,3); T=hm.posx_to_matrix(L['posx_before'][:6])@np.load(D+'/ref/handeye.npy')
Ps=[jb.points_in_base(d,K,T) for d in np.load(D+'/depth.npz')['depth']]
def fit(p,r,lab):
    q=p[(p[:,0]>r[0])&(p[:,0]<r[1])&(p[:,1]>r[2])&(p[:,1]<r[3])]
    for _ in range(4):
        A=np.c_[q[:,:2]-[507,40],np.ones(len(q))]; c=np.linalg.lstsq(A,q[:,2],rcond=None)[0]; e=q[:,2]-A@c; q=q[np.abs(e)<3*max(e.std(),.3)]
    print(lab,'Z(507,40)=%.2f  X기울기 %.2f deg (300mm당 %.1f mm) Y기울기 %.2f deg 잔차 %.2f'%(c[2],np.degrees(np.arctan(c[0])),c[0]*300,np.degrees(np.arctan(c[1])),e.std()))
for i,p in enumerate(Ps): fit(p,(490,690,-10,90),f'도로 f{i}')
P=np.concatenate(Ps)
for x in range(345,711,15):
    q=P[(abs(P[:,0]-x)<4)]
    print(x,[round(float(np.median(q[abs(q[:,1]-y)<4,2])),1) if (abs(q[:,1]-y)<4).any() else None for y in (30,80,105,125,150,175,198,204)])
