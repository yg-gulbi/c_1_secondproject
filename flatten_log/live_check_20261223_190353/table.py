import json,os,sys
D=os.environ['D']; sys.path[:0]=[D+'/ref','ws_cobot2/src/paving_flatten']
import numpy as np, jhk_bed as jb
from paving_flatten import height_map as hm
L=json.load(open(D+'/live.json')); K=np.array(L['info']['k']).reshape(3,3); he=np.load(D+'/ref/handeye.npy'); T=hm.posx_to_matrix(L['posx_before'][:6])@he
z=np.load(D+'/depth.npz')['depth']
def fit(boxes,lab):
    for i,d in enumerate(z):
        m=np.zeros_like(d)
        for u0,u1,v0,v1 in boxes: m[v0:v1,u0:u1]=d[v0:v1,u0:u1]
        q=jb.points_in_base(m,K,T); c0=q.mean(0)
        for _ in range(5):
            A=np.c_[q[:,:2]-c0[:2],np.ones(len(q))]; c=np.linalg.lstsq(A,q[:,2],rcond=None)[0]; e=q[:,2]-A@c; q=q[np.abs(e)<3*max(e.std(),.3)]
        print(lab,i,'가운데',c0.round(0),'Z %.1f X %.2f° Y %.2f° 잔차 %.2f n=%d'%(c[2],*np.degrees(np.arctan(c[:2])),e.std(),len(q)))
fit([(150,1200,95,160),(1120,1270,240,700)],'책상')
fit([(700,1040,480,600),(300,450,520,640)],'도로판')
# 눈으로 읽은 안쪽 모서리 (±3 px), 블록 윗면 높이에서 투영
c=np.array([[332,313],[943,273],[949,425],[340,468]],float)
r=np.c_[(c[:,0]-K[0,2])/K[0,0],(c[:,1]-K[1,2])/K[1,1],np.ones(4)]@T[:3,:3].T
b=T[:3,3]+r*((np.array([35,43,43,36])-T[2,3])/r[:,2])[:,None]
print(b.round(1)); s=lambda i,j:np.linalg.norm(b[i,:2]-b[j,:2]).round(1)
print('길이',s(0,1),s(3,2),'폭',s(0,3),s(1,2),'가운데',b.mean(0).round(1),'기울기',[np.degrees(np.arctan2(*(b[j]-b[i])[[1,0]])).round(2) for i,j in((0,1),(3,2))])
