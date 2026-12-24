"""12-23 20:47 영상에서 벽 윗면, 도로판의 기울기를 구해, 높이 지도 전체가 한쪽으로 기울어 있는지 본다."""
import os, sys, datetime, warnings; warnings.filterwarnings('ignore')
D='/home/yg-gulbi/cobot2_ws/log/live_height_20261223_204703'; os.environ['D']=D
os.chdir('/home/yg-gulbi/cobot2_ws/C_1_second_project'); sys.path.insert(0,D)
from base import *
import cv2
from scipy.ndimage import uniform_filter
print('start', datetime.datetime.now().isoformat(timespec='seconds'))
Z=B[...,2]; H,W=Z.shape
def poly(p):
    m=np.zeros((H,W),np.uint8); cv2.fillPoly(m,[np.round(np.array(p,float)).astype(int)],1); return m>0
def strip(a,b,half):
    a,b=np.array(a,float),np.array(b,float); d=(b-a)/np.linalg.norm(b-a); n=np.array([-d[1],d[0]])*half; return poly([a-n,b-n,b+n,a+n])
def fit(P):
    A=np.column_stack([P[:,0],P[:,1],np.ones(len(P))]); w=np.ones(len(P))
    for _ in range(8):
        k=np.linalg.lstsq(A*w[:,None],P[:,2]*w,rcond=None)[0]; r=P[:,2]-A@k; s=1.48*np.median(np.abs(r))+1e-6; w=(np.abs(r)<2.5*s).astype(float)
    return k,s
walls={'road side':strip((300,276),(975,240),9),'outer side':strip((368,467),(890,434),9),'robot end':strip((313,285),(322,465),18)}
area={'far end':strip((972,265),(980,300),9)}
pts=[]
for n,m in walls.items():
    P=B[m]; P=P[np.isfinite(P[:,2])]; pts.append(P); k,s=fit(P); print(f'wall {n:10s} height {np.median(P[:,2]):.1f}  slope along x {k[0]*305:+.2f} mm per 305 mm')
for n,m in {'road plate':poly([(330,120),(1000,100),(1000,190),(330,220)]),'desk':poly([(1110,330),(1270,330),(1270,480),(1110,480)])}.items():
    P=B[m]; P=P[np.isfinite(P[:,2])]; k,s=fit(P); print(f'{n:10s} height {np.median(P[:,2]):.1f}  slope along x {k[0]*305:+.2f} mm per 305 mm, along y {k[1]*80:+.2f} mm per 80 mm')
P=np.concatenate(pts); k,s=fit(P); print(f'all walls together: slope along x {k[0]*305:+.2f} mm per 305 mm ({np.degrees(np.arctan(k[0])):+.2f} deg), along y {k[1]*80:+.2f} mm per 80 mm')
d=np.load(D+'/bed_map.npz'); z,c,yaw=d['z'],d['center'],np.radians(float(d['yaw'])); C=2.0
i,j=np.indices(z.shape); du,dv=(i+.5)*C-z.shape[0]*C/2,(j+.5)*C-z.shape[1]*C/2
x=c[0]+du*np.cos(yaw)-dv*np.sin(yaw); y=c[1]+du*np.sin(yaw)+dv*np.cos(yaw)
zc=z-(k[0]*(x-c[0])+k[1]*(y-c[1]))
def patch(a):
    q=np.abs(uniform_filter(a,12)[6:a.shape[0]-5,6:a.shape[1]-5]); return q.mean(),q.max()
for name,q in (('as measured',z),('tilt of the walls removed',zc)):
    L,R=q[2:15,3:-3],q[131:149,3:-3]
    print(f'{name}: untouched gravel robot end {np.median(L):.2f}, far end {np.median(R):.2f}, difference {np.median(R)-np.median(L):+.2f} mm')
    for n,a in (('robot end',L),('far end',R)):
        e=a-a.mean(); m=patch(e) if min(a.shape)>=12 else (np.nan,np.nan)
        print(f'   {n}: 2 mm cells mean {np.abs(e).mean():.2f} max {np.abs(e).max():.2f} over 1 mm {100*(np.abs(e)>1).mean():.0f}% | block width mean {m[0]:.2f} max {m[1]:.2f}')
