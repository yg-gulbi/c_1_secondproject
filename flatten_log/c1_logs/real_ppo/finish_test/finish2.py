# 마무리 쓸기 고르기 2: 쓸고 난 뒤 "합격 못 하는 자리"가 몇 군데 남을지의 기댓값이 가장 작은 쓸기
import numpy as np
from scipy.ndimage import uniform_filter1d
from scipy.special import ndtr
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import WALLS
TOL,SIG,CAM,AREA=0.9,0.40,0.10,60.0       # 합격 한도보다 조금 작게, 날이 지나간 24 mm 평균의 흔들림, 사진의 흔들림, 한 군데로 치는 넓이(칸)
def blocks(e): return uniform_filter1d(uniform_filter1d(e,12,axis=-1),12,axis=-2)[...,6:-5,6:-5]
def bad(z,z0):
    e=z[...,1:-1,1:-1]; e=e-e.mean((-2,-1),keepdims=True); B=blocks(e); k=blocks((np.abs(z-z0)>.05)[...,1:-1,1:-1].astype(float)); s=np.sqrt(CAM**2+SIG**2*np.clip(k,0,1))
    P=ndtr((-TOL-B)/s)+ndtr((B-TOL)/s); over=np.maximum(np.abs(B)-TOL,0)
    return (P.sum((-2,-1))+1.0*over.sum((-2,-1)))/AREA
def cands(rng,z,p,n,yaw):
    H=z.mean()+p.dig; a=np.zeros((n,8)); L=sim.SHAPE[0]*sim.CELL
    a[:,0]=rng.uniform(0,L,n); far=np.where(rng.random(n)<.5,rng.uniform(20,120,n),rng.uniform(60,300,n)); a[:,2]=a[:,0]+far*rng.choice([-1,1],n); a[:,1]=a[:,3]=40; a[:,4]=rng.uniform(-yaw,yaw,n)
    a[:,5]=H+rng.uniform(-.6,1.6,n); a[:,6]=a[:,5]+rng.uniform(-1.0,2.0,n)*(rng.random(n)<.6); a[:,7]=rng.uniform(-1.2,1.2,n)*(rng.random(n)<.5)
    a=sim.limit(a,p=p); return a[np.abs(a[:,2]-a[:,0])>15]
def jitter(rng,best,n,yaw,p):
    e=rng.normal(size=(len(best),n,8))*np.array([12,0,12,0,6,.25,.3,.3]); a=(np.array(best)[:,None]+e).reshape(-1,8); a[:,4]=np.clip(a[:,4],-yaw,yaw); a=sim.limit(a,p=p); return a[np.abs(a[:,2]-a[:,0])>15]
def finish(z,p,rng,yaw=20,n=300,push_max=10.0):
    bed=sim.Bed(z,WALLS,p); had=sum(bed.amount())
    def quick(a):
        out,peak=sim.sweep(z,a,p); return np.where((peak<=push_max)&(peak>.15),bad(out,z)+.02*peak,np.inf)
    a=cands(rng,z,p,n,yaw); c=quick(a)
    for _ in range(2):
        b=jitter(rng,a[np.argsort(c)[:8]],18,yaw,p); a,c=np.concatenate([a,b]),np.concatenate([c,quick(b)])
    R=[]
    for i in np.argsort(c)[:14]:
        if not np.isfinite(c[i]): break
        new=bed.push(a[i]); spill=sum(new.amount())-had; R.append((float(bad(new.z,z))+5*max(spill-.02,0),i))
    v,i=min(R); return a[i],v,float(bad(z,z))
