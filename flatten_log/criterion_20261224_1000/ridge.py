"""새 기준으로 끝난 지형에 남은 1 mm 넘는 칸이 어디에 몰려 있는지. 블록 폭 평균이 좁은 둔덕을 숨기는지 본다."""
import sys, time, numpy as np
sys.argv=[sys.argv[0],'0','0','20']
from sim_new import *
def job(seed):
    planner.flat=flat; rng=np.random.default_rng(seed+20000); mean,real=rng.uniform(19,27),sim.Params(dig=rng.uniform(.5,2.5),repose=rng.uniform(26,38))
    z=sim.terrain(np.random.default_rng(seed),mean); bed=sim.Bed(z,WALLS,real)
    acts,bed,_=planner.run(bed,lambda b:b.z+rng.normal(0,NOISE,z.shape),WALLS,np.random.default_rng(seed+10000),max_strokes=20); return bed.z,len(acts)
if __name__=='__main__':
    print('start',time.strftime('%F %T')); 
    with ProcessPoolExecutor(10) as ex: R=list(ex.map(job,range(1000,1020)))
    Z=np.array([r[0] for r in R]); np.savez_compressed('final_maps.npz',z=Z); E=Z-Z[:,1:-1,1:-1].mean((1,2),keepdims=True)
    v=(np.arange(40)+.5)*2; u=(np.arange(152)+.5)*2; dv=np.minimum(v,80-v); du=np.minimum(u,304-u); dist=np.minimum(du[:,None],dv[None])
    for lo,hi in ((0,2),(2,4),(4,6),(6,10),(10,20),(20,41)):
        m=(dist>=lo)&(dist<hi); e=E[:,m]; print(f'{lo:2d}~{hi:2d} mm from a wall: cells over +1 mm {100*(e>1).mean():4.1f}%  over +2 mm {100*(e>2).mean():4.1f}%  under -1 mm {100*(e<-1).mean():4.1f}%  highest {e.max():.1f} lowest {e.min():.1f}')
    # 블록 자리: 폭 75, 가운데. 길이 방향 24 mm 씩 (벽에서 2 mm 띄움)
    s=[]
    for e in E:
        for k in range(12): b=e[1+k*12+(k*0):1+(k+1)*12,1:-1][:, 1:-1]; s.append((b.mean(),np.percentile(b,95),b.max()))
    s=np.array(s); print('under each block (24 x 72 mm): mean height max |%.2f| | 95%% point median %.2f max %.2f | highest cell median %.2f max %.2f'%(np.abs(s[:,0]).max(),np.median(s[:,1]),s[:,1].max(),np.median(s[:,2]),s[:,2].max()))
    print('end',time.strftime('%F %T'))
