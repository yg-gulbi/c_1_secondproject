"""블록 폭 기준(최대 1 mm)으로 끝난 뒤 길이 방향으로 곧게 몇 번 더 쓸면 벽 옆 좁은 둔덕이 없어지는지. argv: 첫 지형, 개수, 코어, 벽과 날의 간격"""
import sys, time, json, numpy as np
B=sys.argv; sys.argv=['x','0','0','15','0.95','x','1']
from sim_strip import *
from scipy.ndimage import uniform_filter1d
CLEAR=float(B[4])
def block(z):
    e=z[1:-1,1:-1]; e=e-e.mean(); return np.abs(win(e,12,12)).max()
def fcost(z):                                        # 띠로 평균 낸 높이의 튀는 정도. 큰 것에 무게를 준다
    e=z[...,1:-1,1:-1]; e=e-e.mean((-2,-1),keepdims=True); c=0
    for a,b in ((12,3),(3,12)): s=uniform_filter1d(uniform_filter1d(e,a,axis=-2),b,axis=-1)[...,a//2:e.shape[-2]-(a-1)//2,b//2:e.shape[-1]-(b-1)//2]; c=c+(np.abs(s)**8).mean((-2,-1))**.125
    return c
def one(seed):
    planner.flat=lambda z,*a:block(z)<=.95
    rng=np.random.default_rng(seed+20000); mean,real=rng.uniform(19,27),sim.Params(dig=rng.uniform(.5,2.5),repose=rng.uniform(26,38),clear=CLEAR)
    z=sim.terrain(np.random.default_rng(seed),mean); bed=sim.Bed(z,WALLS,real); see=lambda b:b.z+rng.normal(0,NOISE,z.shape)
    acts,bed,dig=planner.run(bed,see,WALLS,np.random.default_rng(seed+10000),max_strokes=15)
    out=[(len(acts),block(bed.z),strip(bed.z)[0])]; p=sim.Params(dig=dig,clear=CLEAR); r=np.random.default_rng(seed)
    for k in range(4):
        m=see(bed); a=np.zeros((400,8)); a[:,0]=r.uniform(-.1,1.1,400)*304; a[:,2]=r.uniform(-.1,1.1,400)*304; a[:,1]=a[:,3]=r.choice([0,40,80],400); a[:,5:7]=m.mean()+dig+r.uniform(-.6,1.2,(400,1)); a[:,6]+=r.uniform(-.8,.8,400)*(r.random(400)<.5); a=sim.limit(a,p=p)
        q,peak=sim.sweep(m,a,p); c=np.where(peak<=15,fcost(q),np.inf); best=np.argsort(c)[:8]; me=sim.Bed(m,WALLS,p); n=[me.push(a[i]) for i in best]; j=int(np.argmin([fcost(x.z)+10*x.amount()[1] for x in n]))
        if fcost(n[j].z)>=fcost(m): break
        bed=bed.push(a[best[j]]); out.append((len(acts)+k+1,block(bed.z),strip(bed.z)[0]))
    return seed,out,float(bed.amount()[1])
if __name__=='__main__':
    print('start',time.strftime('%F %T'),B[1:],flush=True); R=[]
    with ProcessPoolExecutor(int(B[3])) as ex:
        for r in ex.map(one,range(int(B[1]),int(B[1])+int(B[2]))): R.append(r); print(r[0],' '.join('%d:%.2f/%.2f'%x for x in r[1]),'lost %.2f'%r[2],flush=True)
    for k in range(5):
        q=[r[1][min(k,len(r[1])-1)] for r in R]; print(f'after {k} finishing strokes: total median {np.median([x[0] for x in q]):g} | block width within 1 mm {sum(x[1]<=1 for x in q)}/{len(R)} | worst strip median {np.median([x[2] for x in q]):.2f} max {max(x[2] for x in q):.2f}, within 1 mm {sum(x[2]<=1 for x in q)}, within 1.5 mm {sum(x[2]<=1.5 for x in q)}')
    print('end',time.strftime('%F %T'))
