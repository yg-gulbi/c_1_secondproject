"""길이 24 mm, 폭 6 mm 띠(두 방향)로 평균 낸 높이가 모두 평균에서 1 mm 안이어야 끝나게 하면 되는지. argv: 첫 지형, 개수, 최대 쓸기, 멈추는 값, 이름, 코어"""
import sys, json, time, numpy as np
sys.path.insert(0,'/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from concurrent.futures import ProcessPoolExecutor
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import WALLS, NOISE
A=sys.argv; STOP=float(A[4])
def win(e,a,b):
    c=np.cumsum(np.cumsum(np.pad(e,((1,0),(1,0))),0),1); return (c[a:,b:]-c[:-a,b:]-c[a:,:-b]+c[:-a,:-b])/(a*b)
def strip(z):
    e=z[1:-1,1:-1]; e=e-e.mean(); return max(np.abs(win(e,12,3)).max(),np.abs(win(e,3,12)).max()), np.abs(win(e,12,12)).max(), np.abs(e).mean()
def one(seed):
    planner.flat=lambda z,*a:strip(z)[0]<=STOP
    rng=np.random.default_rng(seed+20000); mean,real=rng.uniform(19,27),sim.Params(dig=rng.uniform(.5,2.5),repose=rng.uniform(26,38))
    z=sim.terrain(np.random.default_rng(seed),mean); bed=sim.Bed(z,WALLS,real); t=time.time()
    acts,bed,_=planner.run(bed,lambda b:b.z+rng.normal(0,NOISE,z.shape),WALLS,np.random.default_rng(seed+10000),max_strokes=int(A[3]))
    s=strip(bed.z); return dict(seed=seed,strokes=len(acts),strip=s[0],block=s[1],mean=s[2],lost=float(bed.amount()[1]),on_wall=float(bed.amount()[0]),sec=time.time()-t)
if __name__=='__main__':
    print('start',time.strftime('%F %T'),A[1:],flush=True); R=[]
    with ProcessPoolExecutor(int(A[6])) as ex:
        for r in ex.map(one,range(int(A[1]),int(A[1])+int(A[2]))): R.append(r); print({k:(round(float(v),2)) for k,v in r.items()},flush=True)
    g=lambda k:np.array([r[k] for r in R]); ok=(g('strip')<=1)&(g('lost')<=.1)
    print(f"{A[5]}: passed {ok.sum()}/{len(R)} strokes median {np.median(g('strokes')):g} max {g('strokes').max()} | worst strip median {np.median(g('strip')):.2f} max {g('strip').max():.2f} | block median {np.median(g('block')):.2f} | mean {np.median(g('mean')):.2f} | lost max {g('lost').max():.2f}")
    json.dump(R,open(f'sim_strip_{A[5]}.json','w')); print('end',time.strftime('%F %T'))
