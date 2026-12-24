# 쓸기 계산의 부분별 시간. 실제 지형과 실제로 나올 만한 쓸기로 잰다
import time,sys,torch,numpy as np
from paving_flatten import ppo,learn,planner,sand_torch as st,sand_sim as sim
from paving_flatten.evaluate import WALLS
B=int(sys.argv[1]); d='cuda'; torch.manual_seed(0); rng=np.random.default_rng(0)
g=np.stack([ppo.ground(1_000_000+i) for i in range(16)]); z=torch.from_numpy(g[rng.integers(0,16,B)]+rng.uniform(19,27,(B,1,1)).astype('f')).to(d)
beds=st.Beds(z,WALLS,[sim.Params(**{q:rng.uniform(*v) for q,v in learn.RANGE.items()}) for _ in range(B)])
net=ppo.Policy().to(d)
def T(name,f):
    torch.cuda.synchronize(); t=time.time(); r=f(); torch.cuda.synchronize(); print(f"B={B} {name}: {time.time()-t:.2f} s",flush=True); return r
with torch.no_grad():
    code=net(z-z.mean((1,2),keepdim=True),torch.zeros(B,device=d))[0]; a=ppo.decode(code,z.mean((1,2))+2.9)
    T('warm',lambda:st.sweep(z,a,beds.p)); T('sweep',lambda:st.sweep(z,a,beds.p))
    T('relax300',lambda:st.relax(beds.map,beds.p,floor=beds.floor,old=beds.map))
    T('push',lambda:beds.push(a))
    n=[0,0]; o1,o2=st.Beds.push,st.sweep
    def p(s,*x,**k): n[0]+=1; return o1(s,*x,**k)
    st.Beds.push=p; T('safe',lambda:ppo.safe(beds,a)); print('pushes in safe',n[0]); print(f'mem {torch.cuda.max_memory_reserved()/2**30:.2f} GB')
