# 원래 코드와 고친 코드의 결과(같은지)와 시간. 뒤의 인자: 지형 수
import time,sys,importlib.util,torch,numpy as np
sys.path.insert(0,'.')
from paving_flatten import ppo,learn,sand_torch as new,sand_sim as sim
from paving_flatten.evaluate import WALLS
sp=importlib.util.spec_from_file_location('paving_flatten.old','/home/ms-01/c_1_flatten/flatten_rl/ws_cobot2/src/paving_flatten/paving_flatten/sand_torch.py'); old=importlib.util.module_from_spec(sp); sp.loader.exec_module(old)
B,d=int(sys.argv[1]),'cuda'; torch.manual_seed(0); rng=np.random.default_rng(0)
g=np.stack([ppo.ground(1_000_000+i) for i in range(16)]); z=torch.from_numpy(g[rng.integers(0,16,B)]+rng.uniform(19,27,(B,1,1)).astype('f')).to(d)
ps=[sim.Params(**{q:rng.uniform(*v) for q,v in learn.RANGE.items()}) for _ in range(B)]
net=ppo.Policy().to(d); r={}
with torch.no_grad():
    a=ppo.decode(net(z-z.mean((1,2),keepdim=True),torch.zeros(B,device=d))[0],z.mean((1,2))+2.9)
    for n,m in (('new0',new),('new',new),('old',old)):
        beds=m.Beds(z,WALLS,ps); torch.cuda.synchronize(); t=time.time(); y=beds.push(a).map; torch.cuda.synchronize(); r[n]=y; print(f'B={B} {n} push {time.time()-t:.2f} s',flush=True)
print('max diff mm',(r['new']-r['old']).abs().max().item(),'bitwise same',torch.equal(r['new'],r['old']))
