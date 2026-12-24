import time,os,torch,numpy as np,cProfile,pstats
from paving_flatten import ppo,learn,sand_torch as st
L=os.environ['LOG']; B=1024; left=learn.left(L+'/left/net.pt','cuda'); pool=np.stack([ppo.ground(1_000_300+i) for i in range(16)])
net=ppo.Policy().cuda(); net.load_state_dict(torch.load(L+'/imitate/imitate.pt',weights_only=True)); env=ppo.Env(pool,B,left,'cuda'); o=st.Beds.push; oa=st.relax; R=[]
def push(s,a,**k):
    torch.cuda.synchronize(); t=time.time(); q=o(s,a,**k); torch.cuda.synchronize(); print(f'  push B={len(a)} {time.time()-t:.2f} s',flush=True); return q
st.Beds.push=push
with torch.no_grad():
    for k in range(4):
        t=time.time(); print('step',flush=True); env.step(net(*env.view())[0]); print(f'total {time.time()-t:.1f}',flush=True)

from torch._dynamo.utils import counters; print(dict(counters['stats']), {k:v for k,v in counters['recompile_limit'].items()})
