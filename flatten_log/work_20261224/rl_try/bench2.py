import time,sys,os,torch,numpy as np
from paving_flatten import ppo,learn
L=os.environ['LOG']; B=int(sys.argv[1]); left=learn.left(L+'/left/net.pt','cuda'); pool=np.stack([ppo.ground(1_000_300+i) for i in range(48)])
net=ppo.Policy().cuda(); net.load_state_dict(torch.load(L+'/imitate/imitate.pt',weights_only=True)); env=ppo.Env(pool,B,left,'cuda')
ts=[]; t0=time.time()
with torch.no_grad():
    while time.time()-t0<55:
        t=time.time(); r,done,flat=env.step(net(*env.view())[0]); env.new(done.nonzero()[:,0]); torch.cuda.synchronize(); ts.append(time.time()-t)
m=np.mean(ts[2:]); print('steps',np.round(ts,1).tolist()); print(f"beds {B}: {m:.2f} s/step, {B/m:.0f}/s, 2M {2e6*m/B/3600:.1f} h, mem {torch.cuda.max_memory_reserved()/2**30:.2f} GB")
