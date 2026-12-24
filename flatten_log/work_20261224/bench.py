# PPO 한 걸음의 속도와 GPU 메모리 (무작위 신경망, 결과는 버림)
import time, sys, torch, numpy as np
from paving_flatten import ppo, learn
torch.save(learn.Net().state_dict(), '/tmp/claude-1000/s/869695534381/scratchpad/rand.pt')
left=learn.left('/tmp/claude-1000/s/869695534381/scratchpad/rand.pt','cuda'); pool=np.stack([ppo.ground(1_000_000+i) for i in range(16)])
for B in map(int, sys.argv[1:]):
    torch.cuda.reset_peak_memory_stats(); net=ppo.Policy().cuda(); env=ppo.Env(pool,B,left,'cuda'); ts=[]
    with torch.no_grad():
        for k in range(4):
            t=time.time(); env.step(net(*env.view())[0]); torch.cuda.synchronize(); ts.append(time.time()-t)
    m=np.mean(ts[1:]); print(f"beds {B}: {m:.2f} s/step, {B/m:.0f} strokes/s, 2M = {2e6/(B/m)/3600:.1f} h, peak {torch.cuda.max_memory_reserved()/2**30:.2f} GB",flush=True)
