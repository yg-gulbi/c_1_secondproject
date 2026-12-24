"""one_stroke 가 찍은 지도에서 PPO 정책으로 쓸기 하나를 고른다. 로봇은 움직이지 않는다.
사용: ppo_pick [지금까지 쓴 횟수] [one_stroke 폴더]   폴더를 안 주면 가장 최근 것
one_stroke 의 한도(벽 간격 5 mm, 날끝 17 mm, 15 mL)를 지키는 쓸기 중에서 정책이 가장 그럴듯하게 보는 것을 고른다."""
import glob,os,sys,time
import numpy as np,torch
from paving_flatten import planner,ppo,sand_sim as sim,sand_torch as st
from paving_flatten.evaluate import WALLS
torch.set_num_threads(2); torch.manual_seed(0)
O=os.path.dirname(os.path.abspath(__file__)); CLEAR=5.0
n=int(sys.argv[1]) if len(sys.argv)>1 else 0
d=sys.argv[2] if len(sys.argv)>2 else sorted(glob.glob(os.path.expanduser('~/c1_logs/one_stroke/*/plan.npz')))[-1]
d=d if d.endswith('.npz') else os.path.join(d,'plan.npz'); z0=np.load(d)['before'].astype(float)
age=(time.time()-os.path.getmtime(d))/60; print(f'지도 {d} ({age:.0f}분 전)')
w0=planner.score(z0)[1]; print(f'지금 최대 차이 {w0:.2f} mm (합격 1.00 이하)')
if planner.flat(z0,planner.STOP): print('평평함. 더 쓸 필요 없음'); sys.exit()
p=sim.Params(clear=CLEAR); net=ppo.Policy(); net.load_state_dict(torch.load(O+'/ppo_best.pt',map_location='cpu',weights_only=True))
N=4096; z=torch.from_numpy(z0).float()[None].expand(N,-1,-1); m=z0.mean()
with torch.no_grad():
    x,k=z-m,torch.full((N,),float(n)); code,logp,*_=net(x,k)
    best=net(x[:1],k[:1],greedy=True)[0]; h=torch.full((N,),m+p.dig,dtype=torch.float32); raw=ppo.decode(code,h).double().numpy(); g=ppo.decode(best,h[:1]).double().numpy()
def okay(a):
    a=sim.limit(a,p=p); low=a[:,5:7].min(1)-37.5*np.tan(np.radians(abs(a[:,7]))); far=np.hypot(a[:,2]-a[:,0],a[:,3]-a[:,1])
    return a,sim.fits(a,p=p)&(low>=17.05)&(far>=25)&(sim.sweep(z0,a,p)[1]<=14.5)
print('정책의 첫 선택:',np.round(g[0],1).tolist(),'→ 5 mm 규칙',('통과' if okay(g)[1][0] else '걸림'))
a,ok=okay(raw); print(f'정책이 낸 후보 {N}개 중 한도를 지키는 것 {ok.sum()}개')
bed=sim.Bed(z0,WALLS,p); base=bed.amount()[1]; act=None
for i in np.argsort(-logp.numpy()):
    if not ok[i]: continue
    b=bed.push(a[i])
    if b.amount()[1]-base<=.1: act,new=a[i],b; break
if act is None: print('한도 안의 쓸기가 없음. 움직이지 말 것'); sys.exit(1)
print(f'고른 쓸기 {np.round(act,1).tolist()}\n예상 최대 차이 {w0:.2f} -> {planner.score(new.z)[1]:.2f} mm, 미는 양 {sim.sweep(z0,act,p)[1][0]:.1f} mL')
act=[round(float(v),4) for v in act]; open(O+'/act.txt','w').write(str(act)); print(f'저장 {O}/act.txt\nact:="{act}"')
