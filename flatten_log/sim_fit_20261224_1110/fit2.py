"""실제 쓸기 4번으로 시뮬레이션 값을 맞춘다. 한 번을 빼고 맞춘 값으로 그 한 번을 채점. 로봇 명령 없음.
shift: 자갈이 닿는 면이 날 중심선보다 앞에 있는 양(mm). 보정 없이 쓴 1,2번은 잰 날끝 어긋남 (-1.2,-3.9)을 실제 길에 넣는다."""
import json,itertools,time,numpy as np
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from scipy.ndimage import binary_dilation
from paving_flatten import sand_sim as sim, gripper
from paving_flatten.height_map import posx_to_matrix
D='/home/yg-gulbi/cobot2_ws/log/real_stroke_20261224_104501/'; N=('1_length','2_diagonal','3_diagonal_retest','4_width'); DATA=[]
for i,n in enumerate(N):
    r=json.load(open(D+n+'/result.json')); p=json.load(open(D+n+'/plan.json')); z=np.load(D+n+'/result.npz'); b,a,e=(z[k] for k in('before','after','expect')); act=np.array(r['act'])
    info=json.load(open(D+n+'/before/result.json')); yaw=np.radians(info['yaw']); T=posx_to_matrix(p['gripper_poses'][0]); w=T[:2,:2]@(np.array([-1.2,-3.9]) if i<2 else np.zeros(2)); c,s=np.cos(yaw),np.sin(yaw); d=np.array([c*w[0]+s*w[1],-s*w[0]+c*w[1]])
    act[:2]+=d; act[2:4]+=d; walls=info.get('walls',p.get('walls')); m=binary_dilation((np.abs(e-b)>.5)|(np.abs(a-b)>1.2),iterations=2); m=binary_dilation(m,iterations=2)
    q=binary_dilation(m,iterations=2); a=a-np.median((a-b)[~q]); DATA.append((b,a,act,m,d))
W=[29.9,31.7,30.1,30.4]; DIGS=(1.5,2.4,2.6,2.8,3.0,3.2)
def err(j):
    (shift,repose,slip,spread),k=j; b,a,act,m,_=DATA[k]; act=act.copy(); y=np.radians(act[4]); n=np.array([np.cos(y),-np.sin(y)]); n*=np.sign(n@(act[2:4]-act[:2])); act[:2]+=shift*n; act[2:4]+=shift*n
    p=sim.Params(clear=0,repose=repose,slip=slip,spread=spread); return [float(np.sqrt(((sim.Bed(b,W,replace(p,dig=g)).push(act).z-a)[m]**2).mean())) for g in DIGS]
if __name__=='__main__':
    print('start',time.strftime('%F %T')); print('path moved by held-blade offset (u,v):',[np.round(d[4],1).tolist() for d in DATA],'unchanged rmse',[round(float(np.sqrt(((d[0]-d[1])[d[3]]**2).mean())),2) for d in DATA],flush=True)
    G=list(itertools.product((0,2,3,4),(8,12,16,20,24,32),(.5,),(.2,.8))); J=[(g,k) for g in G for k in range(4)]
    with ProcessPoolExecutor(12) as ex: E=np.array(list(ex.map(err,J,chunksize=4))).reshape(len(G),4,len(DIGS))
    np.savez(__file__[:-3]+'.npz',E=E,G=G); now=G.index((0,32,.5,.8))
    print('now, dig 1.5   :',np.round(E[now,:,0],2)); print('now, common dig:',DIGS[E[now].mean(0).argmin()],np.round(E[now][:,E[now].mean(0).argmin()],2))
    f=E.mean(1); o=np.argsort(f.ravel())[:8]
    for x in o: i,j=np.unravel_index(x,f.shape); print('best',dict(zip(('shift','repose','slip','spread'),G[i])),'dig',DIGS[j],'mean %.3f'%f[i,j],np.round(E[i,:,j],2))
    for k in range(4):
        t=np.delete(E,k,1).mean(1); i,j=np.unravel_index(t.argmin(),t.shape); print('left out',N[k],'chosen',G[i],DIGS[j],'error %.2f (now %.2f)'%(E[i,k,j],E[now,k,0]))
    for v in range(4): print(('shift','repose','slip','spread')[v],{x:round(float(min(f[i].min() for i,g in enumerate(G) if g[v]==x)),3) for x in sorted({g[v] for g in G})})
    print('end',time.strftime('%F %T'))
    Z=np.load('/home/yg-gulbi/cobot2_ws/log/live_height_20261223_204703/bed_map.npz')['z']
    for r in (12,16,20,24,28,32):
        o=[]
        for b,a,act,m,_ in DATA: x=sim.Bed(b,W,sim.Params(repose=r)); y=sim.relax(x.map,x.p,floor=x.floor)[x.inside]; o.append(float(np.abs(y-b)[~m].max()))
        x=sim.Bed(Z,W,sim.Params(repose=r)); y=sim.relax(x.map,x.p,floor=x.floor)[x.inside]; print('repose',r,'untouched gravel slumps by max',np.round(o,1),'mm; 12-23 pile max %.1f mm'%np.abs(y-Z).max())
