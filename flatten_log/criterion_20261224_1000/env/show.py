"""시뮬레이션 환경 확인용 그림: 실제 자갈 지형 → 쓸 때마다 → 끝. 폭 방향 단면. 연습 지형과 실제 지형의 거칠기 비교. 로봇 명령 없음."""
import time, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import NOISE
print('start',time.strftime('%F %T'),sim.Params(),'LIMIT',planner.LIMIT,flush=True)
plt.rcParams.update({'font.family':['Noto Sans CJK JP','DejaVu Sans'],'axes.unicode_minus':False,'font.size':10})
Z=np.load('/home/yg-gulbi/cobot2_ws/log/live_height_20261223_204703/bed_map.npz')['z']; W=[29.9,31.7,30.1,30.4]
rng=np.random.default_rng(500); beds=[]; bed=sim.Bed(Z,W)
def see(b): beds.append(b); return b.z+rng.normal(0,NOISE,Z.shape)
acts,_,fit=planner.run(bed,see,W,np.random.default_rng(0))
for i,b in enumerate(beds): m=planner.score(b.z); print(i,'mean %.2f worst %.2f on wall %.2f lost %.2f'%(m[0],m[1],*b.amount()), '' if i==0 else np.round(acts[i-1],1).tolist(),flush=True)
print('volume change %.6f%%'%(100*abs(sum(beds[-1].map[beds[-1].floor!=sim.OUT])-sum(beds[0].map[beds[0].floor!=sim.OUT]))/Z.sum()))
T=[sim.terrain(np.random.default_rng(s),22.5) for s in range(1000,1100)]
a=np.array([planner.score(t)[:2] for t in T]); r=planner.score(Z)
print('practice terrains before: mean median %.2f max %.2f | worst median %.2f max %.2f | real gravel mean %.2f worst %.2f'%(np.median(a[:,0]),a[:,0].max(),np.median(a[:,1]),a[:,1].max(),r[0],r[1]))
n=len(acts); show=[0,1,n//2,n]; fig=plt.figure(figsize=(12,12.5),layout='constrained'); gs=fig.add_gridspec(6,1,height_ratios=[1,1,1,1,1,1.35])
axs=[]
for k,i in enumerate(show+[None]):
    ax=fig.add_subplot(gs[k]); axs.append(ax); z=beds[i].z if i is not None else T[0]; m=planner.score(z)
    im=ax.imshow(z.T-z.mean(),origin='lower',extent=(0,304,0,80),cmap='RdBu_r',vmin=-10,vmax=10)
    name={0:'쓸기 전 (카메라로 찍은 실제 자갈)'}.get(i,f'쓸기 {i}번 뒤 (계산)') if i is not None else '비교: 연습용 무작위 지형 1000번'
    ax.set_title(f'{name} · 차이 평균 {m[0]:.1f}, 최대 {m[1]:.1f} mm',loc='left'); ax.set_ylabel('폭 (mm)')
    if i is not None and i<n and i in(0,1,n//2):
        c=acts[i]
        for (u,v),s in ((c[:2],'--'),(c[2:4],'-')):
            d=37.5*np.array([np.sin(np.radians(c[4])),np.cos(np.radians(c[4]))]); ax.plot([u-d[0],u+d[0]],[v-d[1],v+d[1]],s,color='black',lw=2)
        ax.annotate('',c[2:4],c[:2],arrowprops=dict(arrowstyle='->',lw=1.5))
axs[-1].set_xlabel('길이 (mm) · 검은 선: 다음 쓸기에서 날의 시작(점선)과 끝(실선)')
fig.colorbar(im,ax=axs,label='평균 높이와의 차이 (mm)',shrink=.6)
ax=fig.add_subplot(gs[5]); u=int(np.unravel_index(np.abs(Z-Z.mean()).argmax(),Z.shape)[0]); q=beds[0].inside[0].start; v=(np.arange(beds[0].map.shape[1])-q+.5)*2; s=slice(1,-1)
ax.fill_between(v[1:q],0,W[2],color='#bbbbbb',step='mid',label='벽'); ax.fill_between(v[-q:-1],0,W[3],color='#bbbbbb',step='mid')
for i,c,l in ((0,'#2a78d6','쓸기 전'),(n,'#eb6834',f'쓸기 {n}번 뒤')): ax.plot(v[s],beds[i].map[q+u][s],color=c,lw=2,label=l)
ax.set(title=f'폭 방향 단면 (길이 {u*2+1} mm)',xlabel='폭 (mm)',ylabel='카메라 높이 (mm)',ylim=(0,45)); ax.legend(ncol=3,loc='upper center')
fig.savefig('/home/yg-gulbi/cobot2_ws/log/criterion_20261224_1000/env/environment.png',dpi=85); print('end',time.strftime('%F %T'))
