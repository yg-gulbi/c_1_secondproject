# 지형 하나를 evaluate 와 같은 조건으로 끝까지 쓸고 쓸 때마다 그린다
import os,sys,time,numpy as np
from concurrent.futures import ProcessPoolExecutor
from paving_flatten import evaluate as ev,planner,sand_sim as sim
S,O=2000,os.path.dirname(os.path.abspath(__file__))
def go(pol):
    t=time.time(); return ev.one(("full",S,(19.,27.),(.5,3.5),(26.,38.),(12.,38.),(0.,3.),(2.,12.),True,None,6,pol)),time.time()-t
if __name__=="__main__":
    with ProcessPoolExecutor(2) as ex: R=list(ex.map(go,[None,O+"/ppo_at50.pt"]))
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    plt.rcParams["font.family"]=["Noto Sans CJK JP","DejaVu Sans"]; plt.rcParams["axes.unicode_minus"]=False
    N=max(len(r[0][1]) for r in R)+1; fig,ax=plt.subplots(N,2,figsize=(13,1.95*N),layout="constrained",squeeze=False)
    for c,(((row,acts,z0,z1),sec),name) in enumerate(zip(R,("지금 방식","PPO (50번 고친 정책)"))):
        real=sim.Params(**{k:row[k] for k in("dig","repose","moving","shift")}); bed=sim.Bed(z0,ev.WALLS,real)
        print(name,'합격' if row['flat'] and row['lost_mL']<=.1 else '불합격','쓸기',row['strokes'],'최대차 %.2f -> %.2f mm'%(row['worst_before'],row['worst_after']),'흘림 %.3f mL'%row['lost_mL'],'%.0f초'%sec)
        W=[planner.score(bed.z)[1]]
        for k in range(N):
            x=ax[k,c]
            if k>len(acts): x.axis('off'); continue
            if k: bed=bed.push(acts[k-1]); W.append(planner.score(bed.z)[1])
            im=x.imshow(bed.z.T-bed.z.mean(),origin="lower",extent=(0,304,0,80),cmap="RdBu_r",vmin=-6,vmax=6)
            if k<len(acts):
                a=acts[k]; x.annotate("",a[2:4],a[:2],arrowprops=dict(arrowstyle="->",lw=2))
            x.set_title((f"{name} · " if not k else "")+(f"{k}번 쓴 뒤" if k else "쓸기 전")+f" · 최대 차이 {W[-1]:.1f} mm",fontsize=10); x.set_xlabel("길이 (mm)",fontsize=8); x.set_ylabel("폭 (mm)",fontsize=8)
        print('  쓸 때마다 최대 차이:',np.round(W,1).tolist(),'재현 차이 %.1e'%np.abs(bed.z-z1).max())
    fig.colorbar(im,ax=ax,label="평균과의 높이 차 (mm), 화살표: 다음 쓸기",shrink=.5); fig.savefig(O+"/result.png",dpi=80)
