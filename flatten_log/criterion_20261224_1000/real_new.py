"""12-23 20:47 의 실제 자갈 지형에서 새 기준으로 몇 번 쓸어야 하는지. gap: 날과 벽 사이 간격(mm). 로봇 명령 없음."""
import sys, time, json, numpy as np
sys.argv=[sys.argv[0],'0','0','20']+sys.argv[1:]
from sim_new import *
from dataclasses import replace
Z=np.load('../live_height_20261223_204703/bed_map.npz')['z']; W=[29.9,31.7,30.1,30.4]
def job(a):
    dig,seed=a; planner.flat=flat; rng=np.random.default_rng(seed+500); t=time.time(); bed=sim.Bed(Z,W,sim.Params(dig=dig))
    acts,bed,fit=planner.run(bed,lambda b:b.z+rng.normal(0,NOISE,Z.shape),W,np.random.default_rng(seed),max_strokes=20)
    m=patch(bed.z); return dict(dig=dig,seed=seed,strokes=len(acts),passed=bool(flat(bed.z) and bed.amount()[1]<=0.1),patch_max=m[0],patch_mean=m[1],lost=float(bed.amount()[1]),seconds=time.time()-t)
if __name__=='__main__':
    print('start',time.strftime('%F %T'),'before: worst patch %.1f, mean patch %.1f mm'%patch(Z)[:2],flush=True)
    R=[]
    with ProcessPoolExecutor(5) as ex:
        for r in ex.map(job,[(d,s) for s in range(5) for d in (.5,1.5,2.5)]): R.append(r); print({k:(round(v,2) if isinstance(v,float) else v) for k,v in r.items()},flush=True)
    for d in (.5,1.5,2.5):
        q=[r for r in R if r['dig']==d]; print(f"digs {d} mm: passed {sum(r['passed'] for r in q)}/5 strokes {sorted(r['strokes'] for r in q)} worst patch {max(r['patch_max'] for r in q):.2f} mean patch {max(r['patch_mean'] for r in q):.2f}")
    json.dump(R,open('real_new.json','w')); print('end',time.strftime('%F %T'))
