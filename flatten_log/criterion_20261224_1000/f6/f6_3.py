"""F6-3: 2026-12-23 20:47 의 실제 자갈 지형에서 바꾼 코드 그대로(planner.run, planner.flat) 15번. 로봇 명령 없음."""
import json, time, numpy as np
from concurrent.futures import ProcessPoolExecutor
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import NOISE
Z=np.load('/home/yg-gulbi/cobot2_ws/log/live_height_20261223_204703/bed_map.npz')['z']; W=[29.9,31.7,30.1,30.4]
def job(a):
    dig,seed=a; rng=np.random.default_rng(seed+500); bed=sim.Bed(Z,W,sim.Params(dig=dig))
    acts,bed,fit=planner.run(bed,lambda b:b.z+rng.normal(0,NOISE,Z.shape),W,np.random.default_rng(seed)); m=planner.score(bed.z)
    return dict(dig=dig,seed=seed,strokes=len(acts),passed=bool(planner.flat(bed.z) and bed.amount()[1]<=.1),mean=float(m[0]),worst=float(m[1]),fitted=fit,lost=float(bed.amount()[1]))
if __name__=='__main__':
    print('start',time.strftime('%F %T'),planner.__file__,'LIMIT',planner.LIMIT,'STOP',planner.STOP,'| before: mean %.2f worst %.2f'%tuple(map(float,planner.score(Z)[:2])),flush=True)
    with ProcessPoolExecutor(5) as ex: R=[(print({k:(round(v,2) if isinstance(v,float) else v) for k,v in r.items()},flush=True),r)[1] for r in ex.map(job,[(d,s) for s in range(5) for d in (.5,1.5,2.5)])]
    print(f"passed {sum(r['passed'] for r in R)}/15 strokes median {np.median([r['strokes'] for r in R]):g} max {max(r['strokes'] for r in R)} | worst median {np.median([r['worst'] for r in R]):.2f} max {max(r['worst'] for r in R):.2f} | mean max {max(r['mean'] for r in R):.2f}")
    json.dump(R,open('/home/yg-gulbi/cobot2_ws/log/criterion_20261224_1000/f6/f6_3.json','w'),indent=1); print('end',time.strftime('%F %T'))
