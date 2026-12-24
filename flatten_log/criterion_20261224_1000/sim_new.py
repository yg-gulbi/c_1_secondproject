"""새 기준(블록 폭 24 mm 로 평균 낸 높이가 평균에서 최대 1 mm, 평균 0.5 mm 안)으로 멈추게 하면 몇 개가 합격하고 몇 번 쓰는지.
저장소 코드는 그대로 두고 이 파일 안에서만 합격 함수를 바꾼다. 지형과 자갈 성질은 F4-5 와 같은 것."""
import sys, csv, json, time, datetime, numpy as np
sys.path.insert(0,'/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from concurrent.futures import ProcessPoolExecutor
from scipy.ndimage import uniform_filter1d
from paving_flatten import planner, sand_sim as sim
from paving_flatten.evaluate import WALLS, NOISE
TOP, AVG = 1.0, 0.5
def patch(z):
    e=z[...,1:-1,1:-1]; e=e-e.mean((-2,-1),keepdims=True)
    b=np.abs(uniform_filter1d(uniform_filter1d(e,12,axis=-1),12,axis=-2)[...,6:-5,6:-5])
    return float(b.max()), float(b.mean()), float(np.abs(e).max()), float(np.abs(e).mean()), float((np.abs(e)<=1).mean())
def flat(z, *a, **k):
    m=patch(z); return m[0]<=TOP and m[1]<=AVG
def one(seed):
    planner.flat=flat
    rng=np.random.default_rng(seed+20000); mean,real=rng.uniform(19,27),sim.Params(dig=rng.uniform(.5,2.5),repose=rng.uniform(26,38))
    z=sim.terrain(np.random.default_rng(seed),mean); bed=sim.Bed(z,WALLS,real); t=time.perf_counter()
    acts,bed,dig=planner.run(bed,lambda b:b.z+rng.normal(0,NOISE,z.shape),WALLS,np.random.default_rng(seed+10000),max_strokes=int(sys.argv[3]))
    m=patch(bed.z); return dict(seed=seed,strokes=len(acts),passed=flat(bed.z) and bed.amount()[1]<=0.1,patch_max=m[0],patch_mean=m[1],cell_max=m[2],cell_mean=m[3],cell_in1=m[4],lost=bed.amount()[1],seconds=time.perf_counter()-t)
if __name__=='__main__':
    first,n=int(sys.argv[1]),int(sys.argv[2]); old={int(r['seed']):r for r in csv.DictReader(open('../flatten_f4_20261223_213818_gripper/f4_5/result.csv'))}
    print('start',datetime.datetime.now().isoformat(timespec='seconds'),'top',TOP,'avg',AVG,'terrains',first,n,'max strokes',sys.argv[3],flush=True)
    with ProcessPoolExecutor(10) as ex: rows=[]; [ (rows.append(r),print({k:(round(v,2) if isinstance(v,float) else v) for k,v in r.items()},'| old strokes',old[r['seed']]['strokes'],flush=True)) for r in ex.map(one,range(first,first+n)) ]
    med=lambda k:float(np.median([r[k] for r in rows]))
    print('passed',sum(r['passed'] for r in rows),'of',n,'| strokes median',med('strokes'),'max',max(r['strokes'] for r in rows),'| old median',float(np.median([float(old[r['seed']]['strokes']) for r in rows])),'| patch max',round(med('patch_max'),2),'patch mean',round(med('patch_mean'),2),'| cell max',round(med('cell_max'),2),'cell mean',round(med('cell_mean'),2),'cells within 1 mm',round(med('cell_in1'),3))
    json.dump(rows,open(f'sim_new_{first}.json','w'),default=float); print('end',datetime.datetime.now().isoformat(timespec='seconds'))
