import sys,os,json,numpy as np
sys.path[:0]=['.','/tmp/claude-1000/s/869695534381/scratchpad']
from concurrent.futures import ProcessPoolExecutor
import realbed; from paving_flatten import sand_sim as sim; from paving_flatten.evaluate import WALLS
B=os.path.expanduser('~/c1_logs/flatten/20261224_211407_312691/')
def one(i):
    r=np.load(B+f'result_{i}.npz'); b,a=r['before'].astype(float),r['after'].astype(float); act=np.array(json.load(open(B+f'result_{i}.json'))['act']); s=np.sign(act[2]-act[0]); u=(np.arange(sim.SHAPE[0])+.5)*sim.CELL; x=(u-act[2])*s; k=(x>-20)&(x<60); out=[]
    for z in (a,sim.Bed(b,WALLS,sim.Params(clear=2.4,dig=3.2)).push(act).z,sim.Bed(b,WALLS,sim.Params(clear=2.4,dig=3.45)).push(act).z,realbed.Bed(b,WALLS,sim.Params(clear=2.4,dig=3.2)).push(act).z,realbed.Bed(b,WALLS,sim.Params(clear=2.4,dig=3.2,moving=25,shift=0)).push(act).z):
        g=(z-b)[:,8:32].mean(1); out.append((np.where(k,g,-9).max(),np.maximum(z-b,0)[k].sum()*4/1000,np.abs(z-a).mean()))
    return i,out
with ProcessPoolExecutor(8) as ex:
    R=list(ex.map(one,range(1,16)))
print('둔덕 높이 mm / 부피 mL / 지도 차이 mm:  실제 | 지금 계산 3.2 | 지금 계산 3.45 | 덜 메워짐 | 덜 메워짐+가파른 둔덕')
for i,o in R: print(i,' | '.join(f'{h:.1f} {v:.1f} {d:.2f}' for h,v,d in o))
M=np.array([[(h,v,d) for h,v,d in o] for i,o in R if i not in (1,14)]); print('평균',' | '.join(f'{h:.1f} {v:.1f} {d:.2f}' for h,v,d in M.mean(0)))
