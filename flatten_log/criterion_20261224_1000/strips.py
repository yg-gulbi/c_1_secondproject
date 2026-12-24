"""좁은 둔덕을 잡으려면 어떤 네모로 평균 내야 하는지. 실제로 평평한 면은 통과하고, 시뮬레이션에 남은 벽 옆 둔덕은 걸려야 한다."""
import numpy as np, time
from scipy.ndimage import uniform_filter
print('start',time.strftime('%F %T'))
def win(e,a,b):                                              # u 방향 a칸, v 방향 b칸 네모의 평균. 네모가 다 들어가는 곳만
    c=np.cumsum(np.cumsum(np.pad(e,((1,0),(1,0))),0),1); return (c[a:,b:]-c[:-a,b:]-c[a:,:-b]+c[:-a,:-b])/(a*b)
Z=np.load('../live_height_20261223_204703/bed_map.npz')['z']; S=np.load('final_maps.npz')['z']
real={'robot end':Z[2:15],'far end':Z[131:149]}
print('real untouched gravel, mean height by distance from the long walls (mm from wall: height minus middle)')
for n,a in real.items():
    p=a.mean(0)-a[:,8:-8].mean(); print('  ',n,'near side',' '.join('%d:%+.1f'%(2*i+1,p[i]) for i in range(8)),'| far side',' '.join('%d:%+.1f'%(2*i+1,p[-1-i]) for i in range(8)))
print('window (u x v mm): largest rise and drop. real = 6 mm away from the walls; sim = 20 finished terrains, block area only (2 mm off the walls)')
for a,b in ((12,12),(12,2),(12,3),(12,5),(2,12),(3,12),(5,12),(5,5),(6,6),(8,8)):
    r=[]
    for q in real.values():
        q=q[:,3:-3]; e=q-q.mean()
        if q.shape[0]>=a: w=win(e,a,b); r.append('%+.2f/%+.2f'%(w.max(),w.min()))
        else: r.append('-')
    E=S[:,1:-1,1:-1]; E=E-E.mean((1,2),keepdims=True); m=np.array([(win(e,a,b).max(),win(e,a,b).min()) for e in E]); ok=(m[:,0]<=1)&(m[:,1]>=-1)
    print(f'  {a*2:2d} x {b*2:2d}: real {r[0]:>12s} {r[1]:>12s} | sim highest median {np.median(m[:,0]):+.2f} worst {m[:,0].max():+.2f}, lowest worst {m[:,1].min():+.2f}, within 1 mm {ok.sum()}/20')
print('end',time.strftime('%F %T'))
