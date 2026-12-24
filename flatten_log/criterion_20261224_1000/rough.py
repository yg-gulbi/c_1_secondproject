"""실제 자갈(12-23 20:47)에서 블록을 뺀 뒤 손대지 않은 평평한 면의 거칠기. 기준 '튀는 곳 1 mm, 평균 0.5 mm' 가 가능한 값인지 본다."""
import numpy as np, datetime
from scipy.ndimage import uniform_filter
print('start', datetime.datetime.now().isoformat(timespec='seconds'))
z=np.load('../live_height_20261223_204703/bed_map.npz')['z']; C=2.0
print('row means every 10 mm:', ' '.join('%.0f:%.1f'%(i*C,z[i:i+5,3:-3].mean()) for i in range(0,150,5)))
def plane(a):
    i,j=np.indices(a.shape); A=np.column_stack([i.ravel(),j.ravel(),np.ones(a.size)]); k,*_=np.linalg.lstsq(A,a.ravel(),rcond=None); return a-(A@k).reshape(a.shape)
def show(name,a):
    print(f'{name}: {a.shape[0]*C:.0f}x{a.shape[1]*C:.0f} mm')
    for n,r in (('as is (own mean)',a-a.mean()),('slope removed',plane(a))):
        out=[]
        for w in (1,3,5,8,12):                               # 2, 6, 10, 16, 24 mm 네모로 평균 낸 높이
            if min(r.shape)<w: continue
            q=uniform_filter(r,w)[w//2:r.shape[0]-(w-1)//2 or None, w//2:r.shape[1]-(w-1)//2 or None] if w>1 else r
            q=np.abs(q); out.append(f'{w*2} mm: mean {q.mean():.2f} p95 {np.percentile(q,95):.2f} max {q.max():.2f} over1 {100*(q>1).mean():.0f}%')
        print('  ',n,'|',' | '.join(out))
show('robot side, blocks removed', z[2:19,3:-3])
show('far side, blocks removed', z[131:150,3:-3])
