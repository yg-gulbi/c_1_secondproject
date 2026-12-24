"""1차 실제 로봇이 쓸고 난 뒤 30점 높이가 새 기준(튀는 곳 1 mm, 평균 0.5 mm)에 얼마나 가까웠는지. 읽기만 한다."""
import sys, time, numpy as np
sys.path.insert(0,'/home/yg-gulbi/cobot2_ws/log/flatten_f3_20261223_205924_residual')
from data import load
print('start',time.strftime('%F %T')); D=[d for d in load() if len(d['x'])>=11]; A=[]
for d in D:
    e=d['after']-d['after'].mean(); x=d['x']; m=np.array([e[np.abs(x-c)<=12].mean() for c in x]); A.append((np.abs(e).mean(),np.abs(e).max(),np.abs(m).mean(),np.abs(m).max()))
    print(f"{d['name']:12s} points {len(x):2d} strokes {len(d['strokes']):2d} | std {e.std():.2f} | points: mean {A[-1][0]:.2f} max {A[-1][1]:.2f} | averaged over 24 mm: mean {A[-1][2]:.2f} max {A[-1][3]:.2f}")
A=np.array(A); print('runs meeting max 1 / mean 0.5: points', int(((A[:,1]<=1)&(A[:,0]<=.5)).sum()), 'averaged over 24 mm', int(((A[:,3]<=1)&(A[:,2]<=.5)).sum()), 'of', len(A)); print('median', np.median(A,0).round(2))
