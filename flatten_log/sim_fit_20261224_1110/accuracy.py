"""시뮬레이션이 실제 쓸기를 얼마나 맞히는가. 쓸린 곳 둘레만. 고친 값은 그 쓸기를 빼고 맞춘 것(fit2.log). now=지금 값."""
import sys; sys.argv=['x']; import numpy as np; from fit2 import *; from scipy.ndimage import uniform_filter
F=[(3,16,3.2),(3,16,3.0),(3,12,3.0),(2,16,2.6)]
def go(k,sh,rep,dig):
    b,a,act,m,_=DATA[k]; act=act.copy(); y=np.radians(act[4]); n=np.array([np.cos(y),-np.sin(y)]); n*=np.sign(n@(act[2:4]-act[:2])); act[:2]+=sh*n; act[2:4]+=sh*n
    return sim.Bed(b,W,sim.Params(clear=0,repose=rep,dig=dig)).push(act).z
print('per stroke: cells within 1 mm | block-width(24 mm) error mean / max | share of the real change explained')
for k in range(4):
    b,a,act,m,_=DATA[k]; f=lambda x:uniform_filter(x,12)[6:-5,6:-5]; mm=m[6:-5,6:-5]
    for name,z in(('unchanged',b),('now',go(k,0,32,1.5)),('fixed',go(k,*F[k]))):
        e=z-a; g=np.abs(f(e))[mm]; print(N[k],name.ljust(9),'%3.0f%% | %.2f / %.2f | %3.0f%%'%(100*(np.abs(e)[m]<=1).mean(),g.mean(),g.max(),100*(1-(e[m]**2).sum()/((b-a)[m]**2).sum())),'| map error total %.2f'%np.sqrt((e**2).mean()))
