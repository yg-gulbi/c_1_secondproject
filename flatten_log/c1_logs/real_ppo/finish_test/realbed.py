# 실제 쓸기 20번에서 잰 것을 넣은 자갈 (확인용, 패키지의 자갈 계산은 그대로 둔다)
#  1) 날끝보다 이미 낮은 자리는 덜 메워진다  2) 날이 지나간 면은 매끈하지 않고 +-0.65 mm 로 울퉁불퉁하다
import numpy as np, types, inspect
from scipy.ndimage import gaussian_filter
from paving_flatten import sand_sim as sim
LOW,GAP=np.array([-.3,.1,.5,1.1,1.8,3.0]),np.array([0,.27,.37,.40,.60,.9])
real=types.ModuleType('real_sim'); real.__package__='paving_flatten'
src=inspect.getsource(sim)
a="        old = out[b[:m], i, j]\n"; assert src.count(a)==1
src=src.replace(a,a+"        if ORIG is not None: h = h - np.interp(h - (ORIG if ORIG.shape == out.shape[1:] else ORIG.T)[i, j], LOW, GAP)\n")
exec(compile("ORIG=None\n"+src.replace("@dataclass(frozen=True)\nclass Params:","class _Unused:"),'real_sim','exec'),real.__dict__) if False else None
class _M: pass
g=dict(sim.__dict__); g.update(ORIG=None,LOW=LOW,GAP=GAP); body=src[src.index('def relax('):]; exec(compile(body,'real_sim','exec'),g)
Bed0=g['Bed']
class Bed(Bed0):
    rough,rng=0.0,None
    def push(self,act,**k):
        g['ORIG']=self.z.copy(); new=super().push(act,**k); g['ORIG']=None
        if self.rough:
            a=g['limit'](act,self.z.shape,self.p)[0]; U,V=np.meshgrid(*((np.arange(n)+.5)*sim.CELL for n in sim.SHAPE),indexing='ij'); d=a[2:4]-a[:2]; L=max(np.hypot(*d),1); t=((U-a[0])*d[0]+(V-a[1])*d[1])/L**2; y=np.radians(a[4])
            side=np.abs((U-a[0]-t*d[0])*np.sin(y)+(V-a[1]-t*d[1])*np.cos(y)); k=(t>0)&(t<1)&(side<37.5)
            e=gaussian_filter(self.rng.normal(size=sim.SHAPE),2.75); e*=self.rough/e.std(); new.map[new.inside]+=np.where(k,e-e[k].mean() if k.any() else 0,0)
        return new
