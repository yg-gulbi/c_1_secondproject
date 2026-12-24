# 쓸기마다 날과 네 벽의 가장 가까운 간격 (mm)
import os,numpy as np
from concurrent.futures import ProcessPoolExecutor
from paving_flatten import evaluate as ev
O=os.path.dirname(os.path.abspath(__file__))
def go(j):
    s,p=j; return ev.one(("full",s,(19.,27.),(.5,3.5),(26.,38.),(12.,38.),(0.,3.),(2.,12.),True,None,6,p))[1]
if __name__=="__main__":
    J=[(s,p) for p in(None,O+"/ppo_now.pt") for s in range(2000,2005)]
    with ProcessPoolExecutor(3) as ex: R=list(ex.map(go,J))
    for name,r in(("지금 방식",R[:5]),("PPO",R[5:])):
        a=np.concatenate(r); y=np.radians(a[:,4]); hu=37.5*abs(np.sin(y))+2.5*abs(np.cos(y)); hv=37.5*abs(np.cos(y))+2.5*abs(np.sin(y))
        U,V=a[:,[0,2]],a[:,[1,3]]; end=np.minimum(U.min(1)-hu,304-U.max(1)-hu); lon=np.minimum(V.min(1)-hv,80-V.max(1)-hv)
        print(name,len(a),'번 | 끝 벽 최소 %.2f, 2 mm 안 %d번'%(end.min(),(end<=2).sum()),'| 긴 벽 최소 %.2f, 중앙 %.2f, 1.1 mm 안 %d번, 2 mm 안 %d번'%(lon.min(),np.median(lon),(lon<=1.1).sum(),(lon<=2).sum()))
