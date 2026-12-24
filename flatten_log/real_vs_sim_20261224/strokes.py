"""실기 쓸기 15번: 예상과 실제의 차이가 어디에 생겼나."""
import json, numpy as np
from scipy.ndimage import uniform_filter1d
from paving_flatten import planner, sand_sim as sim
R='/home/ms-01/c1_logs/flatten/20261224_211407_312691/'
U=(np.arange(152)+.5)*2
def peak(z):
    e=z[1:-1,1:-1]; e=e-e.mean(); b=uniform_filter1d(uniform_filter1d(e,12,axis=-1),12,axis=-2)[6:-5,6:-5]
    i=np.unravel_index(np.abs(b).argmax(),b.shape); return b[i],(i[0]+7)*2,(i[1]+7)*2
print('쓸기 시작→끝 | 최대 차이 전/예상/실제 | 실제로 가장 튀는 곳(부호, 길이, 끝에서 앞으로 mm) | 쓸린 면 실제-예상 평균,sd | 끝 앞 0~50mm 부피변화 실제/예상 mL, 무게중심 실제/예상 mm | 총량변화')
for n in range(1,16):
    m=np.load(R+f'result_{n}.npz'); a=np.array(json.load(open(R+f'result_{n}.json'))['act']); b,f,x=m['before'],m['after'],m['expect']
    s=np.sign(a[2]-a[0]); w=[planner.score(k)[1] for k in (b,x,f)]; pk=peak(f)
    along=(U-a[2])*s; cut=(along<-15)&(along>-abs(a[2]-a[0])+15); d=(f-x)[cut][:,5:-5]
    fr=(along>-6)&(along<50); g=lambda q:np.maximum(q-b,0)[fr].sum(1); gr,gx=g(f),g(x)
    print(f"{n:2d} {a[0]:4.0f}→{a[2]:4.0f} | {w[0]:.2f}/{w[1]:.2f}/{w[2]:.2f} | {pk[0]:+.2f} u={pk[1]:.0f} 앞 {(pk[1]-a[2])*s:+.0f} | {d.mean():+.2f},{d.std():.2f} | {(f-b)[fr].sum()*.004:+.1f}/{(x-b)[fr].sum()*.004:+.1f}, {(gr*along[fr]).sum()/max(gr.sum(),1e-9):.0f}/{(gx*along[fr]).sum()/max(gx.sum(),1e-9):.0f} | {(f-b).sum()*.004:+.1f}")
