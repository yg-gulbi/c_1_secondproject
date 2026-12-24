import json,os,sys
D=os.environ['D']; sys.path[:0]=[D+'/ref','ws_cobot2/src/paving_flatten']
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import jhk_bed as jb
from paving_flatten import height_map as hm, site
L=json.load(open(D+'/live.json')); z=np.load(D+'/depth.npz')['depth']; K=np.array(L['info']['k']).reshape(3,3)
he=np.load(D+'/ref/handeye.npy'); print('handeye\n',he.round(3))
T=hm.posx_to_matrix(L['posx_before'][:6])@he; print('camera BASE',T[:3,3].round(1))
Ps=[jb.points_in_base(d,K,T) for d in z]; P=np.concatenate(Ps)
print('visible BASE x,y,z pct1/99',np.percentile(P,[1,99],axis=0).round(1).tolist())
up=site.load('ws_cobot2/src/paving_flatten/config/site.json')
res={}
for name,pts in [('all',P)]+[(f'f{i}',p) for i,p in enumerate(Ps)]:
    try:
        b=jb.find_bed(pts); res[name]=b
        print(name,{k:round(v,2) for k,v in b.items()},'len',round(b['x1']-b['x0'],1),'wid',round(b['y1']-b['y0'],1))
    except ValueError as e: print(name,'find_bed 실패',e)
def go(a,lab):
    ms=[hm.build(a.to_local(p),a.length,a.width) for p in Ps]; m=hm.build(a.to_local(P),a.length,a.width)
    q=np.nanpercentile(m.z,[0,5,50,95,100]).round(2) if np.isfinite(m.z).any() else None
    print(lab,'valid',m.valid,'known',round(m.known,3),'z min/5/50/95/max',q)
    if q is not None: print('  장간 칸별 표준편차 중앙값',np.nanmedian(np.nanstd([x.z for x in ms],axis=0)).round(3)); print('  profile',[None if v is None else round(v,1) for v in hm.profile(m,a.width)])
    return m
print('registered:'); a=up
if 'all' in res:
    try: a=site.register(up,res['all'])
    except ValueError as e: print('register 중단',e)
m=go(a,'맞춤' if a is not up else '배치값')
if a is not up: go(up,'배치값')
fig,ax=plt.subplots(2,1,figsize=(11,9))
H=jb.height_map(P,(320.,720.,60.,230.)); im=ax[0].imshow(H.T,origin='lower',extent=(320,720,60,230),vmin=0,vmax=40,cmap='viridis'); plt.colorbar(im,ax=ax[0],label='BASE Z (mm)')
for s,c,l in ((up,'white','1st placement'),(a,'red','used')):
    q=s.to_base([(0,0),(s.length,0),(s.length,s.width),(0,s.width),(0,0)]); ax[0].plot(q[:,0],q[:,1],c=c,label=l)
ax[0].legend(); ax[0].set(xlabel='BASE X (mm)',ylabel='BASE Y (mm)')
im=ax[1].imshow(m.z.T,origin='lower',extent=m.area,cmap='viridis'); plt.colorbar(im,ax=ax[1],label='BASE Z (mm)'); ax[1].set(xlabel='u (mm)',ylabel='v (mm)')
fig.tight_layout(); fig.savefig(D+'/live_map.png',dpi=90)
