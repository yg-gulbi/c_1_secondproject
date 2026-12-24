"""로봇 컴퓨터가 보고한 표를 원본 지도에서 다시 계산."""
import json,numpy as np
from dataclasses import replace
from paving_flatten import planner, sand_sim as sim
D='/home/yg-gulbi/cobot2_ws/log/real_stroke_20261224_104501/'
for n in('1_length','2_diagonal','3_diagonal_retest','4_width'):
    r=json.load(open(D+n+'/result.json')); z=np.load(D+n+'/result.npz'); b,a,e,f=(z[k] for k in('before','after','expect','fitted')); c=np.abs(e-b)>.5; q=lambda x:np.sqrt((x[c]**2).mean())
    m0,m1=planner.score(b),planner.score(a)
    print(n,np.round(r['act'],1).tolist(),'dig %.1f'%r['dig'],'expected %.2f fitted %.2f unchanged %.2f vol %+.1f'%(q(a-e),q(a-f),q(a-b),(a-b).sum()*4/1000),'| flat mean/max %.2f/%.2f -> %.2f/%.2f'%(m0[0],m0[1],m1[0],m1[1]), sorted(r)[:12])
