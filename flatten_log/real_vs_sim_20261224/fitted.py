import json, numpy as np
from paving_flatten import planner
R='/home/ms-01/c1_logs/flatten/20261224_211407_312691/'
E,F,A,D,B=[],[],[],[],[]
for n in range(1,16):
    m=np.load(R+f'result_{n}.npz'); s=lambda k: float(planner.score(m[k])[1]); D.append(json.load(open(R+f'result_{n}.json'))['dig']); B.append(json.load(open(R+f'plan_{n}.json'))['dig'])
    E.append(s('expect'));F.append(s('fitted'));A.append(s('after'))
E,F,A,D,B=map(np.array,(E,F,A,D,B)); k=np.arange(15)!=13
print('맞춘 깊이-믿은 깊이', np.round(D-B,2), '14번 빼고 평균',(D-B)[k].mean().round(2),'sd',(D-B)[k].std(ddof=1).round(2))
print('최대 차이: 실제',A.round(2),'\n 예상',E.round(2),'\n 깊이 맞춘 계산',F.round(2))
print('실제-예상 평균(14번 빼고)',(A-E)[k].mean().round(2),'실제-깊이 맞춘 계산',(A-F)[k].mean().round(2)); print('깊이 차이와 (실제-예상) 상관',np.corrcoef((D-B)[k],(A-E)[k])[0,1].round(2))
