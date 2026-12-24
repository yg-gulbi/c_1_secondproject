import json, os, sys, subprocess, io
D=os.environ['D']; sys.path[:0]=['ws_cobot2/src/paving_flatten']
import numpy as np
from paving_flatten import height_map as hm
L=json.load(open(D+'/live.json')); K=np.array(L['info']['k']).reshape(3,3)
get=lambda r,p: np.load(io.BytesIO(subprocess.check_output(['git','show',f'{r}:{p}'])))
M={'19:03 에 쓴 값':np.load(D+'/ref/handeye.npy'),'jhk 새 값':get('origin/jhk','ws_cobot2/src/paving_vision/config/T_gripper2camera.npy')}
for l in subprocess.check_output(['git','ls-tree','-r','--name-only','origin/CHAN'],text=True).split('\n'):
    if l.endswith('T_gripper2camera.npy'): M['CHAN '+l.split('src/')[1].split('/')[0]]=get('origin/CHAN',l)
for l in subprocess.check_output(['git','ls-tree','-r','--name-only','origin/jhk'],text=True).split('\n'):
    if l.endswith('T_gripper2camera.npy') and 'paving_vision' not in l: M['jhk '+l.split('src/')[1].split('/')[0]]=get('origin/jhk',l)
# 눈으로 읽은 인도 안쪽 모서리 (±3 px)
c=np.array([[332,313],[943,273],[949,425],[340,468]],float)
for n,he in M.items():
    T=hm.posx_to_matrix(L['posx_before'][:6])@he
    r=np.c_[(c[:,0]-K[0,2])/K[0,0],(c[:,1]-K[1,2])/K[1,1],np.ones(4)]@T[:3,:3].T
    b=T[:3,3]+r*((40.0-T[2,3])/r[:,2])[:,None]; q=lambda i,j:np.linalg.norm(b[i,:2]-b[j,:2])
    print(f'{n:28s} 가운데 {b.mean(0)[:2].round(1)} 길이 {q(0,1):.1f}/{q(3,2):.1f} 폭 {q(0,3):.1f}/{q(1,2):.1f} 기울기', [round(float(np.degrees(np.arctan2(*(b[j]-b[i])[[1,0]]))),2) for i,j in((0,1),(3,2))])
