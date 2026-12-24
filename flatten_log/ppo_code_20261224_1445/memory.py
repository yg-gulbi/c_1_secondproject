# 학습 없음. PPO 가 신경망을 고칠 때(묶음 2048) 필요한 메모리를 어림한다: 되돌아 계산하려고 저장하는 값의 크기
import torch
from datetime import datetime
from paving_flatten import ppo, sand_sim as sim
print('시작', datetime.now()); torch.manual_seed(0); net, B = ppo.Policy(), 256; seen, total = set(), 0
def keep(x):
    global total
    if x.untyped_storage().data_ptr() not in seen: seen.add(x.untyped_storage().data_ptr()); total += x.untyped_storage().nbytes()
    return x
with torch.autograd.graph.saved_tensors_hooks(keep, lambda x: x):
    net(torch.randn(B, *sim.SHAPE), torch.zeros(B))[1].sum()
print('묶음 2048 이면 저장하는 값 약 %.1f GB, 모은 지도 1024 x 16 장 %.1f GB' % (total * 2048 / B / 1e9, 1024 * 16 * 152 * 40 * 4 / 1e9)); print('끝', datetime.now())
