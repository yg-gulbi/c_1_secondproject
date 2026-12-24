"""깊이 영상을 BASE 높이로 바꾼다. 로봇에 TCP 가 설정돼 있지 않아 플랜지 자세에 228 mm 를 더해 TCP 자세를 만든다."""
import json, os, sys
D = os.environ['D']; sys.path[:0] = ['ws_cobot2/src/paving_flatten']
import numpy as np
from paving_flatten import height_map as hm
L = json.load(open(D + '/live.json')); K = np.array(L['info']['k']).reshape(3, 3)
depth = np.load(D + '/depth.npz')['depth'].astype(float); depth[depth == 0] = np.nan
F = hm.posx_to_matrix(L['flange'][:6]); G = np.eye(4); G[2, 3] = 228.0
T = F @ G @ np.load(D + '/ref/handeye_jhk.npy')
v, u = np.mgrid[:depth.shape[1], :depth.shape[2]]
def base(z):
    p = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], -1)
    return p @ T[:3, :3].T + T[:3, 3]
B = base(np.nanmean(depth, 0)); each = np.stack([base(d)[..., 2] for d in depth])   # 평균 영상, 장마다 높이
