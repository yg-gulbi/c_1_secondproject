import numpy as np
from one import go,O
for n,p in (("지금 방식",None),("PPO",O+"/ppo_at50.pt")):
    z=go(p)[0][3]; e=z-z.mean(); print(n)
    for name,g in (("왼쪽 끝",e),("오른쪽 끝",e[::-1]),("아래 벽",e.T),("위 벽",e.T[::-1])):
        print(f"  {name}: 벽에서 2mm 칸별 평균",np.round(g[:7].mean(1),1).tolist(),"가장 높은 칸 %.1f"%g[:4].max())
    print("  벽 8 mm 안쪽을 뺀 가운데: 최대 %.1f 최소 %.1f"%(e[4:-4,4:-4].max(),e[4:-4,4:-4].min()))
