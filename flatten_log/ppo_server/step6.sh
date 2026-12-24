#!/bin/bash
# 6번 PPO. 값이 nan 이 되거나 채점 점수가 다섯 번 이어서 '채점 0' 보다 낮으면 멈춘다
. ~/c_1_flatten/rl_env.sh
export OMP_NUM_THREADS=3
python3 -m paving_flatten.ppo train --out $LOG/ppo --start $LOG/imitate/imitate.pt --left $LOG/left/net.pt --jobs 10 & P=$!
echo $P > $LOG/ppo.pid
while kill -0 $P 2>/dev/null; do
  sleep 20
  why=$(python3 - $LOG/ppo/run.log <<'PY'
import re,sys
try: t=open(sys.argv[1]).read()
except OSError: sys.exit()
s=[float(x) for x in re.findall(r'채점 \d+/\d+: 점수 (\S+)',t)]
if any(x!=x for x in s) or re.search(r'(엔트로피|바뀐 정도) -?nan',t): print('nan 이 나옴')
elif len(s)>5 and all(x<s[0] for x in s[-5:]): print('채점 점수가 다섯 번 이어서 채점 0 보다 낮음')
PY
)
  [ -n "$why" ] && { echo "$(date '+%F %T') 멈춤: $why" | tee -a $LOG/ppo/run.log; kill $P; }
done
wait $P; echo "$(date '+%F %T') 6번 끝 code=$?"
