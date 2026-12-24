#!/bin/bash
# 2~5번을 차례로. 하나라도 실패하면 멈춘다
. ~/c_1_flatten/rl_env.sh
set -euo pipefail
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
test100() { python3 -m paving_flatten.evaluate --modes full --rescan --dig 0.5 3.5 --repose 26 38 --moving 12 38 --shift 0 3 --rough 2 12 --jobs 10 "$@"; }
trap 'echo "$(date "+%F %T") 멈춤 (명령 실패)"' ERR
echo "$(date '+%F %T') 2번 시작"; python3 -m paving_flatten.learn play --out $LOG/play --n 700 --jobs 10
echo "$(date '+%F %T') 3번 시작"; python3 -m paving_flatten.learn fit --out $LOG/left --data $LOG/play
echo "$(date '+%F %T') 4번 시작"; python3 -m paving_flatten.ppo imitate --out $LOG/imitate --data $LOG/play
echo "$(date '+%F %T') 5번 시작"; test100 --out $LOG/test_now
test100 --out $LOG/test_imitate --policy $LOG/imitate/imitate.pt
echo "$(date '+%F %T') 5번까지 끝"
