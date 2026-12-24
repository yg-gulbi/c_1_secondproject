#!/bin/bash
# 7번 최종 시험 F14-6. 6번 PPO(step6.sh)가 정상으로 끝난 뒤에만, 5번과 같은 지형과 조건으로 돌린다. 로봇 없음
. ~/c_1_flatten/rl_env.sh
set -euo pipefail
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
trap 'echo "$(date "+%F %T") 멈춤 (명령 실패)"' ERR
echo "$(date '+%F %T') 학습(PID $1)이 끝나기를 기다림"
while grep -qs step6.sh /proc/$1/cmdline; do sleep 5; done
tail -n 4 $LOG/step6.log
grep -q ' 122/122 ' $LOG/ppo/run.log || { echo "122회까지 가지 못함. 시험하지 않음"; exit 1; }
if grep -q '멈춤' $LOG/ppo/run.log; then echo "학습이 멈춘 기록이 있음. 시험하지 않음"; exit 1; fi
tail -n 1 $LOG/step6.log | grep -q 'code=0' || { echo "6번 끝 code=0 이 없음. 시험하지 않음"; exit 1; }
mkdir $LOG/test_ppo_final
cp $LOG/ppo/ppo.pt $LOG/test_ppo_final/ppo_used.pt
sha256sum $LOG/ppo/ppo.pt $LOG/test_ppo_final/ppo_used.pt
echo "$(date '+%F %T') 7번 시작"
python3 -m paving_flatten.evaluate --modes full --rescan --dig 0.5 3.5 --repose 26 38 --moving 12 38 --shift 0 3 --rough 2 12 --jobs 10 --out $LOG/test_ppo_final --policy $LOG/test_ppo_final/ppo_used.pt
echo "$(date '+%F %T') 7번 끝"
python3 - $LOG <<'PY'
import csv, statistics as s, sys
for d in ("test_now", "test_imitate", "test_ppo_final"):
    r = list(csv.DictReader(open(f"{sys.argv[1]}/{d}/result.csv")))
    ok = [x["flat"] == "True" and float(x["lost_mL"]) <= .1 for x in r]
    n = [int(x["strokes"]) for x in r]
    print(d, "합격", sum(ok), "/", len(r), "쓸기 중앙", s.median(n), "불합격을 15번으로 친 평균", s.mean(k if o else 15 for k, o in zip(n, ok)),
          "평평하지 않음", [x["seed"] for x in r if x["flat"] != "True"], "흘림", [(x["seed"], round(float(x["lost_mL"]), 2)) for x in r if float(x["lost_mL"]) > .1])
PY
