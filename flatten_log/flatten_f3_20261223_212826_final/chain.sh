# 실제 자갈 계획 → 재생 장면 → 본시험(모든 방향) → 민감도 → 본시험(길이 방향)
export OMP_NUM_THREADS=1 PYTHONPATH=ws_cobot2/src/paving_flatten PYTHONWARNINGS=ignore
date '+%F %T 시작'
python3 -B $D/real_plan_wall.py full 0 24 13 > $D/real_plan_wall_full.log 2>&1; python3 -B $D/real_plan_wall.py straight 0 4 4 > $D/real_plan_wall_straight.log 2>&1
tail -1 $D/real_plan_wall_full.log; tail -1 $D/real_plan_wall_straight.log
python3 -B $D/page/build2.py pick; rm -f $D/page/f_*.bin $D/page/f_*.json; xargs -P 12 -L 1 python3 -B $D/page/frames.py < $D/page/jobs.txt; date '+%F %T 장면 끝'
mkdir -p $E/full $E/straight; python3 -B -m paving_flatten.evaluate --out $E/full --modes full --n 100 --jobs 13 2>&1 | grep -v -i warn | cut -c1-700
python3 -B $O/sensitivity.py 13 > $O/sensitivity_final.log 2>&1; cat $O/sensitivity_final.log
date '+%F %T 앞부분 끝' | tee $E/first_done
