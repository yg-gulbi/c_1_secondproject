# 본시험 → 실제 자갈 계획 → 민감도 → 더미 높이 → 재생 장면
set -e; export OMP_NUM_THREADS=1 PYTHONPATH=ws_cobot2/src/paving_flatten PYTHONWARNINGS=ignore
python3 -B $D/real_plan_wall.py full 0 24 13 > $D/real_plan_wall_full.log 2>&1
python3 -B $D/real_plan_wall.py straight 0 4 4 > $D/real_plan_wall_straight.log 2>&1 &
wait
python3 -B $D/page/build2.py pick > $D/page/pick.log 2>&1; rm -f $D/page/f_*.bin $D/page/f_*.json; xargs -P 12 -L 1 python3 -B $D/page/frames.py < $D/page/jobs.txt > $D/page/frames.log 2>&1
echo 장면끝 >> $D/page/frames.log
python3 -B -m paving_flatten.evaluate --out $E --n 100 --jobs 13 > $E/stdout.log 2>&1
