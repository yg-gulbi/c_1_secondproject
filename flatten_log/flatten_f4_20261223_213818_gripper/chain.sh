# F4-2(자갈 높이 19~27 무작위) → 실제 자갈 → F3-5 다시(22.5 고정) → 한계 찾기(벽 가까이)
cd ~/cobot2_ws/C_1_second_project; source ~/cobot2_ws/c2.bash >/dev/null 2>&1; export OMP_NUM_THREADS=1 PYTHONWARNINGS=ignore PYTHONPATH=$E/src_used:$PYTHONPATH
run() { python3 -B -m paving_flatten.evaluate --out $E/$1 --modes full --height $2 $3 --n $4 --first $5 --jobs 14 2>&1 | grep -v -i warn; date "+%F %T $1 끝"; }
date '+%F %T 시작'; run f4_2 19 27 100 1000
python3 -B $E/real_gravel.py 14 > $E/real_gravel.log 2>&1; tail -1 $E/real_gravel.log
run f3_5 22.5 22.5 100 1000
run high_28.5 28.5 28.5 28 1000; run high_30 30 30 28 1000
