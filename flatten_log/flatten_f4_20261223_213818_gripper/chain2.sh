# 앞 시험이 끝나면: F4-5 본시험(매번 다시 찍음) → 같은 조건에서 처음 한 번만 찍음 → 실제 자갈
cd ~/cobot2_ws/C_1_second_project; source ~/cobot2_ws/c2.bash >/dev/null 2>&1; export OMP_NUM_THREADS=1 PYTHONWARNINGS=ignore PYTHONPATH=$E/src_used2:$PYTHONPATH
while pgrep -f "$E/chain.sh" >/dev/null; do sleep 1; done
X="--modes full --height 19 27 --dig 0.5 2.5 --repose 26 38 --n 100 --first 1000 --jobs 14"
date '+%F %T 시작'; python3 -B -m paving_flatten.evaluate --out $E/f4_5 --rescan $X 2>&1 | grep -v -i warn; date '+%F %T f4_5 끝'
python3 -B $E/real_rescan.py 14 > $E/real_rescan.log 2>&1; date '+%F %T 실제 자갈 끝'
python3 -B -m paving_flatten.evaluate --out $E/f4_5_once $X 2>&1 | grep -v -i warn; date '+%F %T f4_5_once 끝'
