# 기록 700개가 다 모이면: 학습 → 시험 지형 100개에서 신경망과 지금 방식(후보 12개) 비교
cd /home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten; D=/home/yg-gulbi/cobot2_ws/log/rl_first_20261224_1410
while pgrep -f "learn play --out $D/play0" > /dev/null; do sleep 5; done
echo "기록 $(ls $D/play0/*.npz | wc -l)개"
OMP_NUM_THREADS=8 python3 -m paving_flatten.learn fit --out $D/net1 --data $D/play0
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
W="--modes full --rescan --dig 0.5 3.5 --repose 26 38 --moving 12 38 --shift 0 3 --rough 2 12 --jobs 14 --look 12"
python3 -m paving_flatten.evaluate --out $D/eval_net1 $W --net $D/net1/net.pt
python3 -m paving_flatten.evaluate --out $D/eval_now12 $W
