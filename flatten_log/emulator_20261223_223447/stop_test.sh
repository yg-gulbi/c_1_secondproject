# 실행 도중 끄는 신호를 보내면 정지 명령이 나가고 로봇이 그 자리에 서는가. 가상 로봇 전용. stop_test.sh 이름 신호 단계 조건(awk)
E=$(dirname $(realpath $0)); O=$E/f5_7/$1; mkdir -p $O; P=/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten; export PYTHONPATH=$P:$PYTHONPATH; cp $E/f5_7/a/{bed.json,handeye.npy} $O/
cd $E; python3 start_pose.py; python3 -B virtual_world.py $O 63 26.0 2.3 28 9.9 > $O/world.log 2>&1 & W=$!; sleep 7
python3 -B -c "from paving_flatten.stroke_node import main; raise SystemExit(main())" --ros-args -p robot:=/v/robot -p gripper:=/v/hand -p topic:=/v/points -p color_frame:=f5_color -p handeye:=$O/handeye.npy -p area:=lower -p site:=$P/config/site.json -p bed:=$O/bed.json -p out:=$O/node -p act:="[101.1, 40.0, 230.0, 40.0, -26.3, 27.7, 28.1, 0.0]" > $O/run.log 2>&1 & N=$!
for i in $(seq 1200); do [ "$(tail -1 $O/node/*/robot.csv 2>/dev/null | awk -F, "{print ($4)}")" = 1 ] && break; sleep 0.05; done
echo "$1: $(date +%T.%N | cut -c1-12) SIG$2, 그때 $(tail -1 $O/node/*/robot.csv | cut -d, -f2-5)"; kill -$2 $N
for i in $(seq 100); do kill -0 $N 2>/dev/null || break; sleep 0.05; done; kill -0 $N 2>/dev/null && echo "5초 안에 끝나지 않음"; wait $N; echo "code=$?"; grep -E "중단|정지|종료" $O/run.log | cut -c1-140
sleep 1.2; kill -INT $W; wait $W; python3 -c "
import csv, glob, numpy as np; t = np.load('$O/world.npz')['trace']; r = list(csv.DictReader(open(glob.glob('$O/node/*/robot.csv')[0])))[-1]; q = np.array([float(r[f'pose{i}']) for i in (1, 2, 3)])
print('신호 뒤 더 간 거리', round(float(np.linalg.norm(t[-1, 1:4] - q)), 2), 'mm, 마지막 1초 동안 움직인 거리', np.abs(t[t[:, 0] > t[-1, 0] - 1][:, 1:4] - t[-1, 1:4]).max().round(3), 'mm')"
