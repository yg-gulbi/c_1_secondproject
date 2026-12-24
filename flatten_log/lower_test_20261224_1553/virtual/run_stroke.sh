# F5-7 한 번: 가상 자갈을 켜고, act 없이 계획만 → 출력된 act 로 실행. run_f5_7.sh 이름 지형 평균 파고듦 안식각 카메라높이차
E=$(dirname $(realpath $0)); O=$E/stroke/$1; mkdir -p $O; P=/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten; export PYTHONPATH=$P:$PYTHONPATH
cd $E; python3 start_pose.py; python3 -B virtual_world.py $O $2 $3 $4 $5 $6 > $O/world.log 2>&1 & W=$!; sleep 9
python3 - $O $P <<'PY'
import json, sys, numpy as np
sys.path[:0] = [sys.argv[2] + '/test', sys.argv[2]]
from world import BED, HANDEYE
json.dump(BED, open(sys.argv[1] + '/bed.json', 'w')); np.save(sys.argv[1] + '/handeye.npy', HANDEYE)
PY
node() { python3 -B -c "from paving_flatten.stroke_node import main; raise SystemExit(main())" --ros-args -p robot:=/v/robot -p gripper:=/v/hand -p topic:=/v/points -p color_frame:=f5_color -p handeye:=$O/handeye.npy -p area:=lower -p site:=$P/config/site.json -p bed:=$O/bed.json -p out:=$O/node "$@"; }
if [ -n "$7" ]; then A="$7"; else node > $O/plan.log 2>&1; echo "계획만 code=$?"; A=$(grep -oP 'act:="\K\[.*\]' $O/plan.log); fi; echo "act $A"
node -p act:="$A" > $O/run.log 2>&1; echo "실행 code=$?"; kill -INT $W; wait $W; tail -2 $O/world.log; grep -E "파고든|중단|종료" $O/run.log | cut -c1-260
