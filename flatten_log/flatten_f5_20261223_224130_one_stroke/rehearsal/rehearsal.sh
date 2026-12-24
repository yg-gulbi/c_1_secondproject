# F5-13: one-stroke.md 에 적힌 명령 블록을 그대로 꺼내 가상 로봇에서 실행한다. 이 PC 안에서만(도메인 99).
H=$(dirname $(realpath $0)); E=~/cobot2_ws/log/emulator_20261223_223447; DOC=~/cobot2_ws/C_1_second_project/docs/parts/flatten/one-stroke.md
c2() { source ~/cobot2_ws/c2.bash; }; say() { echo "[$(date +%T)] $*"; }
block() { python3 - "$DOC" "$1" <<'PY'
import re, sys; print(re.findall(r'```bash\n(.*?)```', open(sys.argv[1]).read(), re.S)[int(sys.argv[2])])
PY
}
eval "$(block 0)"; [ "$ROS_DOMAIN_ID" = 99 ] && grep -q 'name="lo"' ${CYCLONEDDS_URI#file://} || exit 1
ros2 launch $E/virtual.launch.py > $H/launch.log 2>&1 & LP=$!
trap 'kill -INT $W 2>/dev/null; kill -INT $LP; wait $LP; docker ps -a --format "{{.Names}} {{.Status}}"' EXIT
for i in $(seq 60); do ros2 service list 2>/dev/null | grep -q $R/motion/move_joint && break; sleep 1; done; say "가상 로봇 켜짐"; sleep 4
python3 -c "
import rclpy; from dsr_msgs2 import srv as S; rclpy.init(); n = rclpy.create_node('only_virtual')
def ask(k, p, **a):
    c = n.create_client(k, '$R/' + p); c.wait_for_service(); f = c.call_async(k.Request(**a)); rclpy.spin_until_future_complete(n, f, timeout_sec=30); return f.result().success
print('수동', ask(S.SetRobotMode, 'system/set_robot_mode', robot_mode=0), 'TCP 만들기', ask(S.ConfigCreateTcp, 'tcp/config_create_tcp', name='GripperDA_v1', pos=[0., 0., 228., 0., 0., 0.]), '자동', ask(S.SetRobotMode, 'system/set_robot_mode', robot_mode=1))
import time; time.sleep(1); print('홈으로', ask(S.MoveJoint, 'motion/move_joint', pos=[0., 0., 90., 0., 90., 0.], vel=60., acc=60.))"
python3 -B $H/world_real.py $H 0 0 2.0 32 9.2 > $H/world.log 2>&1 & W=$!
say "4번 앞 네 줄"; eval "$(block 2)" 2>&1 | grep -E "^dsr_msgs2|Response|rror"
python3 $H/watch_path.py $H/path.txt 12 & sleep 1; say "4번 마지막 줄"; eval "$(block 3)" 2>&1 | grep -E "Response|rror"; say "도착"; wait %3 2>/dev/null
sleep 1; for w in length diagonal width; do say "5번 $w"; (stroke -p robot:=/v/robot -p way:=$w -p out:=$H/out_$w) > $H/plan_$w.log 2>&1 & PL="$PL $!"; done; wait $PL; grep -hE "쓸기 \[|중단|act:=" $H/plan_*.log | cut -c1-330; say "계획 끝"
A=$(grep -oP 'act:="\K\[.*\]' $H/plan_length.log); say "6번 stroke -p act:=\"$A\""; stroke -p robot:=/v/robot -p out:=$H/out_run -p act:="$A" > $H/run.log 2>&1; say "종료 $?"; grep -E "파고든|중단|종료" $H/run.log | cut -c1-300
say "Ctrl+C"; A=$(grep -oP 'act:="\K\[.*\]' $H/plan_width.log); setsid bash -c "$(declare -f stroke); cd $PWD; stroke -p robot:=/v/robot -p out:=$H/out_ctrl_c -p bed:=$H/bed_again.json -p act:='$A'" > $H/ctrl_c.log 2>&1 & G=$!
cp src/paving_flatten/config/bed_lower.json $H/bed_again.json; for i in $(seq 60); do grep -q "그리퍼 c" $H/ctrl_c.log && break; sleep .5; done; sleep 4; say "신호"; kill -INT -- -$(ps -o pgid= $G | tr -d ' '); wait $G; say "종료 $?"; grep -E "중단|정지|종료" $H/ctrl_c.log | cut -c1-200
