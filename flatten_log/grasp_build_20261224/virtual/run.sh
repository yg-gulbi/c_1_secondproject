cd $(dirname $(realpath $0)); source env.sh; docker ps -a --format '{{.Names}} {{.Status}}'
date '+%F %T 가상 로봇 시작' > launch.log; setsid ros2 launch ./virtual.launch.py >> launch.log 2>&1 & L=$!
for k in $(seq 60); do sleep 2; ros2 service list 2>/dev/null | grep -q /dsr01/dsr_controller2/motion/move_line && break; done; sleep 8
python3 setup_virtual.py 2>&1 | tee setup.log | cut -c1-200
rm -rf $1; python3 -B virtual_pick.py $1 $2 > $1.log 2>&1; echo "code $?"; grep -E "번 틀어|합계|중단" $1.log
kill -INT -$L 2>/dev/null; kill -INT $L; sleep 6; docker ps --format '{{.Names}} {{.Status}}'; tail -2 launch.log
