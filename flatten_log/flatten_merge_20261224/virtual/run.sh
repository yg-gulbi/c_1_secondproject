# F8-9: 합친 코드의 lower_test 를 두산 가상 로봇에서 끝까지 실행한다. 이 PC 안(도메인 99, lo)에서만. 켠 가상 로봇은 끝나면 끈다
L=$(dirname $(realpath $0)); source /home/yg-gulbi/cobot2_ws/log/lower_test_20261224_1553/virtual/env.sh
export PYTHONPATH=/home/yg-gulbi/cobot2_ws/C_1_flatten_merge/ws_cobot2/src/paving_flatten:$PYTHONPATH PYTHONDONTWRITEBYTECODE=1; cd $L; rm -rf run
date '+%F %T 시작'; was=$(docker ps -q | sort)
setsid ros2 launch ./virtual.launch.py > launch.log 2>&1 & P=$!
for i in $(seq 60); do ros2 service list 2>/dev/null | grep -q '/dsr01/dsr_controller2/tcp/config_create_tcp' && break; sleep 2; done; sleep 5
python3 setup_virtual.py > setup.log 2>&1; echo "준비 종료 $?"; sed -n 1,8p setup.log
timeout 480 python3 -B virtual_lower.py $L/run > run.log 2>&1; echo "실행 종료 $?"; python3 check_run.py run > check.log 2>&1; cat check.log
kill -INT -$P; sleep 6; for c in $(comm -13 <(echo "$was") <(docker ps -q | sort)); do docker stop $c; done; date '+%F %T 끝'
