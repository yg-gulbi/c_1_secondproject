source ~/cobot2_ws/install/setup.bash; source ~/c_1_flatten/c_1_secondproject/ws_cobot2/install/setup.bash
B=$1; for i in 1 2 3; do ros2 run paving_flatten one_stroke --ros-args -p area:=lower -p bed:=$B -p handeye:=$HOME/c1_logs/T_gripper2camera.npy -p way:=length 2>&1 | grep -E "변환|완료|중단|act|code"; done
python3 ~/c1_logs/session_prep/repeat.py $(ls -d ~/c1_logs/one_stroke/*/ | tail -3)
