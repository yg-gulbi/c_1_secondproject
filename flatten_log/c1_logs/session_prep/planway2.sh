source ~/cobot2_ws/install/setup.bash; source ~/c_1_flatten/c_1_secondproject/ws_cobot2/install/setup.bash
ros2 run paving_flatten one_stroke --ros-args -p area:=lower -p bed:=$HOME/c1_logs/session_prep/bed_final2.json -p handeye:=$HOME/c1_logs/T_gripper2camera.npy -p blade_side:="[-1.2, -3.9]" -p way:=$1 2>&1 | grep -E "완료|중단|쓸|act|code"
O=$(ls -d ~/c1_logs/one_stroke/*/ | tail -1); [ -e ${O}plan.json ] && python3 ~/c1_logs/session_prep/plan_check2.py $O && cp ${O}plan.png /tmp/claude-1000/s/869695534381/scratchpad/plan_$1.png
