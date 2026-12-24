source ~/cobot2_ws/install/setup.bash; source ~/c_1_flatten/c_1_secondproject/ws_cobot2/install/setup.bash; cd ~/c1_logs/session_prep
ros2 run paving_flatten one_stroke --ros-args -p area:=lower -p bed:=$HOME/c1_logs/session_prep/bed_final2.json -p handeye:=$HOME/c1_logs/T_gripper2camera.npy -p way:=$1 -p pick:="[573.4, -222.3, 55.92, 170.6, 179.02, 82.32]" -p blade_side:="[-1.2, -3.9]" -p act:="$2" 2>&1 | grep -vE "시작 topic|구역 lower"
O=$(ls -d ~/c1_logs/one_stroke/*/ | tail -1); echo $O; [ -e ${O}result.json ] || { tail -1 ${O}robot.csv | cut -c1-120; exit 1; }
cat ${O}result.json; cp ${O}result.png /tmp/claude-1000/s/869695534381/scratchpad/result_$1.png
sed "s#layout_now/#layout_after_$1/#" capture_now.py > cap_$1.py; (python3 cap_$1.py) & (timeout 60 python3 -W ignore analyze2.py $O | sed 's/^/| /') & wait
