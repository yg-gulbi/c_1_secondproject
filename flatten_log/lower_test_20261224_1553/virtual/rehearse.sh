# 문서의 실행 명령을 그대로 친다. 이름과 저장 폴더만 가상 로봇 것으로 바꾼다. 답은 파이프로 넣는다
L=$(dirname $(realpath $0)); source $L/env.sh; O=$L/rehearse; rm -rf $O; cd $L
python3 start_pose.py; setsid python3 -B virtual_lower.py $O world > rehearse_world.log 2>&1 & W=$!; sleep 9
cd ~/cobot2_ws/C_1_second_project/ws_cobot2
lower() { ros2 run paving_flatten lower_test --ros-args -p area:=lower -p bed:=$O/bed.json -p handeye:=$O/he.npy "$@"; }
printf 'y\ny\n2.6\n2.6\n8\ny\ny\n' | lower -p spots:="[4]" -p robot:=/v/robot -p gripper:=/v/hand -p image:=/v/image -p info:=/v/info -p out:=$O/node; echo "code $?"
kill -INT $W; sleep 1; cat $L/rehearse_world.log | tail -2
