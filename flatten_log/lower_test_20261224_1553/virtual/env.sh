source ~/cobot2_ws/c2.bash
source ~/cobot2_ws/C_1_second_project/ws_cobot2/install/setup.bash
export PYTHONPATH=~/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten:$PYTHONPATH
[ "$ROS_DOMAIN_ID" = 99 ] && grep -q '"lo"' ${CYCLONEDDS_URI#file://} || { echo "이 PC 안에서만 실행"; exit 1; }
