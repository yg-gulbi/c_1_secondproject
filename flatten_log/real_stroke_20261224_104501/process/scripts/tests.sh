source ~/cobot2_ws/install/setup.bash; cd ~/c_1_flatten/c_1_secondproject/ws_cobot2
colcon build --packages-select paving_flatten 2>&1 | tail -2; source install/setup.bash; cd src/paving_flatten
unset CYCLONEDDS_URI; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
O=$HOME/c1_logs/session_prep/tests; mkdir -p $O
ROS_DOMAIN_ID=70 python3 -m pytest -q -p no:cacheprovider --collect-only test 2>/dev/null | grep "::" > $O/all.txt; wc -l < $O/all.txt
N=8; for i in $(seq 0 $((N-1))); do awk -v n=$N -v i=$i 'NR%n==i' $O/all.txt > $O/s$i.txt; ( mapfile -t T < $O/s$i.txt; ROS_DOMAIN_ID=$((71+i)) timeout 540 python3 -m pytest -q -p no:cacheprovider --durations=2 "${T[@]}" > $O/s$i.log 2>&1; echo "shard $i exit $?: $(grep -E 'passed|failed|error' $O/s$i.log | tail -1)" ) & done; wait
grep -hE "^FAILED|^ERROR" $O/s*.log
