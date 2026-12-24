source ~/cobot2_ws/install/setup.bash
source ~/c_1_flatten/flatten_rl/ws_cobot2/install/setup.bash
R=/dsr01/dsr_controller2
flatten() { ros2 run paving_flatten flatten --ros-args -p area:=lower -p bed:=${BED:-$HOME/c1_logs/real_ppo/bed_final4.json} -p handeye:=$HOME/c1_logs/T_gripper2camera.npy -p policy:=$HOME/c1_logs/real_ppo/ppo_best.pt -p python:=$HOME/c_1_flatten/venv_rl/bin/python -p pick:="[573.4, -222.3, 55.92, 170.6, 179.02, 82.32]" -p blade_side:="[-0.3, -2.5]" -p view:="[-21.386, 37.004, 26.924, 0.307, 116.135, -21.147]" "$@"; }
