# 전체 시험. 두 묶음을 동시에 돌리고, PyTorch 시험은 ROS 없이 따로 돌린다
L=$(dirname $(realpath $0)); cd ~/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten
( source $L/virtual/env.sh; date '+%F %T 시작 (로봇 노드)'; python -m pytest -q -rs -p no:cacheprovider test/test_stroke_node.py test/test_lower_node.py; date '+%F %T 끝' ) > $L/full_nodes.log 2>&1 &
( source $L/virtual/env.sh; date '+%F %T 시작 (나머지)'; python -m pytest -q -rs -p no:cacheprovider --ignore=test/test_stroke_node.py --ignore=test/test_lower_node.py; date '+%F %T 끝' ) > $L/full_rest.log 2>&1 &
wait
( date '+%F %T 시작 (PyTorch)'; PYTHONPATH=$PWD python3 -m pytest -q -rs -p no:cacheprovider test/test_sand_torch.py test/test_ppo.py; date '+%F %T 끝' ) > $L/full_torch.log 2>&1
tail -n 4 $L/full_nodes.log $L/full_rest.log $L/full_torch.log
