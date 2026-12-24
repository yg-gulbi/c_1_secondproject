# 마지막 수정(이름 ARM, 화면 문구) 뒤 로봇 노드 시험을 다시 돌린다
L=$(dirname $(realpath $0)); cd ~/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten; source $L/virtual/env.sh
( date '+%F %T 시작'; python -m pytest -q -rs -p no:cacheprovider test/test_stroke_node.py test/test_lower_node.py; date '+%F %T 끝' ) > $L/last_nodes.log 2>&1; tail -3 $L/last_nodes.log
