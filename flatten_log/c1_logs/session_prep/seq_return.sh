set -e
source ~/cobot2_ws/install/setup.bash; source ~/c_1_flatten/c_1_secondproject/ws_cobot2/install/setup.bash; cd ~/c1_logs/session_prep
M="python3 -u move_line_once.py"; O=170.6,179.02,82.32; P=573.4,-222.3
python3 hand.py width; $M $P,182 $P,125.92,$O 40; $M $P,125.9 $P,85.92,$O 20; $M $P,85.9 $P,60.92,$O 10; python3 hand.py open
$M $P,60.9 $P,85.92,$O 10; $M $P,85.9 $P,182,$O 40; $M $P,182 539.0,-206.02,274.70,148.21,179.94,148.72 40; echo SEQUENCE_DONE
