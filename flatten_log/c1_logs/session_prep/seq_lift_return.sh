set -e
source ~/cobot2_ws/install/setup.bash; source ~/c_1_flatten/c_1_secondproject/ws_cobot2/install/setup.bash; cd ~/c1_logs/session_prep
M="python3 -u move_line_once.py"; O=170.6,179.02,82.32; P=573.4,-222.3
echo "-- 1 lift 30"; $M $P,55.9 $P,85.92,$O 10; python3 hand.py width
echo "-- 2 put back"; $M $P,85.9 $P,60.92,$O 10; python3 hand.py open
echo "-- 3 up"; $M $P,60.9 $P,85.92,$O 10; $M $P,85.9 $P,182,$O 40
echo "-- 4 photo pose"; $M $P,182 539.0,-206.02,274.70,148.21,179.94,148.72 40
echo SEQUENCE_DONE
