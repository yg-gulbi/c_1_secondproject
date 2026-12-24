set -e
source ~/cobot2_ws/install/setup.bash; source ~/c_1_flatten/c_1_secondproject/ws_cobot2/install/setup.bash; cd ~/c1_logs/session_prep
M="python3 -u move_line_once.py"; O=170.6,179.02,82.32; P=573.4,-222.3
sed 's/w\[-1\]<90/w[-1]<40/' grip_once.py > grip_once45.py; sed "s#layout_now/#layout_held/#" capture_now.py > cap_held.py
echo "-- above holder"; $M 539.0,-206.02,274.70 $P,182,$O 40
echo "-- down"; $M $P,182 $P,85.92,$O 40; $M $P,85.9 $P,55.92,$O 10
echo "-- grip"; python3 grip_once45.py
echo "-- up"; $M $P,55.9 $P,85.92,$O 10; python3 hand.py width; $M $P,85.9 $P,182,$O 40; python3 hand.py width
python3 cap_held.py; echo SEQUENCE_DONE
