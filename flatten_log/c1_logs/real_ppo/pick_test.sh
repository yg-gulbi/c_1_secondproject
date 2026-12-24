cd ~/c_1_flatten/flatten_rl/ws_cobot2/src/paving_flatten
for d in ~/c1_logs/one_stroke/20261224_104501* ~/c1_logs/one_stroke/20261224_105947*; do env -u PYTHONPATH PYTHONPATH=$PWD CUDA_VISIBLE_DEVICES= ~/c_1_flatten/venv_rl/bin/python ~/c1_logs/real_ppo/ppo_pick.py 0 $d; echo; done
