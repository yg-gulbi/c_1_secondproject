# source 해서 씀. 로봇 제어가 밀리지 않게 낮은 우선순위로 돈다
export VIRTUAL_ENV=$HOME/c_1_flatten/venv_rl PATH=$HOME/c_1_flatten/venv_rl/bin:$PATH
cd $HOME/c_1_flatten/flatten_rl/ws_cobot2/src/paving_flatten
export PYTHONPATH=$PWD LOG=$HOME/c_1_flatten/flatten_rl/log/ppo_server CUDA_VISIBLE_DEVICES=0
renice -n 19 -p $$ >/dev/null
