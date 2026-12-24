cd /home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1; D=/home/yg-gulbi/cobot2_ws/log/rl_sim_20261224_1330
python3 -m paving_flatten.evaluate --out $D/f12_3 --modes full --rescan --dig 0.5 3.5 --repose 26 38 --moving 12 38 --shift 0 3 --rough 2 12 --jobs 14
python3 -m paving_flatten.evaluate --out $D/f6_2_again --modes full --rescan --dig 0.5 2.5 --repose 26 38 --moving 90 90 --shift 0 0 --jobs 14
