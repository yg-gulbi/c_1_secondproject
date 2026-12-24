"""F5-7: 두산 가상 로봇이 실제로 지나간 길로만 변하는 가상 자갈. 시험할 노드에는 /v 아래의 이름으로 보인다. 도메인 99, 이 PC 안에서만.
python3 virtual_world.py 폴더 지형번호 자갈평균 파고드는깊이 안식각 카메라높이차"""
import json, os, signal, sys, time
assert os.environ['ROS_DOMAIN_ID'] == '99' and 'lo' in open(os.environ['CYCLONEDDS_URI'][7:]).read(), '이 PC 안에서만 실행'
P = '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten'; sys.path[:0] = [P, P + '/test']
import numpy as np, rclpy, world
from dsr_msgs2 import srv as S
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from paving_flatten import sand_sim as sim
out, seed, mean, dig, repose, high = sys.argv[1], int(sys.argv[2]), *map(float, sys.argv[3:7]); os.makedirs(out, exist_ok=True); world.HIGH = high
class Virtual(world.World):
    name, robot, hand, points = 'virtual_world', '/v/robot', '/v/hand', '/v/points'
    def serve(self):
        g, self.trace, self.sent = ReentrantCallbackGroup(), [], []
        for kind, path in ((S.GetCurrentTcp, 'tcp/get_current_tcp'), (S.GetRobotMode, 'system/get_robot_mode'), (S.GetRobotState, 'system/get_robot_state'), (S.GetCurrentPosx, 'aux_control/get_current_posx'),
                           (S.GetCurrentToolFlangePosx, 'aux_control/get_current_tool_flange_posx'), (S.GetToolForce, 'aux_control/get_tool_force'), (S.GetCurrentPosj, 'aux_control/get_current_posj'),
                           (S.GetJointTorque, 'aux_control/get_joint_torque'), (S.GetExternalTorque, 'aux_control/get_external_torque'), (S.CheckMotion, 'motion/check_motion'), (S.MoveLine, 'motion/move_line'), (S.MoveStop, 'motion/move_stop')):
            c = self.create_client(kind, '/dsr01/dsr_controller2/' + path, callback_group=g)
            async def relay(q, r, c=c, path=path):
                if path.startswith('motion/move'): self.sent.append([time.time(), path, list(getattr(q, 'pos', []))])
                r = await c.call_async(q)
                if path.endswith('flange_posx'): r.pos = self.flange()      # 에뮬레이터는 플랜지의 각도만 틀리게 준다 (flange.log). 실제 로봇은 맞다
                return r
            self.create_service(kind, f'{self.robot}/{path}', relay, callback_group=g)
            if path.endswith('current_posx'): self.where = c
        self.create_timer(0.01, self.watch, callback_group=g)
    async def watch(self):
        r = await self.where.call_async(S.GetCurrentPosx.Request()); q = [float(v) for v in r.task_pos_info[0].data[:6]]
        self.trace.append([time.time(), *q]); self.see(q)
rclpy.init(); z = sim.terrain(np.random.default_rng(seed), mean); w = Virtual(z, real=sim.Params(dig=dig, repose=repose)); ex = SingleThreadedExecutor(); ex.add_node(w)
print(time.strftime('%F %T'), f'가상 자갈 지형 {seed} 평균 {mean} 파고듦 {dig} 안식각 {repose} 카메라 높이차 {high}', flush=True)
try: ex.spin()
except (KeyboardInterrupt, ExternalShutdownException, rclpy._rclpy_pybind11.RCLError): pass      # 끄는 순간의 오류로 기록을 잃지 않게 한다
act = getattr(w, 'act', None); json.dump(dict(seed=seed, mean=mean, dig=dig, repose=repose, high=high, act=None if act is None else act.tolist(), sent=w.sent, calls=w.calls), open(out + '/world.json', 'w'), ensure_ascii=False)
np.savez_compressed(out + '/world.npz', before=z, after=w.bed.z, trace=np.array(w.trace)); print(time.strftime('%F %T'), '끝', len(w.trace), '점, 쓸기', None if act is None else act.round(2).tolist(), flush=True)
