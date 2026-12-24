"""One approved action: speed ratio 100, then a single move_joint to the photo pose. No retry."""
import sys, time, numpy as np, rclpy
from dsr_msgs2 import srv
from rclpy.node import Node
rclpy.init(); n=Node("move_view"); R="/dsr01/dsr_controller2/"; C={}
def ask(kind,path,**kw):
    c=C.get(path) or C.setdefault(path,n.create_client(kind,R+path))
    if not c.wait_for_service(timeout_sec=5): raise RuntimeError("no service "+path)
    f=c.call_async(kind.Request(**kw)); rclpy.spin_until_future_complete(n,f,timeout_sec=2)
    if not f.done() or not f.result().success: raise RuntimeError("failed/no answer "+path)
    return f.result()
J=lambda: np.array(ask(srv.GetCurrentPosj,"aux_control/get_current_posj").pos)
X=lambda: np.array(ask(srv.GetCurrentPosx,"aux_control/get_current_posx").task_pos_info[0].data[:6])
S=lambda: ask(srv.GetRobotState,"system/get_robot_state").robot_state
goal=np.array([-21.386,37.004,26.924,.307,116.135,-21.147]); sent=False
try:
    tcp=ask(srv.GetCurrentTcp,"tcp/get_current_tcp").info; mode=ask(srv.GetRobotMode,"system/get_robot_mode").robot_mode; st=S(); busy=ask(srv.CheckMotion,"motion/check_motion").status; j=J()
    print("pre tcp",tcp,"mode",mode,"state",st,"motion",busy,"joints",j.round(3))
    if tcp!="GripperDA_v1" or mode!=1 or st!=1 or busy!=0 or np.abs(j-[0,0,90,0,90,0]).max()>0.5: raise RuntimeError("precheck differs, not moving")
    ask(srv.ChangeOperationSpeed,"motion/change_operation_speed",speed=100); print("speed ratio set to 100")
    sent=True; t0=time.monotonic(); ask(srv.MoveJoint,"motion/move_joint",pos=goal.tolist(),vel=10.0,acc=10.0,sync_type=1); print("move_joint accepted")
    while True:
        time.sleep(0.3); x=X(); j=J(); st=S(); busy=ask(srv.CheckMotion,"motion/check_motion").status; far=np.abs(j-goal).max(); t=time.monotonic()-t0
        print(f"t={t:.1f} state={st} busy={busy} xyz={x[:3].round(1).tolist()} joint_left={far:.2f}")
        if st not in (1,2): raise RuntimeError(f"robot state {st}")
        if not busy and far<0.1: break
        if not busy and t>2: raise RuntimeError("stopped before the goal")
        if t>25: raise RuntimeError("timeout")
    time.sleep(1); print("ARRIVED",X().round(2).tolist(),"joints",J().round(3).tolist(),"state",S())
except BaseException as e:
    print("ABORT",type(e).__name__,e)
    if sent:
        try: ask(srv.MoveStop,"motion/move_stop",stop_mode=1); print("move_stop sent")
        except Exception as e2: print("move_stop FAILED - PRESS E-STOP",e2)
    sys.exit(1)
finally:
    n.destroy_node()
