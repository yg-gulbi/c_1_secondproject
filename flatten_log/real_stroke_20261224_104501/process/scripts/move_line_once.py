"""One approved straight move. args: x y z a b c speed. Checks the start pose, watches force, stops on any fault, never retries."""
import sys,time,signal,numpy as np,rclpy
from rclpy.signals import SignalHandlerOptions
from dsr_msgs2 import srv
from paving_flatten.stroke_node import gap, FORCE
start=np.array([float(v) for v in sys.argv[1].split(",")]); goal=[float(v) for v in sys.argv[2].split(",")]; speed=float(sys.argv[3])
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
for s in (signal.SIGINT,signal.SIGTERM): signal.signal(s,signal.default_int_handler)
n=rclpy.create_node("move_once"); R="/dsr01/dsr_controller2/"; C={}; sent=False; code=0
def ask(t,p,**k):
    c=C.get(p) or C.setdefault(p,n.create_client(t,R+p))
    if not c.wait_for_service(timeout_sec=5): raise RuntimeError("no service "+p)
    f=c.call_async(t.Request(**k)); rclpy.spin_until_future_complete(n,f,timeout_sec=2)
    if not f.done() or not f.result().success: raise RuntimeError("failed/no answer "+p)
    return f.result()
X=lambda: list(ask(srv.GetCurrentPosx,"aux_control/get_current_posx").task_pos_info[0].data[:6]); W=lambda: np.array(ask(srv.GetToolForce,"aux_control/get_tool_force").tool_force[:3]); S=lambda: ask(srv.GetRobotState,"system/get_robot_state").robot_state
try:
    x=X(); tcp=ask(srv.GetCurrentTcp,"tcp/get_current_tcp").info; mode=ask(srv.GetRobotMode,"system/get_robot_mode").robot_mode; st=S(); f0=W(); print("pre",tcp,mode,st,np.round(x,2).tolist(),"force",f0.round(1))
    if tcp!="GripperDA_v1" or mode!=1 or st!=1 or np.linalg.norm(np.array(x[:3])-start)>1: raise RuntimeError("precheck differs, not moving")
    far,turn=gap(x,goal); limit=5+2*max(far/speed,turn/20); print(f"distance {far:.1f} mm turn {turn:.1f} deg"); sent=True; t0=time.monotonic(); big=0
    ask(srv.MoveLine,"motion/move_line",pos=goal,vel=[speed,20.0],acc=[2*speed,40.0],sync_type=1)
    while True:
        busy=ask(srv.CheckMotion,"motion/check_motion").status; x=X(); f=np.linalg.norm(W()-f0); big=max(big,f); far,turn=gap(x,goal); t=time.monotonic()-t0
        if f>FORCE: raise RuntimeError(f"force changed {f:.1f} N at {np.round(x,1).tolist()}")
        if S() not in (1,2): raise RuntimeError("robot state changed")
        if not busy and far<1 and turn<1: break
        if t>limit: raise RuntimeError(f"not arrived, {far:.1f} mm {turn:.1f} deg left")
        time.sleep(.03)
    print(f"ARRIVED {t:.1f}s",np.round(X(),2).tolist(),"max force change",round(big,1),"N state",S())
except BaseException as e:
    code=1; print("ABORT",type(e).__name__,e)
    if sent:
        try: ask(srv.MoveStop,"motion/move_stop",stop_mode=1); print("move_stop sent")
        except Exception as e2: print("move_stop FAILED - PRESS E-STOP",e2)
n.destroy_node(); rclpy.shutdown(); sys.exit(code)
