"""Read-only: forward kinematics along the joint path from the current pose to the photo pose."""
import numpy as np, rclpy
from dsr_msgs2 import srv
from rclpy.node import Node
rclpy.init(); n=Node("prep_path"); R="/dsr01/dsr_controller2/"
def ask(kind,path,**kw):
    c=n.create_client(kind,R+path)
    if not c.wait_for_service(timeout_sec=5): raise SystemExit("no service "+path)
    f=c.call_async(kind.Request(**kw)); rclpy.spin_until_future_complete(n,f,timeout_sec=5)
    if not f.done(): raise SystemExit("no answer "+path)
    return f.result()
print("tcp",ask(srv.GetCurrentTcp,"tcp/get_current_tcp").info,"mode",ask(srv.GetRobotMode,"system/get_robot_mode").robot_mode,"state",ask(srv.GetRobotState,"system/get_robot_state").robot_state,"motion",ask(srv.CheckMotion,"motion/check_motion").status)
a=np.array(ask(srv.GetCurrentPosj,"aux_control/get_current_posj").pos); b=np.array([-21.386,37.004,26.924,.307,116.135,-21.147])
print("now joints",a.round(3),"max joint travel deg",np.abs(b-a).max().round(1))
P=[]
for s in np.linspace(0,1,41):
    r=ask(srv.Fkin,"motion/fkin",pos=[float(v) for v in a+s*(b-a)],ref=0); assert r.success; P.append(list(r.conv_posx))
P=np.array(P); print("start",P[0].round(1)); print("end",P[-1].round(1)); print("lowest TCP z",P[:,2].min().round(1)); print("path xyz",P[::5,:3].round(0).tolist())
n.destroy_node(); rclpy.shutdown()
