"""One approved gripper close. Reports width and force; no motion of the arm, no retry."""
import sys,time,numpy as np,rclpy
from dsr_msgs2 import srv
from onrobot_rg_msgs.srv import SetCommand
from sensor_msgs.msg import JointState
from paving_flatten.stroke_node import HELD
rclpy.init(); n=rclpy.create_node("grip_once"); w=[]
n.create_subscription(JointState,"/onrobot_joint_states",lambda m:w.append(float(2*(np.cos(m.position[0]+.76794)*55-14.4+108.505*np.cos(1.41371))-7.3)),5)
def call(t,p,**k):
    c=n.create_client(t,p); 
    if not c.wait_for_service(timeout_sec=5): sys.exit("no service "+p)
    f=c.call_async(t.Request(**k)); rclpy.spin_until_future_complete(n,f,timeout_sec=3)
    if not f.done() or not f.result().success: sys.exit("failed "+p)
    return f.result()
R="/dsr01/dsr_controller2/"; X=lambda: np.round(call(srv.GetCurrentPosx,R+"aux_control/get_current_posx").task_pos_info[0].data[:6],2); W=lambda: np.array(call(srv.GetToolForce,R+"aux_control/get_tool_force").tool_force[:3])
x=X(); f0=W(); t=time.time()
while time.time()-t<.5: rclpy.spin_once(n,timeout_sec=.05)
if not w or w[-1]<40 or abs(x[2]-55.92)>1: sys.exit(f"precheck differs, not closing: width {w[-1:]} pose {x}")
print("before width",round(w[-1],1),"pose",x.tolist(),"force",f0.round(1)); call(SetCommand,"/onrobot/sendCommand",command="c"); seen=[]; end=time.time()+6
while time.time()<end and not (len(seen)>15 and np.ptp(seen[-5:])<.3):
    t=time.time()
    while time.time()-t<.1: rclpy.spin_once(n,timeout_sec=.02)
    seen.append(w[-1])
f=W(); ok=abs(seen[-1]-HELD)<=2; print("widths",np.round(seen,1).tolist()); print("GRIP OK" if ok else "GRIP NOT OK","width",round(seen[-1],1),"expected",HELD,"force change N",round(float(np.linalg.norm(f-f0)),1),"force",f.round(1),"pose",X().tolist(),"state",call(srv.GetRobotState,R+"system/get_robot_state").robot_state)
n.destroy_node(); rclpy.shutdown(); sys.exit(0 if ok else 1)
