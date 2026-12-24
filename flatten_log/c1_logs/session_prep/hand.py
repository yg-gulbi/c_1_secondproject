"""width: check held width stays near 18.3. open: approved '450' open command, then check. No arm motion."""
import sys,time,numpy as np,rclpy
from onrobot_rg_msgs.srv import SetCommand
from sensor_msgs.msg import JointState
rclpy.init(); n=rclpy.create_node("hand_check"); w=[]
n.create_subscription(JointState,"/onrobot_joint_states",lambda m:w.append(float(2*(np.cos(m.position[0]+.76794)*55-14.4+108.505*np.cos(1.41371))-7.3)),5)
def spin(s):
    t=time.time()
    while time.time()-t<s: rclpy.spin_once(n,timeout_sec=.02)
spin(.6); print("width",round(w[-1],1))
if abs(w[-1]-18.3)>1: sys.exit("held width changed, stopping")
if sys.argv[1]=="open":
    c=n.create_client(SetCommand,"/onrobot/sendCommand"); c.wait_for_service(timeout_sec=5); f=c.call_async(SetCommand.Request(command="450")); rclpy.spin_until_future_complete(n,f,timeout_sec=3)
    if not f.done() or not f.result().success: sys.exit("open failed")
    seen=[]; end=time.time()+6
    while time.time()<end and not (len(seen)>15 and np.ptp(seen[-5:])<.3): spin(.1); seen.append(w[-1])
    print("opened to",round(seen[-1],1))
    if seen[-1]<35: sys.exit("not open enough, stopping")
n.destroy_node(); rclpy.shutdown()
