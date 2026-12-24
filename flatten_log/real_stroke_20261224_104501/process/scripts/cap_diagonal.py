"""Read-only capture: flange pose, colour, aligned depth."""
import os, time, json, numpy as np, cv2, rclpy
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import Image
from dsr_msgs2.srv import GetCurrentToolFlangePosx
D=os.path.expanduser("~/c1_logs/session_prep/layout_after_diagonal/"); os.makedirs(D,exist_ok=True)
rclpy.init(); n=rclpy.create_node("prep_capture"); c=n.create_client(GetCurrentToolFlangePosx,"/dsr01/dsr_controller2/aux_control/get_current_tool_flange_posx"); assert c.wait_for_service(timeout_sec=5)
f=c.call_async(GetCurrentToolFlangePosx.Request(ref=0)); rclpy.spin_until_future_complete(n,f,timeout_sec=5); C=[];Z=[]
n.create_subscription(Image,"/camera/color/image_raw",C.append,Q); n.create_subscription(Image,"/camera/aligned_depth_to_color/image_raw",Z.append,Q)
t=time.time()
while (len(C)<10 or len(Z)<12) and time.time()-t<20: rclpy.spin_once(n,timeout_sec=.2)
im=np.mean([np.frombuffer(m.data,np.uint8).reshape(720,1280,3) for m in C[:10]],0).astype(np.uint8)
cv2.imwrite(D+"color.png",im[...,::-1] if C[0].encoding=="rgb8" else im); np.savez_compressed(D+"depth.npz",depth=np.stack([np.frombuffer(m.data,np.uint16).reshape(720,1280) for m in Z[:12]]))
json.dump({"flange":list(f.result().pos),"time":time.strftime("%F %T")},open(D+"live.json","w")); print("captured",len(C),len(Z),list(f.result().pos)); n.destroy_node(); rclpy.shutdown()
