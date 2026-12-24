import os, json, numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from paving_flatten import gripper, site
from paving_flatten.height_map import posx_to_matrix
from paving_flatten.stroke_node import PICK
D=os.path.expanduser("~/c1_logs/session_prep"); W=os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/")
rclpy.init(); n=Node("prep_proj"); got=[]
n.create_subscription(CameraInfo,"/camera/color/camera_info",got.append,qos_profile_sensor_data)
while not got: rclpy.spin_once(n,timeout_sec=0.5)
K=np.array(got[0].k).reshape(3,3); print(K)
T=posx_to_matrix([367.41449,3.14216,195.54266,72.58147,179.95967,73.10216])@np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy")); Ti=np.linalg.inv(T)
print("camera at base", T[:3,3].round(1))
im=cv2.imread(D+"/view.png")
def px(p):
    c=(Ti@np.array([*p,1.]))[:3]; u=K@c; return (u[:2]/u[2]).round().astype(int)
b=json.load(open(W+"bed_lower.json")); 
for name in ("upper","lower"):
    a=site.load(W+"site.json",name)
    if name=="lower": a=site.register(a,b)
    q=[px([*a.to_base([[u,v]])[0],30]) for u,v in ((0,0),(a.length,0),(a.length,a.width),(0,a.width))]
    print(name,[x.tolist() for x in q]); cv2.polylines(im,[np.array(q)],True,(0,0,255),3); cv2.putText(im,name,tuple(int(v) for v in np.clip(np.mean(q,0),[20,30],[1100,700])),0,1.2,(0,0,255),3)
print("scraper dock px",px([*PICK[:2],50]).tolist())
cv2.imwrite(D+"/view_areas.png",im); n.destroy_node(); rclpy.shutdown()
