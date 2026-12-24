import json,os,glob,time,numpy as np,rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from tf2_msgs.msg import TFMessage
from realsense2_camera_msgs.msg import Extrinsics
from scipy.spatial.transform import Rotation as Ro
from paving_flatten.height_map_node import tf_to_matrix
from paving_flatten import height_map as h
rclpy.init(); n=rclpy.create_node("tf_diag"); q=QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE); m=[];x=[]
n.create_subscription(TFMessage,"/tf_static",lambda a,i:m.append((bytes(i.get("publisher_gid",b"")) if isinstance(i,dict) and isinstance(i.get("publisher_gid",b""),(bytes,bytearray)) else str(i)[:0],a)) ,q) if False else n.create_subscription(TFMessage,"/tf_static",lambda a:m.append(a),q)
n.create_subscription(Extrinsics,"/camera/extrinsics/depth_to_color",x.append,q); t=time.time()
while time.time()-t<3: rclpy.spin_once(n,timeout_sec=.1)
for i in n.get_publishers_info_by_topic("/tf_static"): print("publisher",i.node_namespace,i.node_name)
def show(k,T): print(f"{k}: xyz mm {T[:3,3].round(3).tolist()} rot deg {Ro.from_matrix(T[:3,:3]).as_rotvec(degrees=True).round(3).tolist()}")
def chain(tfs,a,b):   # a<-b from one message set
    E={t.child_frame_id:(t.header.frame_id,tf_to_matrix(t.transform)) for t in tfs}
    def up(f):
        T=np.eye(4)
        while f in E: p,X=E[f]; T=X@T; f=p
        return f,T
    ra,A=up(a); rb,B=up(b); return np.linalg.inv(A)@B if ra==rb else None
for i,a in enumerate(m):
    c=[t.child_frame_id for t in a.transforms]; T=chain(a.transforms,"camera_color_optical_frame","camera_depth_optical_frame"); print("message",i,"frames",len(c)); 
    if T is not None: show("   color<-depth",T)
if x: T=np.eye(4); T[:3,:3]=np.array(x[-1].rotation).reshape(3,3).T; T[:3,3]=np.array(x[-1].translation)*1000; show("factory calibration (driver topic, one convention)",T); T[:3,:3]=T[:3,:3].T; show("factory calibration (other convention)",T)
HE=np.load(os.path.expanduser("~/c1_logs/T_gripper2camera.npy"))
for d in sorted(glob.glob(os.path.expanduser("~/c1_logs/one_stroke/*/before"))):
    i=json.load(open(d+"/result.json")); show("used in "+d.split("/")[-2][9:15],np.linalg.inv(h.posx_to_matrix(i["tcp"])@HE)@np.array(i["T_base_cloud"]))
n.destroy_node(); rclpy.shutdown()
