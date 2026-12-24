"""읽기 전용: 조회 서비스와 압축 깊이 영상 몇 장만 받는다. 로봇 명령 없음."""
import json, os, sys, time
import cv2, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import CameraInfo, CompressedImage
from dsr_msgs2.srv import GetCurrentPosx, GetCurrentToolFlangePosx, GetCurrentTcp, GetCurrentTool, GetRobotMode, GetRobotState
D=os.environ['D']; N=8
rclpy.init(); n=rclpy.create_node('flatten_live_check'); B='/dsr01/dsr_controller2/'
def call(t,name,**k):
    c=n.create_client(t,B+name)
    if not c.wait_for_service(timeout_sec=8): return None
    f=c.call_async(t.Request(**k)); rclpy.spin_until_future_complete(n,f,timeout_sec=5); return f.result()
def pose():
    r=call(GetCurrentPosx,'aux_control/get_current_posx',ref=0); return list(r.task_pos_info[0].data) if r else None
out={'start':time.strftime('%F %T'),'posx_before':pose()}
r=call(GetCurrentToolFlangePosx,'aux_control/get_current_tool_flange_posx',ref=0); out['flange']=list(r.pos) if r else None
r=call(GetCurrentTcp,'tcp/get_current_tcp'); out['tcp']=r.info if r else None
r=call(GetCurrentTool,'tool/get_current_tool'); out['tool']=r.info if r else None
r=call(GetRobotMode,'system/get_robot_mode'); out['mode']=r.robot_mode if r else None
r=call(GetRobotState,'system/get_robot_state'); out['state']=r.robot_state if r else None
print(json.dumps(out,ensure_ascii=False,indent=1),flush=True)
info=[];fr=[]
s1=n.create_subscription(CameraInfo,'/camera/aligned_depth_to_color/camera_info',info.append,Q)
s2=n.create_subscription(CompressedImage,'/camera/aligned_depth_to_color/image_raw/compressedDepth',lambda m:fr.append(m) if len(fr)<N else None,Q)
t=time.time()
while (len(fr)<N or not info) and time.time()-t<20: rclpy.spin_once(n,timeout_sec=.2)
n.destroy_subscription(s2); n.destroy_subscription(s1)
out['posx_after']=pose(); out['frames']=len(fr); out['seconds']=time.time()-t
if info: out['info']={'frame':info[0].header.frame_id,'size':[info[0].width,info[0].height],'k':list(info[0].k),'d':list(info[0].d)}
z=[]
for m in fr:
    b=bytes(m.data); i=b.find(b'\x89PNG'); a=cv2.imdecode(np.frombuffer(b[i:],np.uint8),cv2.IMREAD_UNCHANGED); z.append(a)
if fr: out['format']=fr[0].format; out['stamps']=[m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for m in fr]; out['depth_dtype']=str(z[0].dtype); out['valid_ratio']=float(np.mean([ (a>0).mean() for a in z])); np.savez_compressed(D+'/depth.npz',depth=np.array(z))
json.dump(out,open(D+'/live.json','w'),ensure_ascii=False,indent=1); print(json.dumps(out,ensure_ascii=False),flush=True)
