import os,numpy as np,cv2,rclpy
from dsr_msgs2 import srv
D=os.path.expanduser("~/c1_logs/session_prep/"); a,b=(cv2.cvtColor(cv2.imread(D+p+"/color.png"),cv2.COLOR_BGR2GRAY) for p in ("layout_now","layout_pre"))
for k,(x0,y0,x1,y1) in {"holder":(742,470,846,644),"left end":(284,264,344,416),"right end":(990,234,1046,326),"screw":(1040,512,1114,586)}.items():
    m=25; r=cv2.matchTemplate(b[y0-m:y1+m,x0-m:x1+m],a[y0:y1,x0:x1],cv2.TM_CCOEFF_NORMED); _,s,_,p=cv2.minMaxLoc(r); print(k,"moved px",(p[0]-m,p[1]-m),"score",round(s,3))
rclpy.init(); n=rclpy.create_node("prep_ik"); R="/dsr01/dsr_controller2/"
def ask(t,p,**k):
    c=n.create_client(t,R+p); assert c.wait_for_service(timeout_sec=5); f=c.call_async(t.Request(**k)); rclpy.spin_until_future_complete(n,f,timeout_sec=5); return f.result()
sol=ask(srv.GetCurrentSolutionSpace,"aux_control/get_current_solution_space").sol_space; j=np.array(ask(srv.GetCurrentPosj,"aux_control/get_current_posj").pos); print("sol",sol,"now",j.round(2))
for z in (182.,125.92,85.92,55.92):
    g=[573.25,-226.8,z,170.6,179.02,82.32]; r=ask(srv.Ikin,"motion/ikin",pos=g,sol_space=sol,ref=0); q=np.array(r.conv_posj); f=ask(srv.Fkin,"motion/fkin",pos=q.tolist(),ref=0); print(z,"ok",r.success,q.round(1).tolist(),"back",np.round(f.conv_posx,1).tolist())
n.destroy_node(); rclpy.shutdown()
