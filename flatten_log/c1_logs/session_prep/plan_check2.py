import json,sys,os,numpy as np,rclpy
from paving_flatten import sand_sim as sim,site
from dsr_msgs2 import srv
O=sys.argv[1]; P=json.load(open(O+"/plan.json")); a=P["act"]; S=os.path.expanduser("~/c1_logs/session_prep/"); base=site.load(os.path.expanduser("~/c_1_flatten/c_1_secondproject/ws_cobot2/src/paving_flatten/config/site.json"),"lower"); B=lambda f:site.register(base,json.load(open(S+f))); f=B("bed_final2.json"); g=B("layout_now/bed_photo.json")
t=np.radians(a[4]); d,q=np.array([np.sin(t),np.cos(t)]),np.array([np.cos(t),-np.sin(t)]); c=np.array([np.array(e)+s*37.5*d+r*2.5*q for e in (a[:2],a[2:4]) for s in (-1,1) for r in (-1,1)])
for n,ar in (("used bed",f),("if photo bed is true",g)):
    l=ar.to_local(np.c_[f.to_base(c),np.zeros(len(c))])[:,:2]; print(n,"clearance mm near",l[:,1].min().round(1),"far",(ar.width-l[:,1].max()).round(1),"left",l[:,0].min().round(1),"right",(ar.length-l[:,0].max()).round(1))
rclpy.init(); n=rclpy.create_node("ik3"); k=n.create_client(srv.Ikin,"/dsr01/dsr_controller2/motion/ikin"); k.wait_for_service(timeout_sec=5); A,E=map(np.array,P["gripper_poses"]); ok=[]
for z in (0,130):
    for w in np.linspace(0,1,6):
        r=k.call_async(srv.Ikin.Request(pos=(A+w*(E-A)+[0,0,z,0,0,0]).tolist(),sol_space=2,ref=0)); rclpy.spin_until_future_complete(n,r,timeout_sec=5); ok.append((r.result().success,r.result().conv_posj[5]))
print("reachable",all(o[0] for o in ok),"joint6",round(min(o[1] for o in ok),1),round(max(o[1] for o in ok),1)); print("push mL",round(P["push_mL"],1),"lowest blade",round(P["lowest_blade"],1)); print("gripper",np.round(P["gripper_poses"],1).tolist())
