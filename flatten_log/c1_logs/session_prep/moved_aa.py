import os,numpy as np,cv2,rclpy
from dsr_msgs2 import srv
D=os.path.expanduser("~/c1_logs/session_prep/"); a,b=(cv2.cvtColor(cv2.imread(D+p+"/color.png"),cv2.COLOR_BGR2GRAY) for p in ("layout_back","layout_after_abort"))
for k,(x0,y0,x1,y1) in {"holder":(742,470,846,644),"left end":(284,264,344,416),"right end":(990,234,1046,326),"screw":(1040,512,1114,586)}.items():
    m=25; r=cv2.matchTemplate(b[y0-m:y1+m,x0-m:x1+m],a[y0:y1,x0:x1],cv2.TM_CCOEFF_NORMED); _,s,_,p=cv2.minMaxLoc(r); print(k,"moved px",(p[0]-m,p[1]-m),"score",round(s,3))
