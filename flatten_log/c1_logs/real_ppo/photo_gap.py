# 낮에 찍은 실제 사진에서 벽과 쥔 날을 찾는지
import json,os,numpy as np,cv2
from paving_flatten import blade,gripper,walkway,site
from paving_flatten.height_map import posx_to_matrix
S=os.path.expanduser('~/c1_logs/session_prep/'); H=np.load(os.path.expanduser('~/c1_logs/T_gripper2camera.npy'))
base=site.load(os.path.expanduser('~/c_1_flatten/flatten_rl/ws_cobot2/src/paving_flatten/config/site.json'),'lower'); area=site.register(base,json.load(open(S+'bed_final2.json')))
print(area)
for d in ('layout_held','layout_above','layout_low','layout_shift','layout_now','layout_after_width'):
    try:
        j=json.load(open(S+d+'/live.json')); im=cv2.imread(S+d+'/color.png'); K=np.array([[909.516,0,654.053],[0,908.819,367.821],[0,0,1]]); tcp=gripper.from_flange(j['flange'])
    except Exception as e: print(d,'읽기 실패',type(e).__name__,e, list(j) if 'j' in dir() else ''); continue
    P=posx_to_matrix(tcp[:6]); f=None
    try: f,w=walkway.find(im,K,P@H,area); print(d,'z %.0f'%tcp[2],'인도',np.round(f.center,2).tolist(),'%.2f도'%f.yaw,{k:(round(v,2) if isinstance(v,float) else v) for k,v in w.items() if np.isscalar(v)})
    except Exception as e: print(d,'벽:',type(e).__name__,e)
    if d!='layout_held': continue
    try: t,e=blade.find(im,K,H); print('   날끝',np.round(t,2).tolist(),{k:(round(float(v),2)) for k,v in e.items() if np.isscalar(v)}); f is not None and f is not None and cv2.imwrite('held_gap.png',blade.show(im,K,H,P,f or area,t,e)); print('   간격',np.round(blade.gaps(t,P,f),2).tolist())
    except Exception as e: print('   날:',type(e).__name__,e)
