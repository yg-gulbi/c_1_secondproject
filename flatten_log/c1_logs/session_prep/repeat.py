import sys,json,os,itertools,numpy as np
from scipy.ndimage import uniform_filter
ds=sys.argv[1:]; Z=[np.load(d+"/before/map.npz")["plan_z"] for d in ds]; S=[json.load(open(d+"/before/result.json"))["bed_shift"] for d in ds]
R={"runs":ds,"bed_shift":S,"bed_shift_range":np.ptp(S,0).round(2).tolist(),"pairs":[]}
for i,j in itertools.combinations(range(len(Z)),2):
    e=Z[i]-Z[j]; b=uniform_filter(e,12)[6:-6,6:-6]; R["pairs"].append({"pair":[i+1,j+1],"cell_mean_abs":float(abs(e).mean()),"cell_rms":float(np.sqrt((e**2).mean())),"cell_max":float(abs(e).max()),"block24_mean_abs":float(abs(b).mean()),"block24_max":float(abs(b).max()),"mean_height_diff":float(e.mean()),"volume_mL":float(e.sum()*4/1000)})
print(json.dumps(R,indent=1)); json.dump(R,open(os.path.expanduser("~/c1_logs/session_prep/repeatability.json"),"w"),indent=1)
