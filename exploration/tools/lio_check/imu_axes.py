import sys; sys.path.insert(0,"/home/hogyun2/research_ws/SKiD-SLAMpp/wt_m3h/exploration/tools/lio_check")
import numpy as np
from lio_common import *
bag,r=sys.argv[1:3]
gt=load_gt(bag,r); tg,R=gt["t"],gt["R"]
ti,A,W=load_imu(bag,r); ok,_,Ri=interp_pose(tg,gt["p"],R,ti); ti,W=ti[ok],W[ok]
# integrate whole bag in 10 s windows, report world-frame error vector (deg) per window
for s in np.arange(ti[0],ti[-1]-10,10):
    i0=np.searchsorted(ti,s); i1=np.searchsorted(ti,s+10); Rc=Ri[i0].copy()
    for k in range(i0,i1): Rc=Rc@exp_so3(W[k+1]*(ti[k+1]-ti[k]))
    e=np.degrees(Ri[i1]@log_so3(Ri[i1].T@Rc))
    yawchg=np.degrees(np.angle(np.exp(1j*(yaw_of(Ri[i1])-yaw_of(Ri[i0])))))
    print("t%5.0f err world xyz %s deg | GT yaw change %.1f | roll/pitch at end %.1f %.1f"%(s-ti[0],np.round(e,2),yawchg,np.degrees(np.arctan2(Ri[i1][2,1],Ri[i1][2,2])),np.degrees(-np.arcsin(Ri[i1][2,0]))))
