import rclpy, numpy as np, sys
from grid_map_msgs.msg import GridMap
rclpy.init(); n=rclpy.create_node('tmstat'); got={}
def cb(r):
    def f(m):
        if r in got: return
        a=np.array(m.data[m.layers.index('traversability')].data,np.float32)
        ok=np.isfinite(a); n_=len(a)
        got[r]=f"valid {ok.mean()*100:.0f}% | cost>0.4 {(a[ok]>0.4).mean()*100:.0f}% | median {np.median(a[ok]):.2f} | res {m.info.resolution} L {m.info.length_x}"
    return f
for r in ['rover','rover2','rover3']: n.create_subscription(GridMap,f'/{r}_explore/travel_map',cb(r),1)
import time; t=time.time()
while len(got)<3 and time.time()-t<40: rclpy.spin_once(n,timeout_sec=0.5)
for k,v in sorted(got.items()): print(k,v)
