"""Task 1 with the new driver against the installed one: same numbers? argv: /package  tag"""
import sys; tag=sys.argv[2]; sys.argv=sys.argv[:2]; sys.path.insert(0,'/tmp/v4')
from m1 import *; import pickle
B=dict(ratio=1.,accel=2.5,proc=.15,fps=15,cyaw=-2.55,ctilt=2.9,width=.37,dead=.16,lag=.1,calibrate=True,soff=1.3,gnoise=.045,vnoise=.03,length=10.,tmax=14.,hw='/tmp/v4/us/hw_t1.yaml' if tag=='old' else '/tmp/v4/us/hw_t1.yaml')
rclpy.init(); r=[run(v=v,seed=i,y0=y,yaw0=a,params=dict(tape_length=10.,finish_overrun=.5),**B)[0] for i,(v,y,a) in enumerate([(1.,0.,0.),(2.,.03,2.)])]
pickle.dump(r,open('/tmp/v4/us/same_%s.pkl'%tag,'wb'))
