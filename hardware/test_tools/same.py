"""Driving must be the same as the installed version until the tapes end."""
from m1 import *
import sys,pickle
B=dict(ratio=1.,accel=2.5,proc=.067,fps=27,cyaw=-2.55,ctilt=2.9,width=.38,dead=.16,lag=.1,calibrate=True,soff=1.3,gnoise=.015,kick=.1,length=9.,tmax=9.)
P=dict(tape_length=10.,finish_overrun=.5,finish_search_window=1.,heading_lead=.6)
def w(a): 
    rclpy.ok() or rclpy.init(); return run(**dict(B,params=P,**a))[0]
if __name__=='__main__':
    with Pool(4) as p: r=p.map(w,[dict(v=v,seed=i,y0=y,yaw0=a) for v in (.3,1.5) for i,(y,a) in enumerate([(0.,0.),(.05,3.),(-.05,-4.)])])
    f='/tmp/v4/same_%s.pkl'%('old' if len(sys.argv)>1 else 'new'); pickle.dump(r,open(f,'wb'))
