"""The first 2.5 m of a run started off centre, hard acceleration, few pictures. argv: /package jobs"""
import sys; sys.path.insert(0,'/tmp/v4'); J=eval(sys.argv[2]); sys.argv=sys.argv[:2]
from m1 import *
B=dict(ratio=1.,proc=.15,fps=14,gap=.5,cyaw=-2.55,ctilt=2.9,width=.37,dead=.16,lag=.1,calibrate=True,soff=1.3,gnoise=.045,vnoise=.03,length=10.,hw='/tmp/v4/us/hw_t1.yaml',accel=3.5,noise=0) if 0 else dict(ratio=1.,proc=.15,fps=14,gap=.5,cyaw=-2.55,ctilt=2.9,width=.37,dead=.16,lag=.1,calibrate=True,soff=1.3,gnoise=.045,vnoise=.03,length=10.,hw='/tmp/v4/us/hw_t1.yaml')
def w(a):
    rclpy.ok() or rclpy.init(); name,v,ex,pl,(y,yaw,s)=a
    log,L=run(v=v,seed=s,y0=y,yaw0=yaw,tmax=12.,params=dict(tape_length=10.,finish_overrun=.5,**ex),**dict(B,**pl))
    a1=[r for r in log if .1<r[1]<3.]; a2=[r for r in log if 3.<=r[1]<9.]; st=np.array([r[5] for r in a2]); sp=np.array([r[4] for r in log if .3<r[1]<9.5])
    return name,v,100*max(np.sign(-y or 1)*r[2] for r in a1),100*max(abs(r[2]) for r in a2),sp.mean(),np.sqrt((np.diff(st)**2).mean())
if __name__=='__main__':
    jobs=[(n,v,e,p,s) for n,v,e,p in J for s in ((.053,0.,1),(.03,0.,2),(.045,1.,3),(.01,0.,4))]
    with Pool(4) as p: r=p.map(w,jobs,chunksize=1)
    for n,v,_,_ in J:
        m=np.array([q[2:] for q in r if q[0]==n and q[1]==v]); print(f"{n:18s} v={v}: overshoot at the start {np.round(m[:,0],1)} later {np.round(m[:,1],1)} cm | mean {m[:,2].mean():.2f} m/s shake {m[:,3].mean():.2f}")
