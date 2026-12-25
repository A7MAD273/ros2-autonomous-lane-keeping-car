import sys; sys.path.insert(0,'/tmp/v4'); sys.argv=['x']+sys.argv[1:]; EXTRA=eval(sys.argv.pop()) if sys.argv[-1].startswith('dict(') else {}
from m1 import *
B=dict(ratio=1.,accel=2.5,proc=.09,fps=20,cyaw=-2.55,ctilt=2.9,width=.37,dead=.16,lag=.1,calibrate=True,soff=1.3,gnoise=.045,vnoise=.03,kick=.1,length=10.,tmax=22.)
P0=dict(tape_length=10.,finish_overrun=.5,finish_search_window=1.,max_velocity=2.3)
OLD=dict(max_velocity=1.8,heading_lead_model=False,heading_lead=.6,heading_time=.3,careful_error_start=.01,careful_error_full=.03,careful_speed=.5)
def cv(a,b,c,h): return dict(careful_error_start=a,careful_error_full=b,careful_speed=c,heading_time=h)
V={'now':{},'A c25/70 .7 ht.18':cv(.025,.07,.7,.18),'B c25/70 .8 ht.15':cv(.025,.07,.8,.15),'C c30/80 .8 ht.15':cv(.03,.08,.8,.15),'D c20/60 .7 ht.18':cv(.02,.06,.7,.18),
 'slow A':cv(.025,.07,.7,.18),'slow B':cv(.025,.07,.8,.15),'slow D':cv(.02,.06,.7,.18),'c3/8 .9':dict(careful_error_start=.03,careful_error_full=.08,careful_speed=.9),'c4/10 1.0':dict(careful_error_start=.04,careful_error_full=.10,careful_speed=1.0),'c3/8 .9 ht.28':dict(heading_time=.28,careful_error_start=.03,careful_error_full=.08,careful_speed=.9),'c3/8 .9 ht.18':dict(heading_time=.18,careful_error_start=.03,careful_error_full=.08,careful_speed=.9),'old':OLD,'slow servo':{},'slow servo old':OLD,'model lead':dict(heading_lead_model=True),
 'model+careful 4/10':dict(heading_lead_model=True,careful_error_start=.04,careful_error_full=.10,careful_speed=.8),
 'c2/6 .6':dict(heading_lead_model=True,careful_error_start=.02,careful_error_full=.06,careful_speed=.6),
 'c2/8 .6':dict(heading_lead_model=True,careful_error_start=.02,careful_error_full=.08,careful_speed=.6),
 'c3/7 .6 lead1 ht.25':dict(heading_lead_model=True,heading_lead=1.,heading_time=.25,careful_error_start=.03,careful_error_full=.07,careful_speed=.6),
 'c2/6 .6 lead1 ht.22':dict(heading_lead_model=True,heading_lead=1.,heading_time=.22,careful_error_start=.02,careful_error_full=.06,careful_speed=.6),
 'model lead 1+careful':dict(heading_lead_model=True,heading_lead=1.,careful_error_start=.04,careful_error_full=.10,careful_speed=.8)}
def w(a):
    rclpy.ok() or rclpy.init(); (n,v,i),k=a
    log,L=run(**k); fol=[r for r in log if .8<r[1]<8.8]
    y=np.array([r[2] for r in fol])*100; s=np.array([r[4] for r in fol]); st=np.array([r[5] for r in fol])
    return n,v,np.abs(y).max(),np.sqrt((y**2).mean()),s.mean(),s.min(),np.sqrt((np.diff(st)**2).mean()),log[-1][1]-L,log[-1][9]
if __name__=='__main__':
    av=[z for z in sys.argv[1:] if not z.startswith('/')]; names=eval(av[0]); vs=eval(av[1]); B.update(EXTRA)
    jobs=[((n,v,i),dict(dict(B,**(dict(dead=.20,lag=.12,play=3.4,ratio=.92) if 'slow' in n else {})),v=v,seed=i,y0=y,yaw0=a,params=dict(P0,**V[n]))) for n in names for v in vs for i,(y,a) in enumerate([(0.,0.),(.04,3.),(-.04,-4.)])]
    with Pool(4) as p: r=p.map(w,jobs,chunksize=1)
    for n in names:
        for v in vs:
            z=[q[2:] for q in r if q[0]==n and q[1]==v]; m=np.array([q[:6] for q in z])
            print(f"{n:24s} v={v}: max off {m[:,0].max():.1f} rms {m[:,1].mean():.1f} cm | speed mean {m[:,2].mean():.2f} min {m[:,3].min():.2f} | shake {m[:,4].mean():.2f} deg | stop {np.round(m[:,5],2)} {[q[6] for q in z]}",flush=True)
