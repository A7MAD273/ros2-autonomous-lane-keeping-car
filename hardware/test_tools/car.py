"""Closed loop: the real v4g nodes' code (LaneVision, EKF, driver) + a model of the real car."""
import time, sys, math, random, yaml, json, time
from collections import deque
import numpy as np, cv2
PKG=sys.argv[1] if len(sys.argv)>1 and sys.argv[1].startswith('/') else '/tmp/v4/src/amr_ackermann_sim'
sys.path.insert(0,PKG+'/scripts')
import rclpy
from rclpy.parameter import Parameter
from builtin_interfaces.msg import Time as TMsg
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32, Float64MultiArray, Bool
from geometry_msgs.msg import Vector3Stamped, Vector3
import autonomous_driver as AD, ekf_localization as EK, lane_detector as LD
cv2.setNumThreads(1)
D=math.radians
def load(extra={},hw='/tmp/v4/hardware.yaml'):
    p=yaml.safe_load(open(PKG+'/config/parameters.yaml'))['/**']['ros__parameters']
    if hw: p.update(yaml.safe_load(open(hw))['/**']['ros__parameters'])
    p.update(extra); return p
def stamp(t): return TMsg(sec=int(t),nanosec=int((t-int(t))*1e9))
class Camera:
    def __init__(s,p,yaw,tilt,roll,side=0.0,k1=0.0):
        W,H=320,240; f=W/2/math.tan(D(p['camera_hfov_deg'])/2)
        u,v=np.meshgrid((np.arange(W)-(W-1)/2)/f,(np.arange(H)-(H-1)/2)/f)
        # picture point -> straight ray (inverse of the Brown model, one step)
        r2=u*u+v*v; u,v=u/(1+k1*r2),v/(1+k1*r2)
        cr,sr=math.cos(roll),math.sin(roll); u,v=cr*u-sr*v,sr*u+cr*v
        pt=D(p['camera_pitch_deg'])+tilt; c,sn=math.cos(pt),math.sin(pt)
        rx,ry,rz=c-sn*v,-u,-sn-c*v
        t=np.where(rz<-1e-3,p['camera_height']/np.maximum(-rz,1e-3),np.nan)
        cy,sy=math.cos(yaw),math.sin(yaw)
        camx=p['wheelbase']+p['front_overhang']+p['camera_ahead_of_bumper']
        s.x=(camx+t*(rx*cy-ry*sy)).astype(np.float32); s.y=(t*(rx*sy+ry*cy)+side).astype(np.float32)
        s.rng=np.random.default_rng(0)
        s.noise=s.rng.normal(0,3,(H,W)).astype(np.float32)
    def shot(s,X,Y,th,w,length,tapes=2,fade=None):
        c,sn=math.cos(th),math.sin(th)
        gx=X+c*s.x-sn*s.y; gy=Y+sn*s.x+c*s.y
        img=np.full(gx.shape,165,np.float32)+np.roll(s.noise,s.rng.integers(0,400),1)
        with np.errstate(invalid='ignore'):
            lines=[w/2,-w/2]+([3*w/2] if tapes==3 else [])
            on=np.zeros(gx.shape,bool)
            for l in lines: on|=np.abs(gy-l)<0.0095
            on&=(gx<length)&(gx>-0.5)
            grout=(np.abs(np.mod(gx,0.4)-0.2)<0.002)|(np.abs(np.mod(gy+0.05,0.4)-0.2)<0.002)
        img[grout]=140; img[on]=35 if fade is None else (35+130*np.clip((s.x-fade[0])/(fade[1]-fade[0]),0,1))[on]; img[~np.isfinite(gx)]=120
        img=cv2.GaussianBlur(img,(3,3),0)
        return np.clip(img,0,255).astype(np.uint8)
def run(v=.3,x0=0,y0=0.0,yaw0=0.0,width=.40,length=3.5,dead=.12,lag=.15,play=2.4,soff=-.7,ratio=.88,
        cyaw=1.3,ctilt=0.,croll=0.,fps=20,proc=.13,late=0.,accel=3.,seed=0,params={},cal=None,tmax=60,verbose=0,
        hw='/tmp/v4/hardware.yaml',servo_dead=.0,node=None,k1=0.,gnoise=.004,mountside=0.,calibrate=False,calpose=(0.,0.),wob=0.,vnoise=.006,look=None,kick=0.,fade=None,drop=0.):
    """length: tape end in front of the start bumper line. proc: image stamp -> lane result"""
    R=random.Random(seed); np.random.seed(seed)
    P=load(params,hw)
    ov=[Parameter(k,value=x) for k,x in P.items() if x is not None and not (isinstance(x,list) and not x)]
    def mk(cls):
        import rclpy.node as rn
        o=rn.Node.__init__
        def init(self,name,**k): o(self,name,parameter_overrides=ov,start_parameter_services=False,enable_rosout=False,**k)
        rn.Node.__init__=init
        try: return cls()
        finally: rn.Node.__init__=o
    drv=mk(AD.AutonomousDriver); ekf=mk(EK.EkfLocalization)
    if not verbose:
        from rclpy.logging import LoggingSeverity
        drv.get_logger().set_level(LoggingSeverity.WARN); ekf.get_logger().set_level(LoggingSeverity.WARN)
    out={}
    class Pub:
        def __init__(s,n): s.n=n
        def publish(s,m): out[s.n]=m
    drv.vel_pub,drv.steer_pub,drv.offset_pub,drv.yaw_pub,drv.state_pub=(Pub(n) for n in ('v','s','off','cy','st'))
    class E:
        def publish(s,m): drv.on_ekf(m); out['odom']=m
    ekf.odom_pub=E(); ekf.tf=None
    lp={n:float(P[n]) for n in LDN}; lp['lane_downscale']=1.0
    vis=LD.LaneVision(lp,calibration=cal)
    cam=Camera(P,D(cyaw),D(ctilt),D(croll),mountside,k1)
    if calibrate:
        got=[]
        for _ in range(12):
            vis.process(cam.shot(0,calpose[0],D(calpose[1]),width,9),0.)
            got.append([vis.unit_line(l) if l in vis.rows else None for l in vis.prev])
        cal=[[float(np.median([g[j][i] for g in got if g[j]])) for i in range(2)] for j in range(2)]
        vis=LD.LaneVision(lp,calibration=cal)
    turns=deque(maxlen=int(P['camera_gyro_history']))
    X,Y,th=x0,y0,D(yaw0); V=0.0; servo=wh=0.0; wreal=0.
    dt=.005; t=1.0; k=0; cq=deque(); imgq=[]; hist=[]; nextcam=t; Vm=0.
    half=D(play)/2
    ndrop=0; tk=None; log=[]; started=False; done=None; busy=0
    # state 0..1 s: still
    cmdv=cmds=0.0; vq=deque()
    xbump=P['wheelbase']+P['front_overhang']; Lend=x0+xbump+P['start_line_gap']+length
    while t<tmax:
        if not started and t>1.5:
            drv.on_speeds(Float64MultiArray(data=[v,v])); vis=LD.LaneVision(lp,calibration=cal)
            drv.on_start(Int32(data=1)); started=True; t0=t
        # plant 200 Hz
        while cq and cq[0][0]<=t: _,cmdv,cmds=cq.popleft()
        servo+=(cmds-servo)*dt/lag
        wh=min(max(wh,servo-half),servo+half)
        Vt=cmdv; dv=max(-accel*dt,min(accel*dt,(Vt-V)*dt/.05)); V+=dv
        ang=ratio*wh+D(soff)
        wreal=V*math.tan(ang)/P['wheelbase']
        if started and V>.01 and tk is None: tk=t
        if tk and t-tk<.35: wreal+=kick
        th+=wreal*dt; X+=V*math.cos(th)*dt; Y+=V*math.sin(th)*dt
        if k%2==0:   # telemetry 100 Hz
            m=Odometry(); m.header.stamp=stamp(t); m.twist.twist.linear.x=V+R.gauss(0,vnoise); m.twist.twist.angular.z=wreal
            i=Imu(); i.header.stamp=stamp(t); i.angular_velocity.z=wreal+R.gauss(0,gnoise)
            ekf.on_imu(i); drv.on_wheel(m); ekf.on_odom(m)
            o=out['odom']; q=o.pose.pose.orientation; turns.append((t,2*math.atan2(q.z,q.w)))
        if t>=nextcam:
            nextcam+=1/fps
            hist.append((X,Y,th)); imgq.append((t+proc*R.uniform(.9,1.2),t,cam.shot(*hist[max(0,len(hist)-1-round(late*fps))],width,Lend,fade=fade)))
        while imgq and imgq[0][0]<=t:
            _,ts,img=imgq.pop(0)
            before,now=(min(turns,key=lambda a:abs(a[0]-b))[1] for b in (ts-lp['lane_late_error'],ts)) if turns else (0,0)
            res,_=vis.process(img,ts,(now,AD.wrap(now-before)))
            if drop and R.random()<drop: ndrop=4
            if ndrop>0: ndrop-=1; res=None; vis.end=None
            drv.on_lane_valid(Bool(data=res is not None))
            if res is not None:
                drv.on_mount(Vector3(x=float(vis.change[0]),y=float(vis.change[1])))
                m=Vector3Stamped(); m.header.stamp=stamp(ts); m.vector.x,m.vector.y,m.vector.z=float(res[0]),float(res[1]),float(vis.lane_width()); drv.on_lane(m)
            if vis.end is not None:
                m=Vector3Stamped(); m.header.stamp=stamp(ts); m.vector.x,m.vector.y,m.vector.z=float(vis.end[0]),float(vis.end[1]),float(res[0]); drv.on_tape_end(m)
        if k%4==0:
            drv.control(); cq.append((t+dead,out['v'].data,out['s'].data))
            if started: log.append((t-t0,X-x0,Y,math.degrees(th),V,math.degrees(out['s'].data),math.degrees(ang),math.degrees(out['off'].data),math.degrees(out['cy'].data),drv.state,math.degrees(vis.horizon.pitch-vis.design_pitch),math.degrees(vis.horizon.roll),drv.steering.best,100*vis.lane_width() if vis.ready else 0,math.degrees(drv.yaw_rate)))
            if started and drv.state=='DONE' and V<.005: done=t; break
        t+=dt;k+=1
    drv.destroy_node(); ekf.destroy_node()
    return log,Lend-x0-xbump
import inspect,re
src=inspect.getsource(LD.main); LDN=re.findall(r"'(\w+)'",src[src.index('NAMES'):src.index(']')])
def summary(log,L):
    fol=[r for r in log if r[1]<L-xb(L)] or log
    a=np.array([[r[1],r[2],r[3],r[5],r[4]] for r in fol]); 
    Xf=log[-1][1]
    half=a[a[:,0]>.5*a[-1,0]]
    front=a[:,1]+.31*np.sin(np.radians(a[:,2]))
    last=a[np.abs(a[:,1])>.025]
    return dict(max=100*np.abs(a[:,1]).max(),front=100*np.abs(front).max(),mean2=100*half[:,1].mean(),max2=100*np.abs(half[:,1]).max(),settle=last[-1,0] if len(last) else 0,std=np.std(half[:,3]),jit=float(np.sqrt(np.mean(np.diff(half[:,3])**2))),offj=float(np.std([r[7] for r in log if r[1]>.3])),roll=max((r[11] for r in log),key=abs),wid=max((r[13] for r in log if r[13]),key=lambda w:abs(w-38)),T=log[-1][0],end=log[-1][9],stop=Xf-L,vmean=half[:,4].mean())
def xb(L): return 0.0
def show(name,rs):
    ks=['max','front','mean2','max2','settle','std','jit','offj','stop']
    print(f'{name:34s}',' '.join(f"{k} {np.median([r[k] for r in rs]):+.1f}/{max(rs,key=lambda r:abs(r[k]))[k]:+.1f}" for k in ks),flush=True)
