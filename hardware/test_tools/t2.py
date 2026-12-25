"""Task 2 in the closed loop: 3 tapes, boxes in the picture (ray cast), ultrasonic with walls and floor edges."""
import os, sys, math, random, inspect, re
import numpy as np, cv2
from collections import deque
sys.path.insert(0,'/tmp/v4')
import car as C
from car import *
import obstacle_detector as OD
class Cam2(Camera):
    def __init__(s,p,yaw,tilt,roll,side=0.):
        Camera.__init__(s,p,yaw,tilt,roll,side)
        W,H=320,240; f=W/2/math.tan(D(p['camera_hfov_deg'])/2)
        u,v=np.meshgrid((np.arange(W)-(W-1)/2)/f,(np.arange(H)-(H-1)/2)/f)
        cr,sr=math.cos(roll),math.sin(roll); u,v=cr*u-sr*v,sr*u+cr*v
        pt=D(p['camera_pitch_deg'])+tilt; c,sn=math.cos(pt),math.sin(pt)
        rx,ry,rz=c-sn*v,-u,-sn-c*v; cy,sy=math.cos(yaw),math.sin(yaw)
        s.dx,s.dy,s.dz=rx*cy-ry*sy,rx*sy+ry*cy,rz; s.h=p['camera_height']; s.side=side
        s.cx=p['wheelbase']+p['front_overhang']+p['camera_ahead_of_bumper']
    def shot2(s,X,Y,th,w,length,boxes):
        img=s.shot(X,Y,th,w,length,tapes=3).astype(np.float32)
        ct,st=math.cos(th),math.sin(th); ox=X+ct*s.cx-st*s.side; oy=Y+st*s.cx+ct*s.side
        dx,dy=ct*s.dx-st*s.dy,st*s.dx+ct*s.dy
        best=np.full(img.shape,np.inf)
        for bx,by,yaw,size,hgt in boxes:
            c,n=math.cos(yaw),math.sin(yaw); qx,qy=c*(ox-bx)+n*(oy-by),-n*(ox-bx)+c*(oy-by)
            ex,ey=c*dx+n*dy,-n*dx+c*dy
            with np.errstate(divide='ignore',invalid='ignore'):
                lo=np.zeros(img.shape); hi=np.full(img.shape,np.inf)
                for q,e,a,b in ((qx,ex,-size/2,size/2),(qy,ey,-size/2,size/2),(s.h,s.dz,0,hgt)):
                    t1,t2=(a-q)/e,(b-q)/e; lo=np.maximum(lo,np.minimum(t1,t2)); hi=np.minimum(hi,np.maximum(t1,t2))
            hit=(hi>lo)&(lo<best); best[hit]=lo[hit]
            face=np.abs(qx+lo*ex)>size/2-1e-6
            img[hit]=np.where(face,125,100)[hit]
            strip=np.abs(qy+lo*ey)<.025              # brown parcel tape down the middle of a side
            img[hit&face&strip]=85
        return np.clip(cv2.GaussianBlur(img,(3,3),0),0,255).astype(np.uint8)
BEAM=7.5
HEAR=1.; SHAKY=1
def us_read(R,X,Y,th,xs,boxes,clutter,V=0.,p_clutter=.8):
    # real car: above 0.8 m/s it hears less and less, above 1.8 m/s nothing
    if R.random()>HEAR*(float(np.interp(V,[.8,1.,1.4,1.8],[1.,.6,.15,.02])) if SHAKY else 1.): return math.inf
    sx,sy=X+xs*math.cos(th),Y+xs*math.sin(th); best=math.inf
    for bx,by,yaw,size,_ in boxes:
        dx,dy=bx-sx,by-sy; d=dx*math.cos(th)+dy*math.sin(th)-size*.55; lat=abs(-dx*math.sin(th)+dy*math.cos(th))
        if .02<d<3.9 and lat<size*.6+d*math.tan(D(BEAM)) and (R.random()>.05+.85*d/4+.25 if SHAKY else R.random()<.95 and d<2.2+1.2*((bx*37.7)%1.)): best=min(best,d+R.gauss(0,.003+.01*d))
    for cx,rmax,rmin in clutter:
        d=cx-sx
        if rmin<d<rmax and R.random()<p_clutter: best=min(best,d+R.gauss(0,.01))
    if R.random()<.02: best=min(best,R.uniform(.02,3.9))
    return best
def run2(v=.3,width=.38,boxes=(),clutter=(),length=10.,y0=0.,yaw0=0.,ctilt=2.9,croll=0.,cyaw=-2.5,terr=0.,seed=0,params={},soff=-.7,ratio=.95,dead=.16,lag=.10,play=2.4,fps=27,proc=.067,tmax=60,verbose=0,zero=0.,reach=9.,gap=0.,track=None,task=2,grip=2.2,yerr=0.,knee=90.,soft=1.,slew=9999.):
    track=track or [length,-.2,.6]
    R=random.Random(seed); np.random.seed(seed)
    P=load(dict(params),os.environ.get('HW','/tmp/v4/hardware.yaml')); P['track_home']=track
    ov=[Parameter(k,value=x) for k,x in P.items() if x is not None and not (isinstance(x,list) and not x)]
    import rclpy.node as rn
    def mk(cls):
        o=rn.Node.__init__
        rn.Node.__init__=lambda self,name,**k: o(self,name,parameter_overrides=ov,start_parameter_services=False,enable_rosout=False,**k)
        try: return cls()
        finally: rn.Node.__init__=o
    drv,ekf,od=mk(AD.AutonomousDriver),mk(EK.EkfLocalization),mk(OD.ObstacleDetector)
    from rclpy.logging import LoggingSeverity as LS
    for n in (drv,ekf,od): n.get_logger().set_level(LS.INFO if verbose and n is not ekf else LS.WARN)
    out={}
    class Pub:
        def __init__(s,n): s.n=n
        def publish(s,m): out[s.n]=m
    drv.vel_pub,drv.steer_pub,drv.offset_pub,drv.yaw_pub,drv.state_pub=(Pub(n) for n in ('v','s','off','cy','st'))
    od.det_pub=Pub('det')
    class Q:
        def publish(s,m): drv.on_obstacle(m)
    od.dist_pub=Q()
    class E:
        def publish(s,m): drv.on_ekf(m); od.on_ekf(m); out['odom']=m
    ekf.odom_pub=E(); ekf.tf=None
    lp={n:float(P[n]) for n in LDN}; lp['lane_downscale']=1.0
    cam=Cam2(P,D(cyaw+yerr),D(ctilt+terr),D(croll)); cal0=Cam2(P,D(cyaw),D(ctilt),D(croll))
    vis=LD.LaneVision(lp); got=[]
    for _ in range(12):
        vis.process(cal0.shot(0,0,0,width,9),0.); got.append([vis.unit_line(l) if l in vis.rows else None for l in vis.prev])
    cal=[[float(np.median([g[j][i] for g in got if g[j]])) for i in range(2)] for j in range(2)]
    turns=deque(maxlen=int(P['camera_gyro_history'])); vis=LD.LaneVision(lp,calibration=cal)
    X,Y,th=0.,y0,D(yaw0); V=servo=wh=0.; dt=.005; t=1.; k=0; cq=deque(); imgq=[]; nextcam=nextus=t; half=D(play)/2; cmdv=cmds=0.; started=False; t0=t
    xs=P['wheelbase']+P['front_overhang']; Lend=xs+P['start_line_gap']+length; ev=[]; last=None; free=[]; clear=9.; Tl=vline=0.; vs=[]; near={}
    while t<tmax:
        if not started and t>1.5:
            drv.on_track(Float64MultiArray(data=track)); drv.on_speeds(Float64MultiArray(data=[v,v])); vis=LD.LaneVision(lp,calibration=cal)
            od.on_start(None); drv.on_start(Int32(data=task)); started=True; t0=t
        while cq and cq[0][0]<=t: _,cmdv,cmds=cq.popleft(); cmds=min(D(18.6),max(D(-21.4),cmds))
        servo+=max(-D(slew)*dt,min(D(slew)*dt,(cmds-servo)*dt/lag)); wh=min(max(wh,servo-half),servo+half)
        V+=max(-grip*dt,min(grip*dt,(cmdv-V)*dt/.05)); w=V*math.tan(ratio*(wh if abs(wh)<D(knee) else math.copysign(D(knee)+soft*(abs(wh)-D(knee)),wh))+D(soff))/P['wheelbase']
        th+=w*dt; X+=V*math.cos(th)*dt; Y+=V*math.sin(th)*dt
        if not Tl and X+xs>=Lend: Tl=t-t0; vline=V
        if k%4==0:
            vs.append((t-t0,X+xs,V,Y,cmdv,th,math.degrees(wh),math.degrees(cmds)))
            for bx,by,yaw,size,_ in boxes:              # body 0.31 ahead, 0.06 behind, 0.23 wide, against the box
                if abs(X+.13-bx)>.6: continue
                c,n=math.cos(yaw),math.sin(yaw); A,B=np.meshgrid(np.linspace(-.06,xs,9),(-.115,.115))
                px,py=X+A*math.cos(th)-B*math.sin(th)-bx,Y+A*math.sin(th)+B*math.cos(th)-by
                g=np.hypot(np.maximum(abs(c*px+n*py)-size/2,0),np.maximum(abs(-n*px+c*py)-size/2,0)); near[bx]=min(near.get(bx,(9,)),(float(g.min())*100,float(A.flat[g.argmin()]),X-bx,Y-by,math.degrees(th),V)); clear=min(clear,g.min())
        if k%2==0:
            m=Odometry(); m.header.stamp=stamp(t); m.twist.twist.linear.x=V+R.gauss(0,.006)
            i=Imu(); i.header.stamp=stamp(t); i.angular_velocity.z=w+R.gauss(0,.017)
            ekf.on_imu(i); drv.on_wheel(m); ekf.on_odom(m); q=out['odom'].pose.pose.orientation; turns.append((t,2*math.atan2(q.z,q.w)))
        if t>=nextus:
            nextus+=1/16; m=type('R',(),{})(); m.range=us_read(R,X,Y,th,xs,boxes,clutter,V); od.callback(m)
        if t>=nextcam:
            nextcam+=1/fps
            if gap and R.random()<gap/fps: nextcam+=R.uniform(.25,1.)
            imgq.append((t+proc*R.uniform(.9,1.2),t,cam.shot2(X,Y,th,width,Lend,boxes)))
        while imgq and imgq[0][0]<=t:
            _,ts,img=imgq.pop(0)
            b,n=(min(turns,key=lambda a:abs(a[0]-z))[1] for z in (ts-lp['lane_late_error'],ts)) if turns else (0,0)
            res,_=vis.process(img,ts,(n,AD.wrap(n-b))); drv.on_lane_valid(Bool(data=res is not None))
            if res is not None:
                # as at college: many pictures without an answer, tapes too faint further on than `reach`
                far=cam.cx+(reach-cam.cx)/P['obstacle_hide_ratio']; vis.free=(0.,0.) if R.random()<zero else (min(vis.free[0],far),vis.free[1])
                drv.on_mount(Vector3(x=float(vis.change[0]),y=float(vis.change[1])))
                m=Vector3Stamped(); m.header.stamp=stamp(ts); m.vector.x,m.vector.y,m.vector.z=float(res[0]),float(res[1]),float(vis.lane_width()); drv.on_lane(m)
                if hasattr(drv,'on_free'): m=Vector3Stamped(); m.header.stamp=stamp(ts); m.vector.x,m.vector.y=map(float,vis.free); drv.on_free(m); free.append((t-t0,X+xs,vis.free[0]-xs,vis.free[1]-xs))
            if vis.end is not None:
                m=Vector3Stamped(); m.header.stamp=stamp(ts); m.vector.x,m.vector.y,m.vector.z=float(vis.end[0]),float(vis.end[1]),float(res[0]); drv.on_tape_end(m)
        if k%4==0:
            drv.control(); cq.append((t+dead,out['v'].data,out['s'].data))
            if drv.state!=last: last=drv.state; ev.append((last,round(X+xs,2),round(Y,2)))
            if started and drv.state=='DONE' and V<.005: break
        t+=dt; k+=1
    for n in (drv,ekf,od): n.destroy_node()
    return dict(near=near,T=t-t0,ymax=100*max([abs(q[3]) for q in vs if .8<q[1]<Lend] or [0]),line=Tl,vline=vline,past=X+xs-Lend,vs=vs,changes=drv.changes,clear=100*clear,end=drv.state,x=X+xs-(Lend-length),y=Y,ev=ev,free=free,tapeend=length)
def box(x,lane,yaw=30,size=.30,w=.38,dy=0.): return (x+.34+size/2*(abs(math.cos(D(yaw)))+abs(math.sin(D(yaw)))),lane*w+dy,D(yaw),size,.30)
def clut(seed,L,step=.33,far=(.6,1.0)):
    r=random.Random(seed); return [(.34+step*i+r.uniform(-.1,.1),r.uniform(*far),r.uniform(.5,.6)) for i in range(1,int(L/step)+4)]
def bx2(s,w,**k): return [box(3.5,0,(0,30,45)[s%3],w=w,**k),box(7.5,1,(30,45,0)[s%3],w=w,**k)]
S={ #
 'box in the other lane':lambda s,w:dict(length=3.7,boxes=[box(1.8,1,(0,30,45)[s%3],w=w)]),
 'box right of the track':lambda s,w:dict(length=3.7,boxes=[box(1.8,-1,(0,30,45)[s%3],w=w)]),
 'small box 26 cm':lambda s,w:dict(length=10.,clutter=clut(s,10),boxes=bx2(s,w,size=.26)),
 'box 4 cm to the side':lambda s,w:dict(length=10.,clutter=clut(s,10),boxes=bx2(s,w,dy=(-1)**s*.04)),
 # name: kwargs(seed)
 'home, nothing there':lambda s,w:dict(length=3.7,clutter=clut(s,3.7)),
 # false echoes of the college floor: from near only / right after the first change
 'college, near echoes':lambda s,w:dict(length=10.,clutter=[(x+.31,r,.5) for x,r in ((1.6,.82),(6.0+.1*s,.97),(6.35+.1*s,.95),(8.2,.6))],boxes=[box(3.5,0,(0,30,45)[s%3],w=w)]),
 'college, echo after change':lambda s,w:dict(length=10.,clutter=[(4.85+.31+.1*s,1.1,.5),(5.2+.31+.1*s,.6,.5)],boxes=[box(3.2,0,(0,30,45)[s%3],w=w)]),
 # people stand beside the right tape: heard, but the lane is free
 'college, feet beside':lambda s,w:dict(length=10.,clutter=[(1.61+.1*s,1.4,.4),(5.6+.2*s,1.4,.4)],boxes=[box(3.3,0,(0,30,45)[s%3],w=w),box(7.5,1,(30,45,0)[s%3],w=w)]),
 'home, 1 box':lambda s,w:dict(length=3.7,clutter=clut(s,3.7),boxes=[box(1.8,0,(0,30,45)[s%3],w=w)]),
 'home, 1 box, no echoes':lambda s,w:dict(length=3.7,boxes=[box(1.8,0,(0,30,45)[s%3],w=w)]),
 'college, 2 boxes':lambda s,w:dict(length=10.,clutter=clut(s,10),boxes=[box(3.5,0,(0,30,45)[s%3],w=w),box(7.5,1,(30,45,0)[s%3],w=w)]),
}
def job(a):
    global BEAM,HEAR,SHAKY
    name,v,w,terr,seed,kw=a; kw=dict(kw); BEAM=kw.pop('beam',7.5); HEAR=kw.pop('hear',1.); SHAKY=kw.pop('shaky',1)
    if not rclpy.ok(): rclpy.init()
    r=run2(v=v,width=w,terr=terr,seed=seed,y0=random.Random(seed).uniform(-.03,.03),yaw0=random.Random(seed+9).uniform(-3,3),cyaw=-2.5,**S[name](seed,w),**kw)
    return a,{k:r[k] for k in r if k not in ('free',)}
def sweep2(jobs,n=3):
    import multiprocessing as mp
    from collections import defaultdict
    with mp.get_context('fork').Pool(n) as p: res=p.map(job,jobs,chunksize=1)
    g=defaultdict(list)
    for a,r in res: g[a[:4]+(str(a[5]) if a[5] else '',)].append(r)
    for k,rs in g.items():
        print(f"{k[0]:24s} line {[round(r['line'],1) for r in rs]} at {[round(r['vline'],1) for r in rs]} past {[round(r['past'],1) for r in rs]} v={k[1]} lane={k[2]} tilt err {k[3]:+.1f} {k[4]}: changes {[r['changes'] for r in rs]} clear {[round(r['clear'],1) if r['clear']<800 else None for r in rs]} end {[round(r['x'],2) for r in rs]} y {[round(r['y'],2) for r in rs]}",flush=True)
    return res
if __name__=='__main__':
    a=[z for z in sys.argv[1:] if not z.startswith('/')]
    sweep2(eval(a[0]))
