"""False strong lines on the floor (joints, one crossing the right tape): how often does the detector find the right lane? argv: file"""
import sys,importlib.util; F=sys.argv[1]; EX=sys.argv[2] if len(sys.argv)>2 else '{}'; sys.argv=['x']; sys.path.insert(0,'/tmp/v4')
from t2 import *
s=importlib.util.spec_from_file_location('ldx',F); M=importlib.util.module_from_spec(s); s.loader.exec_module(M)
P=load(eval(EX)); lp={n:float(P[n]) for n in re.findall(r"'(\w+)'",(lambda q:q[q.index('NAMES'):q.index(']')])(inspect.getsource(M.main)))}; cam=Cam2(P,D(-2.5),D(2.9),D(.5)); R=random.Random(5); rg=np.random.default_rng(5)
cal=None
_v=M.LaneVision(lp); _g=[]
for _ in range(12): _v.process(cam.shot(0,0,0,.37,9),0.); _g.append([_v.unit_line(l) if l in _v.rows else None for l in _v.prev])
cal=[[float(np.median([g[j][i] for g in _g if g[j]])) for i in range(2)] for j in range(2)]
for case in ('clean','joint between','joint crossing','both + grain'):
    good=bad=none=0; T=[]
    for k in range(8):
        v=M.LaneVision(lp,calibration=cal); v0=M.LaneVision(lp,calibration=cal); y,th=R.uniform(-.04,.04),D(R.uniform(-4,4)); a=R.uniform(-.06,.06); 
        seg=[(np.array([.3,a]),np.array([4.,a+R.uniform(-.1,.1)]))] if case in('joint between','both + grain') else []
        if case in('joint crossing','both + grain'): seg.append((np.array([.55,-.27]),np.array([1.6,-.05])))
        for i in range(12):
            x=.03*i; img=cam.shot2(x,y,th,.37,4.,[]).astype(np.int16); ref=v0.process(cv2.resize(img.astype(np.uint8),(640,480)),i*.05,(th,0.))[0]
            ox,oy=x+math.cos(th)*cam.cx,y+math.sin(th)*cam.cx; dx,dy=math.cos(th)*cam.dx-math.sin(th)*cam.dy,math.sin(th)*cam.dx+math.cos(th)*cam.dy
            with np.errstate(all='ignore'): r=np.where(cam.dz<-1e-3,-cam.h/cam.dz,np.inf); gx,gy=ox+r*dx,oy+r*dy
            for p,q in seg:
                d=q-p; L=np.hypot(*d); d=d/L; u=(gx-p[0])*d[0]+(gy-p[1])*d[1]; w=np.abs((gx-p[0])*d[1]-(gy-p[1])*d[0]); img[(u>0)&(u<L)&(w<.016)]-=70
            if case=='both + grain':
                n=cv2.resize(rg.integers(-30,30,(120,160)).astype(np.float32),(320,240)); img=img+n.astype(np.int16)
            img=cv2.resize(np.clip(img,0,255).astype(np.uint8),(640,480)); t0=time.perf_counter(); r,_=v.process(img,i*.05,(th,0.)); T.append(time.perf_counter()-t0)
            if i<2: continue
            if r is None: none+=1
            elif abs(r[0]-ref[0])<.02: good+=1
            else: bad+=1
    print(f"{F.split('/')[-1]:20s} {case:16s} right {good} wrong {bad} none {none}  {1000*np.median(T):.0f} ms")
