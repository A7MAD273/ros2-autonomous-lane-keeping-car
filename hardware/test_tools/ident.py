"""The lane results of the installed and the new detector on the same pictures (with boxes too), and the time per picture."""
import sys,time,importlib.util; sys.argv=['x']; sys.path.insert(0,'/tmp/v4')
from t2 import *
def mod(n,f):
    s=importlib.util.spec_from_file_location(n,f); m=importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
import shutil; shutil.copy('/tmp/v4/us/ld_step4.py','/tmp/v4/us/ld_a.py')
A,B=mod('lda','/tmp/v4/us/ld_a.py'),LD
P=load({}); lp={n:float(P[n]) for n in LDN}; cam=Cam2(P,D(-2.5),D(2.9),D(.5)); R=random.Random(3); bad=0; ta=tb=0; n=0
for k in range(12):
    a,b=A.LaneVision(lp),B.LaneVision(lp); bx=[box(R.uniform(.8,2.),R.choice([0,1]))] if k%2 else []; x,y,th=0,R.uniform(-.05,.05),D(R.uniform(-4,4))
    for i in range(20):
        img=cv2.resize(cam.shot2(x+.05*i,y,th,.38,3.7,bx),(640,480)); g=(th,0.)
        t=time.perf_counter(); r1,_=a.process(img,i*.04,g); t1=time.perf_counter(); r2,_=b.process(img,i*.04,g); t2=time.perf_counter(); ta+=t1-t; tb+=t2-t1; n+=1
        bad+=(r1 is None)!=(r2 is None) or (r1 is not None and tuple(r1)!=tuple(r2)) or a.end!=b.end or a.change!=b.change
print('pictures',n,'different',bad,'ms per picture %.1f -> %.1f'%(1000*ta/n,1000*tb/n))
