"""Odd pictures (random lines, blur, glare, boxes, dark floor, crooked car): does the detector ever fail? argv: file, seed"""
import sys,importlib.util,traceback,collections; F,seed=sys.argv[1],int(sys.argv[2]); sys.argv=['x']; sys.path.insert(0,'/tmp/v4')
from t2 import *
s=importlib.util.spec_from_file_location('ldx',F); M=importlib.util.module_from_spec(s); s.loader.exec_module(M)
P=load({}); lp={n:float(P[n]) for n in LDN}; R=random.Random(seed); rg=np.random.default_rng(seed); cam=Cam2(P,D(-2.5),D(2.9),D(.5)); err=collections.Counter(); n=ok=0; t0=time.time()
while time.time()-t0<45:
    v=M.LaneVision(lp); kind=R.randrange(4); x,y,th=R.uniform(-.3,1),R.uniform(-.4,.5),D(R.uniform(-60,60) if kind==1 else R.uniform(-12,12)); bx=[box(R.uniform(.1,2.5),R.choice([0,1]))] if R.random()<.5 else []
    for i in range(12):
        if kind==3 or kind==2:
            img=np.full((240,320),R.randrange(60,220),np.uint8)
            for _ in range(R.randrange(1,7)): cv2.line(img,(R.randrange(-80,400),R.randrange(-60,300)),(R.randrange(-80,400),R.randrange(-60,300)),R.randrange(0,255),R.randrange(1,14))
            if kind==3: cv2.circle(img,(R.randrange(320),R.randrange(240)),R.randrange(5,90),255,-1)
        else: img=cam.shot2(x+.05*i,y,th+.02*i,.38,R.uniform(1,4),bx)
        if R.random()<.3: img=cv2.blur(img,(R.randrange(1,12),R.randrange(1,12)))
        n+=1
        try: r,_=v.process(cv2.resize(img,(640,480)),i*.04,(th,0.)); ok+=r is not None
        except Exception as e: err[traceback.format_exc().strip().splitlines()[-3].strip()[-60:]+' | '+repr(e)]+=1
print(F.split('/')[-1],'pictures',n,'lane found',ok,'failures',sum(err.values())); [print('  ',c,k) for k,c in err.most_common(6)]
