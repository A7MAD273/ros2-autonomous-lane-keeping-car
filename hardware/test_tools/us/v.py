import sys; sys.path.insert(0,'/tmp/v4'); J=eval(sys.argv[1]); sys.argv=['x']+sys.argv[2:]
from t2 import *
rclpy.init(); n,v,w,te,s,kw=J
r=run2(v=v,width=w,terr=te,seed=s,y0=random.Random(s).uniform(-.03,.03),yaw0=random.Random(s+9).uniform(-3,3),verbose=1,**S[n](s,w),**kw)
print(J,{k:r[k] for k in ('changes','clear','x')},r['ev']); f=r['free']; print('boxes',[(round(b[0]-.2,2),b[1]) for b in S[n](s,w).get('boxes',[])],'clutter',[tuple(round(z,2) for z in c) for c in S[n](s,w).get('clutter',[])])
print('t x free view',' '.join('%.1f:%.2f/%.2f/%.2f'%z for z in f[::4]))
