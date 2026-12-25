from t2 import *
rclpy.init(); n,s,e=sys.argv[1],int(sys.argv[2]),float(sys.argv[3])
r=run2(v=.5,width=.42,terr=e,seed=s,y0=random.Random(s).uniform(-.03,.03),yaw0=random.Random(s+9).uniform(-3,3),verbose=1,**S[n](s,.42)); print(r['ev']); print([tuple(round(float(z),2) for z in f) for f in r['free'][::6]][-45:])
