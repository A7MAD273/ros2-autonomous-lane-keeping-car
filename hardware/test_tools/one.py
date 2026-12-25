import sys; sys.path.insert(0,'/tmp/v4')
import t2,random,rclpy
rclpy.init(); a=[z for z in sys.argv[1:] if not z.startswith('/')]; name,v,s,kw=eval(a[0]); lo,hi=eval(a[1])
kw=dict({'fps':11,'zero':.55,'gap':.3,'proc':.15},**kw); t2.HEAR=kw.pop('hear',1.)
r=t2.run2(v=v,width=.37,seed=s,y0=random.Random(s).uniform(-.03,.03),yaw0=random.Random(s+9).uniform(-3,3),verbose=1,**t2.S[name](s,.37),**kw)
print(r['T'],r['changes'],r['clear'],r['ev'])
last=None
for t,x,f,y in r['free']:
    if lo<x<hi: print(f"t {t:.2f} bumper {x:.2f} free {f:.2f} view {y:.2f} -> {x+f:.2f} v {0 if last is None else (x-last[1])/(t-last[0]+1e-9):.2f}"); last=(t,x)
print('box face at about', [round(b[0]-.15,2) for b in t2.S[name](s,.37)['boxes']])
