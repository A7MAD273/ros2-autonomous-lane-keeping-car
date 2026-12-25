import sys; sys.path.insert(0,'/tmp/v4')
import t2,random,rclpy
a=[z for z in sys.argv[1:] if not z.startswith('/')]; src=open('/tmp/v4/us/sw12.py').read(); i=src.index('import random\ndef real'); j=src.index("n['R']"); exec(src[i:j])
rclpy.init(); name,v,s,kw=eval(a[0]); lo,hi,st=eval(a[1])
t2.S['none']=lambda s,w:dict(length=10.)
kw=dict({'fps':11,'zero':.55,'gap':.3,'proc':.15,'track':[10.,.5,1.]},**kw); t2.SHAKY=kw.pop('shaky',0)
r=t2.run2(v=v,width=.37,seed=s,y0=random.Random(s).uniform(-.03,.03),yaw0=random.Random(s+9).uniform(-3,3),verbose=1,cyaw=-2.5,**t2.S[name](s,.37),**kw)
print({k:r[k] for k in ('T','line','vline','past','changes','clear','ev','near')}); print('boxes',[(round(b[0]-b[3]*.55,2),round(b[1],2)) for b in t2.S[name](s,.37).get('boxes',[])])
print('t bumper v y cmd')
for q in r['vs'][::st]:
    if lo<q[1]<hi: print(' '.join(f'{z:.2f}' for z in q))
