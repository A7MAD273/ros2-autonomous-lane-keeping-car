import sys; sys.path.insert(0,'/tmp/v4')
import t2
K={'fps':11,'zero':.55,'gap':.3,'proc':.15}
a=[z for z in sys.argv[1:] if not z.startswith('/')]
names={'2':'college, 2 boxes','f':'college, feet beside','n':'college, near echoes','e':'college, echo after change','r':'box right of the track','o':'box in the other lane','h':'home, nothing there'}
t2.sweep2([(names[c],float(v),.37,0.,s,dict(K,**eval(a[2]) if len(a)>2 else K)) for c in a[0] for v in a[1].split(',') for s in range(int(a[3]) if len(a)>3 else 4)],n=4)
