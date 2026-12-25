# how much does it swing on the straights? Task 1 at 2.4, parameters varied
import sys,math,os; sys.path.insert(0,'/tmp/v4')
import t2, numpy as np, multiprocessing as mp, random
K={'fps':11,'zero':.55,'gap':.3,'proc':.15,'track':[10.,.5,1.]}
t2.S['none']=lambda s,w:dict(length=10.)
def go(j):
    tag,v,s,par,mod=j; kw=dict(K,ratio=.78,dead=.16,lag=.06,play=2.,soff=1.16,yerr=1.7); kw.update(mod); t2.SHAKY=0
    rr=random.Random(s)
    r=t2.job(('none',v,.40,0.,s,dict(kw,task=1,params=par)))[1]
    q=np.array([(a[0],a[1],a[3],a[5]) for a in r['vs'] if 2.0<a[1]<10.])
    y=q[:,2]*100; h=np.degrees(q[:,3]); y0=y-np.median(y)
    c=sum(1 for a,b in zip(np.sign(y0[:-1]),np.sign(y0[1:])) if a*b<0)
    return tag,abs(y).max(),y.std(),h.std(),abs(h).max(),r['line'],c,r['end']
if __name__=='__main__':
    sets=eval(sys.argv[2]); v=float(sys.argv[4]) if len(sys.argv)>4 else 2.4
    lo,hi=eval(sys.argv[3]); J=[(t,v,s,dict(x.get('p',{})),x.get('m',{})) for t,x in sets.items() for s in range(lo,hi)]
    with mp.get_context('fork').Pool(4) as p: R=p.map(go,J,chunksize=1)
    for t in sets:
        a=[r for r in R if r[0]==t]; m=lambda i:sum(r[i] for r in a)/len(a)
        print(f'{t:34s} side max {max(r[1] for r in a):4.1f} mean-max {m(1):4.1f} rms {m(2):4.2f} | head rms {m(3):4.2f} max {max(r[4] for r in a):4.1f} | line {m(5):.2f} cross {m(6):.1f}',[r[7] for r in a if r[7]!='DONE'],flush=True)
