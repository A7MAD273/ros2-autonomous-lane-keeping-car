# S end as on the real car: side (from the true new lane centre), heading at its end, +0.3, +0.6, +1.0 m; mean of seeds, first/second change
import sys,math; sys.path.insert(0,'/tmp/v4'); sys.argv_=sys.argv
src=open('/tmp/v4/us/sw12.py').read().split("J=[]")[0]
a0=sys.argv; exec(src.replace("a=[z for z in sys.argv[1:] if not z.startswith('/')]","a=[]"))
import numpy as np, multiprocessing as mp
A=[z for z in a0[1:] if not z.startswith('/')]
def go(j):
    tag,kw,c,s=j; kw=dict(kw); v=kw.pop('v',2.4); W=.38
    r=t2.job((n[c][0],v,.37,0.,s,dict(K,**kw)))[1]; ex=r['ev']; lane=0; o=[]
    for i,e in enumerate(ex):
        if e[0]=='CHANGE' and i+1<len(ex):
            lane=1-lane; u0=ex[i+1][1]; row=[]
            for d in (0,.3,.6,1.):
                q=min(r['vs'],key=lambda z:abs(z[1]-u0-d)); row+=[100*(q[3]-.37*lane),math.degrees(q[5])]
            o.append(row)
    return tag,o
if __name__=='__main__':
    J=[(t,kw,c,s) for t,kw in eval(A[0]).items() for c in A[1] for s in eval(f'range({A[2]})')]
    with mp.get_context('fork').Pool(4) as p: res=p.map(go,J,chunksize=1)
    for t in dict.fromkeys(r[0] for r in res):
        for k in (0,1):
            q=np.array([o[k] for tt,o in res if tt==t and len(o)>k]); m=q.mean(0); print(f'{t:28s} change {k+1}: '+' | '.join(f'{m[i]:+5.1f} / {m[i+1]:+5.1f}' for i in range(0,8,2)))
