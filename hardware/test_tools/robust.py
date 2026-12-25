import sys,itertools; sys.argv=[sys.argv[0]]+sys.argv[1:]
import importlib.util as iu
exec(open('/tmp/v4/us/swing.py').read().split("if __name__")[0])
M={'real':{},'play1':{'play':1.},'play3':{'play':3.},'ratio.9':{'ratio':.9},'ratio.7':{'ratio':.7},'slow':{'dead':.2,'lag':.1},'fast':{'dead':.12,'lag':.05},'soff-1':{'soff':-1.},'soff2.5':{'soff':2.5},'yerr-1':{'yerr':-1.},'sparse':{'fps':7,'gap':.5}}
if __name__=='__main__':
    sets=eval(sys.argv[2]); lo,hi=eval(sys.argv[3]); v=float(sys.argv[4]) if len(sys.argv)>4 else 2.4
    J=[((t,m),v,s,dict(p),M[m]) for t,p in sets.items() for m in M for s in range(lo,hi)]
    with mp.get_context('fork').Pool(4) as p: R=p.map(go,J,chunksize=2)
    print(' '*26,' '.join(f'{m:>13s}' for m in M))
    for t in sets:
        c=[]; al=[]
        for m in M:
            a=[r for r in R if r[0]==(t,m)]; al+=a; c.append(f"{max(r[1] for r in a):4.1f}/{sum(r[2] for r in a)/len(a):3.1f}/{sum(r[3] for r in a)/len(a):3.1f}"+('!' if any(r[7]!='DONE' for r in a) else ' '))
        print(f'{t:26s}',' '.join(f'{x:>13s}' for x in c),'| max %.1f rms %.2f head %.2f line %.2f'%(max(r[1] for r in al),sum(r[2] for r in al)/len(al),sum(r[3] for r in al)/len(al),sum(r[5] for r in al)/len(al)),flush=True)
