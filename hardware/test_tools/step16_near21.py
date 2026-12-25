# as measured at home: case about 21 cm wide, 0.89 m ahead, slider .5, button on / off
import sys
src=open('/tmp/s17/nar.py').read().split("if __name__=='__main__'")[0]; exec(src)
def g5(j):
    x,wid,lim,pr,v,s=j; LIM[0]=lim; PR[0]=pr
    t2.S['q']=lambda s,w:dict(length=3.7,boxes=[] if x is None else [box(x,wid,wid,.2,(-.03,0,.03,.02)[s%4])])
    r=t2.job(('q',v,.38,0.,s,dict(K)))[1]; return j,r['changes'],float(r['clear']),r['end']
if __name__=='__main__':
    J=[(x,.21,l,p,v,s) for x,l in ((.89,.5),(.89,.7),(1.4,.5),(None,.5)) for p in (False,True) for v in (.45,.7) for s in range(3)]
    with mp.get_context('fork').Pool(4) as p: R=p.map(g5,J,chunksize=1)
    g=defaultdict(list)
    for r in R: g[r[0][:5]].append(r)
    for k,rs in g.items(): print(f"box {k[0]} slider {k[2]} v {k[4]} {'ON ' if k[3] else 'off'} changes {[r[1] for r in rs]} clear {[round(min(r[2],99)) for r in rs]} {set(r[3] for r in rs)}",flush=True)
