# home track: nothing / box in the other lane / box right of the track / small thing beside the lane; must stay in the lane
import sys
src=open('/tmp/s17/nar.py').read().split("if __name__=='__main__'")[0]; exec(src)
def g3(j):
    kind,beam,pr,v,s=j; LIM[0]=1.1; PR[0]=pr; w=.38
    B={'nothing':[], 'other lane':[t2.box(1.8,1,(0,30,45)[s%3],w=w)],'right of track':[t2.box(1.8,-1,(0,30,45)[s%3],w=w)],'thing 25':[(1.9+.34,-.25,0.,.1,.3)],'thing 32':[(1.9+.34,-.32,0.,.1,.3)],'thing 42':[(1.9+.34,.42,0.,.1,.3)]}[kind]
    t2.S['q']=lambda s,w:dict(length=3.7,clutter=t2.clut(s,3.7) if s%2 else [],boxes=B)
    r=t2.job(('q',v,.38,0.,s,dict(K,beam=beam)))[1]
    return j,r['changes'],float(r['clear']),r['end']
if __name__=='__main__':
    J=[(k,b,p,v,s) for k in ('other lane','right of track','thing 25','thing 32') for b in eval(os.environ.get('BB','(12,)')) for v in eval(os.environ.get('VV','(.45,)')) for p in (True,) for s in range(4)]
    with mp.get_context('fork').Pool(4) as p: R=p.map(g3,J,chunksize=1)
    g=defaultdict(list)
    for r in R: g[r[0][:4]].append(r)
    for k,rs in g.items(): print(f"home {k[0]:15s} beam {k[1]:4} v {k[3]} {'ULTRASONIC' if k[2] else 'both      '} changes (must be 0) {[r[1] for r in rs]} {set(r[3] for r in rs)}",flush=True)
