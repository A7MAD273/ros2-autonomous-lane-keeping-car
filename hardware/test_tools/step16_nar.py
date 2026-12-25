# narrow case with the priority button: pr = False (both) / True (ultrasonic)
import sys
src=open('/tmp/s15/narrow.py').read().split("if __name__")[0]; exec(src)
old2=AD.AutonomousDriver.on_start; PR=[False]
def on_start(self,m):
    if hasattr(self,'on_echo_first'): self.on_echo_first(type('M',(),{'data':PR[0]})())
    old2(self,m)
AD.AutonomousDriver.on_start=on_start
def g2(j):
    x,wid,hgt,lim,pr,v,dy,s=j; LIM[0]=lim; PR[0]=pr
    t2.S['q']=lambda s,w:dict(length=3.7,clutter=t2.clut(s,3.7),boxes=[] if x is None else [box(x,wid,wid,hgt,dy)])
    r=t2.job(('q',v,.38,0.,s,dict(K)))[1]
    return j,r['changes'],float(r['clear']),r['end']
if __name__=='__main__':
    a=[z for z in sys.argv[1:] if not z.startswith('/')]
    J=[(x,w,h,l,c,v,d,s) for x in eval(a[0]) for w in eval(a[1]) for h in eval(a[2]) for l in eval(a[3]) for v in eval(a[5]) for d in eval(a[6]) for c in eval(a[4]) for s in range(int(a[7]))]
    with mp.get_context('fork').Pool(4) as p: R=p.map(g2,J,chunksize=1)
    g=defaultdict(list)
    for r in R: g[r[0][:7]].append(r)
    for k,rs in g.items(): print(f"front {k[0]} m, {100*k[1]:.0f} cm wide, {100*k[6]:+.0f} cm side, limit {k[3]}, v {k[5]}, {'ULTRASONIC' if k[4] else 'both      '}: changes {[r[1] for r in rs]} clear {[round(min(r[2],99)) for r in rs]} touched {sum(r[2]<.05 for r in rs)}/{len(rs)} {set(r[3] for r in rs)}",flush=True)
