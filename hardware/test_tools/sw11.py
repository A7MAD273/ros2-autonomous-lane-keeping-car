import sys; sys.path.insert(0,'/tmp/v4')
import t2
from collections import defaultdict
import multiprocessing as mp
K={'fps':11,'zero':.55,'gap':.3,'proc':.15}
a=[z for z in sys.argv[1:] if not z.startswith('/')]
n={'2':('college, 2 boxes',2),'f':('college, feet beside',2),'n':('college, near echoes',1),'e':('college, echo after change',1)}
J=[]
for tag,kw in eval(a[0]).items():
    for c in a[1]:
        for s in range(int(a[2])): J.append((n[c][0],2.2,.37,0.,s,dict(K,tag=tag,want=n[c][1],**kw)))
def go(j):
    kw=dict(j[5]); tag=kw.pop('tag'); w=kw.pop('want'); r=t2.job(j[:5]+(kw,))[1]
    return tag,j[0],r['changes']-w,100*0+r['clear'],r['T'],r['end']
if __name__=='__main__':
    with mp.get_context('fork').Pool(4) as p: res=p.map(go,J,chunksize=1)
    g=defaultdict(list)
    for r in res: g[r[0]].append(r)
    for t,rs in g.items():
        print(f"{t:28s} wrong changes {sum(r[2]!=0 for r in rs)}/{len(rs)} touched {sum(r[3]<.05 for r in rs)} clear<2cm {sum(r[3]<2 for r in rs)} mean clear {sum(min(r[3],12) for r in rs)/len(rs):.1f} time {sum(r[4] for r in rs)/len(rs):.1f}  bad: {[(r[1][9:14],r[2],round(float(r[3]),1)) for r in rs if r[2] or r[3]<1][:6]}",flush=True)
