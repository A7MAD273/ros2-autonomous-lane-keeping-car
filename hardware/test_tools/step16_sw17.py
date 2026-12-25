import sys, math; sys.path.insert(0,'/tmp/v4')
import t2
from collections import defaultdict
import os
AD=t2.AD; _os=AD.AutonomousDriver.on_start
def _on(self,m):
    if hasattr(self,'on_echo_first') and os.environ.get('PR')=='1': self.on_echo_first(type('M',(),{'data':True})())
    _os(self,m)
AD.AutonomousDriver.on_start=_on
t2.BEAM=float(os.environ.get('BEAM',7.5)); WB=float(os.environ.get('WB',.18)); LAT=float(os.environ.get('LAT',.35))
import multiprocessing as mp
K={'fps':11,'zero':.55,'gap':.3,'proc':.15,'shaky':0,'track':[10.,.5,1.]}
a=[z for z in sys.argv[1:] if not z.startswith('/')]
n={'2':('college, 2 boxes',2),'f':('college, feet beside',2),'n':('college, near echoes',1),'e':('college, echo after change',1),'1':('none',0)}
t2.S['none']=lambda s,w:dict(length=10.); t2.S['wall']=lambda s,w:dict(length=10.,clutter=[(10.34+1.8,3.,.02)]); t2.S['home1']=lambda s,w:dict(length=3.7)
import random
def real(s,w):      # as measured at 21:31 and 21:33: two bags, one or two joints heard from near
    r=random.Random(s+50)
    return dict(length=10.,boxes=[box(3.3+r.uniform(-.2,.3),0,r.uniform(-25,25),size=r.uniform(.26,.32),w=w,dy=r.uniform(-.02,.02)),box(7.+r.uniform(-.2,.4),1,r.uniform(-25,25),size=r.uniform(.26,.32),w=w,dy=r.uniform(-.02,.02))],
      clutter=[(5.1+r.uniform(-.2,.3),r.uniform(.6,.9),.45),(9.2+r.uniform(-.2,.3),.8,.5)])
from t2 import box
t2.S['real']=real; n['R']=('real',2); n['w']=('wall',0); n['H']=('home1',0)
def nb(x,l,s,w): return (x+.34+WB/2,l*w+(-.03,0,.03)[s%3],0.,WB,.2)
t2.S['narrow']=lambda s,w:dict(length=10.,boxes=[nb(4.,0,s,w),nb(8.,1,s,w)],clutter=[(5.1,.75,.45),(2.4+.3*(s%4),.9,.5)]); n['s']=('narrow',2)
# two normal boxes, and small things standing beside the 2 lanes (feet, chair legs) at LAT from the lane centre
def side(s,w):
    r=random.Random(s+7); return dict(length=10.,boxes=[box(4.,0,20,w=w),box(8.,1,-20,w=w)]+[(x+.34,y,0.,.10,.3) for x,y in ((2.2+r.uniform(-.3,.3),-LAT),(3.+r.uniform(-.2,.2),w+LAT),(6.2+r.uniform(-.3,.3),w+LAT),(6.8+r.uniform(-.2,.2),-LAT))])
t2.S['side']=side; n['b']=('side',2)
J=[]
for tag,kw in eval(a[0]).items():
    for c in a[1]:
        for s in eval("range(%s)"%a[2]): J.append((n[c][0],kw.get('v',2.4),.37,0.,s,dict(K,tag=tag,want=n[c][1],**{k:x for k,x in kw.items() if k!='v'},**({'task':1} if c=='1' else {}))))
def go(j):
    kw=dict(j[5]); tag=kw.pop('tag'); kw.setdefault('ratio',.8); kw.setdefault('dead',.18); w=kw.pop('want'); r=t2.job(j[:5]+(kw,))[1]; ex=[e for e in r['ev']]; lane=0; ov=[]; hd=[]; wt=[]
    for i,e in enumerate(ex):
        if e[0]=='CHANGE':
            lane=1-lane
            if i+1<len(ex): u0=ex[i+1][1]; q=[100*(y-.37*lane) for _,x,_,y,*_ in r['vs'] if u0-.3<x<u0+1.]; ov.append(max(abs(z) for z in q) if q else 0.); hd.append(max([abs(math.degrees(z[5])) for z in r['vs'] if u0-.02<z[1]<u0+.1] or [0])); wt.append(max([100*max(abs(z[3]-.37*lane),abs(z[3]+.21*math.sin(z[5])-.37*lane)) for z in r['vs'] if u0-.05<z[1]<u0+1.] or [0]))
    r=dict(r,hd=sum(hd)/max(len(hd),1),wt=sum(wt)/max(len(wt),1),wtm=max(wt or [0.]),over=max(ov or [0.]),over_mean=sum(ov)/max(len(ov),1)); r.pop('vs')
    return dict(r,tag=tag,name=j[0],wrong=r['changes']-w)
if __name__=='__main__':
    with mp.get_context('fork').Pool(4) as p: res=p.map(go,J,chunksize=1)
    g=defaultdict(list)
    for r in res: g[r['tag']].append(r)
    if len(a)>3:
        for r in res: print(r['tag'][:30],r['name'],r['wrong'],' || '.join('gap %.1f cm at %.2f m on the car, axle %.2f m from box, side %.2f, head %.0f, v %.2f'%x for x in r['near'].values() if len(x)>1),r['ev'][3:9])
    m=lambda rs,k:sum(float(r[k]) for r in rs)/len(rs)
    for t,rs in g.items():
        print(f"{t:34s} wrong {sum(r['wrong']!=0 for r in rs)}/{len(rs)} touched {sum(r['clear']<.05 for r in rs)} <2cm {sum(r['clear']<2 for r in rs)} clear {sum(min(r['clear'],12) for r in rs)/len(rs):.1f} line {m(rs,'line'):.1f} s ({min(r['line'] for r in rs):.1f}-{max(r['line'] for r in rs):.1f}) at {m(rs,'vline'):.2f} m/s, stands {min(r['past'] for r in rs):.1f}-{max(r['past'] for r in rs):.1f} m past S end: head {m(rs,'hd'):.0f} deg, wheels off {m(rs,'wt'):.1f} cm (max {max(r['wtm'] for r in rs):.1f}) side {m(rs,'ymax'):.1f} (max {max(r['ymax'] for r in rs):.1f})  bad {[(r['name'][9:14],r['wrong'],round(float(r['clear']),1),r['end']) for r in rs if r['wrong'] or r['clear']<1 or r['end']!='DONE'][:5]}",flush=True)
