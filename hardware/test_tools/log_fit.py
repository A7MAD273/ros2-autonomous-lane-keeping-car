import numpy as np, itertools, csv, sys
def fit(rows,tmin,name):
    R=np.array([[float(z) for z in r[:7]] for r in rows]); t,v,c,w=R[:,0],R[:,4],R[:,5],R[:,6]
    T=np.arange(t[0],t[-1],.01); C=np.interp(T,t,c); V=np.interp(T,t,v); best=[]
    for d,lag,play in itertools.product(np.arange(.04,.34,.02),(.03,.06,.1,.15,.2),(0.,1.,2.,3.,4.)):
        sv=np.empty_like(T); s=C[0]; wh=s; dl=int(round(d/.01))
        for i in range(len(T)):
            s+=(C[max(i-dl,0)]-s)*.01/lag; wh=min(max(wh,s-play/2),s+play/2); sv[i]=wh
        x=np.interp(t,T,sv); k=t>tmin
        A=np.stack([np.radians(x[k])*v[k]/.26,v[k]/.26],1); q,res,_,_=np.linalg.lstsq(A,w[k],rcond=None)
        e=w[k]-A@q; best.append((e.std(),d,lag,play,q[0],np.degrees(q[1])))
    best.sort(); print(name,'yaw rate rms',round(w[t>tmin].std(),3))
    for b in best[:6]: print('  err %.3f delay %.2f lag %.2f play %.0f ratio %.2f offset %.2f deg'%b)
if __name__=='__main__':
    for f in sys.argv[1:]: fit([r for r in csv.reader(open(f)) if len(r)>6],1.0,f)
