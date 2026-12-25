import numpy as np, math, yaml
P=yaml.safe_load(open('/tmp/v4/us/s13b/config/parameters.yaml'))['/**']['ros__parameters']; WB=P['wheelbase']
dt=.005; rad=np.pi/180
R=[np.loadtxt(f'/tmp/v4/log/{n}.csv',delimiter=',') for n in ('s57','s45')]
def res(X):   # X: n x 8 -> n x samples
    out=[]
    ratio,dead,lag,play,off,knee,soft,slew=X.T
    for r in R:
        t=np.arange(r[0,0],r[-1,0]+dt,dt); idx=np.searchsorted(r[:,0],t+1e-9,side='right')-1; c=np.clip(r[idx,2],-21.4,18.6); v=np.interp(t,r[:,0],r[:,1])
        n=np.round(dead/dt).astype(int); s=np.full(len(X),c[0]); w=s.copy(); o=np.zeros((len(X),len(t)))
        for i in range(len(t)):
            ci=c[np.maximum(i-n,0)]; s=s+np.clip((ci-s)*dt/lag,-slew*dt,slew*dt); w=np.clip(w,s-play/2,s+play/2)
            a=np.where(abs(w)<knee,w,np.sign(w)*(knee+soft*(abs(w)-knee)))
            o[:,i]=v[i]*np.tan((ratio*a+off)*rad)/WB/rad
        k=r[:,0]>r[0,0]+.3; j=np.round((r[k,0]-r[0,0])/dt).astype(int); out.append(o[:,j]-r[k,3])
    return np.concatenate(out,1)
cost=lambda X: np.sqrt((res(X)**2).mean(1))
B0=np.array([(.4,1.3),(.06,.26),(.02,.2),(0,5),(-1,3),(5,20),(0,1),(40,600)],float)
def fit(B,seed=0,n=60,it=150):
    g=np.random.default_rng(seed); X=B[:,0]+g.random((n,8))*(B[:,1]-B[:,0]); f=cost(X)
    for _ in range(it):
        a,b=X[g.integers(0,n,n)],X[g.integers(0,n,n)]; best=X[f.argmin()]
        T=X+.6*(best-X)+.6*(a-b); T=np.where(g.random((n,8))<.8,T,X); T=np.clip(T,B[:,0],B[:,1]); ft=cost(T); m=ft<f; X[m]=T[m]; f[m]=ft[m]
    return X[f.argmin()],f.min()
from multiprocessing import Pool
def one(a):
    B=B0.copy()
    if a in(1,3): B[5]=(89,90)
    if a in(2,3): B[7]=(9000,9001)
    return a,fit(B)
if __name__=='__main__':
    with Pool(4) as p:
        for a,(x,f) in p.imap(one,range(4)): print({0:'all',1:'no knee',2:'no slew',3:'neither'}[a],'rms %.1f deg/s'%f,dict(zip('ratio dead lag play off knee soft slew'.split(),np.round(x,2).tolist())),flush=True)
