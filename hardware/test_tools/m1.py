import sys, itertools, time as _t
from multiprocessing import Pool
from car import *
def one(a):
    if not rclpy.ok(): rclpy.init()
    name,k=a
    try: log,L=run(**k); return name,summary(log,L)
    except Exception as e: return name,repr(e)
def sweep(groups,n=3):
    """groups: {name: kwargs}; every group with n different starts"""
    st=[(.0,0.),(.05,3.),(-.05,-4.),(.06,-3.),(-.06,3.)][:n]
    jobs=[(g,dict(k,y0=k.get('y0',y),yaw0=k.get('yaw0',a),seed=i)) for g,k in groups.items() for i,(y,a) in enumerate(st)]
    res={g:[] for g in groups}
    with Pool(4) as p:
        for g,s in p.imap_unordered(one,jobs):
            if isinstance(s,str): print(g,s)
            else: res[g].append(s)
    for g in groups:
        if res[g]: show(g,res[g])
