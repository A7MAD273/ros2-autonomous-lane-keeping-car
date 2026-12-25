from m1 import *
import sys
old=len(sys.argv)>1 and sys.argv[1].startswith('/')
H=dict(tape_length=3.5,finish_overrun=0.,finish_search_window=2.,heading_lead=.6) if old else dict(tape_length=3.7,finish_overrun=-.2,finish_search_window=.6)
B=dict(ratio=1.,accel=2.5,proc=.067,fps=27,cyaw=-2.55,ctilt=2.9,width=.38,dead=.16,lag=.1,calibrate=True,soff=1.3,gnoise=.015,kick=.1,params=H,length=3.7)
if __name__=='__main__':
    n='OLD' if old else 'NEW'
    G={f'{n} v{v} fade drops':dict(B,v=v,fade=(.75,1.05),drop=.12) for v in (.3,1.2,1.7)}
    sweep(G,5)
