import sys,subprocess,os
b={'ratio':1.14,'dead':.09,'lag':.04,'play':4.3,'soff':1.8,'yerr':1.7,'slew':115.}
V={'fit':{},'ratio1':{'ratio':1.},'ratio1.3':{'ratio':1.3},'play2':{'play':2.,'ratio':1.},'play6':{'play':6.},'slew80':{'slew':80.},'slew200':{'slew':200.},'dead.13':{'dead':.13},'dead.06':{'dead':.06},'soff-1':{'soff':-1.},'soff3':{'soff':3.},'yerr-1':{'yerr':-1.}}
if sys.argv[3]=='T1':
    d={k:{'m':dict(b,**x)} for k,x in V.items()}; c=['us/swing.py',sys.argv[1],repr(d),sys.argv[4]]+sys.argv[5:]
else: d={k:dict(b,**x) for k,x in V.items()}; c=['us/sw12.py',sys.argv[1],repr(d),sys.argv[3],sys.argv[4]]
o=subprocess.run([sys.executable]+c,env=dict(os.environ,HW=sys.argv[2]),capture_output=True,text=True).stdout
print('\n'.join(l[:235] for l in o.splitlines() if 'wrong' in l or 'side max' in l),flush=True)
