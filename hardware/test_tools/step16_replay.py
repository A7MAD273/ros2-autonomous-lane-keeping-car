# all recorded echoes of 7 real Task 2 runs through the real on_obstacle()/obstacle_ahead()/limits of a package,
# open loop (the recorded places and speeds). Prints where it turns and every place where it would slow below 0.9 m/s
import sys,os,math,yaml; sys.path.insert(0,'/tmp/v4')
import importlib.util, rclpy
from std_msgs.msg import Float64
pk=sys.argv[1]; over=eval(sys.argv[2]) if len(sys.argv)>2 else {}
sp=importlib.util.spec_from_file_location('ad',pk+'/scripts/autonomous_driver.py'); ad=importlib.util.module_from_spec(sp); sp.loader.exec_module(ad)
P=yaml.safe_load(open(pk+'/config/parameters.yaml'))['/**']['ros__parameters']; P.update(yaml.safe_load(open(os.environ['HW']))['/**']['ros__parameters']); P.update(over)
class Path:
    theta=0.
    def along(s,x,y): return x
class Log:
    def info(s,m): L.append(m)
L=[]
V=[1.]
class D(ad.AutonomousDriver):
    car_speed=property(lambda s:V[0])
    def get_logger(s): return Log()
def mk(ch,passed):
    d=D.__new__(D)
    v=dict(path=Path(),pose=(0.,0.,0.),task=2,state='FOLLOW',turning_in=False,camera_check=True,changes=ch,task2_obstacles=2,sensor_x=.31,passed_u=passed,u_finish=10.3,end_zone=.5,run_on=0.,brake=P['max_braking'],
      echo_range=P['obstacle_driver_range'],far_echo=P['obstacle_far_echo'],echo_time=P['obstacle_echo_time'],check_distance=P['obstacle_check_distance'],check_time=P['obstacle_check_time'],late_distance=P['obstacle_late_distance'],doubt_speed=P['obstacle_doubt_speed'],doubt_time=.7,pass_speed=P['obstacle_pass_speed'],brake_time=P['obstacle_brake_time'],obstacle_brake=P['obstacle_braking'],
      free_frames=P['obstacle_free_frames'],free_near=1.,hidden_drive=.1,rate=50.,obstacle_u=None,behind_count=P.get('obstacle_behind_count',0),steady_hits=P.get('obstacle_steady_hits',0),waited=0.,sure_echo=P['obstacle_far_echo'],echo_first='-u' in sys.argv)
    for k,x in v.items(): setattr(d,k,x)
    d.p=P
    d.new_lane()
    if '-c' in sys.argv: d.free_to=lambda: d.pose[0]+4.
    return d
FREE=[None]
box={'a0327':3.9,'b0327':7.66,'a0410':2.55,'b0410':5.8,'a0645':3.98,'b0645':7.70,'a0757':3.45,'b0757':6.2,'a0842':3.88,'b0842':6.78,'a2351':4.21,'b2351':7.28}
if __name__=='__main__':
    for n in box:
        f=f'/tmp/v4/us/ech/{n}.txt'
        if not os.path.exists(f): continue
        ech=open(f).read().split(); d=mk(0 if n[0]=='a' else 1, -9. if n[0]=='a' else box['a'+n[1:]]+.4); L.clear(); slow=[]; turn=None
        for q in ech:
            q,v=q.split('@'); u,m=map(float,q.split('/')); V[0]=float(v) if v else 1.; d.pose=(u,0.,0.)
            d.on_obstacle(Float64(data=m))
            for _ in range(3):
                a=d.obstacle_ahead(u)
                lim=min(d.approach_limit(u),d.doubt_limit(u))
                if a: break
            if u>.3 and lim<1.3: slow.append((u,lim))
            if a: turn=u; at=d.obstacle_u; break
        print(f"{n} {'TURNS at u %.2f, for %.2f, box really %.2f: %s'%(turn,at,box[n],'OK' if abs(at-box[n])<.3 else 'WRONG') if turn else 'no turn in the record'}; limit<1.3: "+' '.join(f'{u:.2f}:{l:.1f}' for u,l in slow[:60]))
        if '-l' in sys.argv: print('    ','| '.join(L))
