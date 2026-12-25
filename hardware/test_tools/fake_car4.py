"""fake ESP32 on a pty + rendered camera with 3 tapes and a box + ultrasonic with floor echoes. Not shipped."""
import sys
sys.argv=['x','/tmp/v4ws/src/amr_ackermann_sim']; sys.path.insert(0,'/tmp/v4')
src=open('/tmp/t/fake_car.py').read().replace('/tmp/ws/install','/tmp/v4ws/install').replace('/tmp/t/pty','/tmp/v4/pty4')
src=src[:src.index('class FakeLane')]
exec(src.replace("X=0.0, Y=0.0, th=0.0","X=0.0, Y=0.02, th=math.radians(2)").replace("OBST = [","OBST = [] and ["))
P_=P; T_,L_=T,L
from t2 import *
P,T,L=P_,T_,L_
from sensor_msgs.msg import Image,CameraInfo
W=.38; params=load(); cam=Cam2(params,D(-2.5),D(2.9),D(0)); BOX=[box(1.8,0,30)]; CL=clut(5,3.7); RR=random.Random(4)
def ultrasonic():
    r=us_read(RR,st['X'],st['Y'],st['th'],.31,BOX,CL); return 0xFFFF if r>3.9 else int(1000*r)
threading.Thread(target=esp_loop,daemon=True).start()
rclpy.init(); n=Node('camera')
p=n.create_publisher(Image,'/camera/image_raw',1); pi=n.create_publisher(CameraInfo,'/camera/camera_info',1)
def tick():
    g=cv2.resize(cam.shot2(st['X'],st['Y'],st['th'],W,.31+.03+3.7,BOX),(640,480),interpolation=cv2.INTER_LINEAR)
    m=Image(height=480,width=640,encoding='bgr8',step=1920,data=cv2.cvtColor(g,cv2.COLOR_GRAY2BGR).tobytes()); m.header.stamp=n.get_clock().now().to_msg()
    p.publish(m); i=CameraInfo(width=640,height=480); i.header.stamp=m.header.stamp; pi.publish(i)
n.create_timer(1/20,tick)
n.create_timer(1.0,lambda: print(f"X={st['X']:.2f} Y={100*st['Y']:+.1f}cm th={math.degrees(st['th']):+.1f} v={(st['vl']+st['vr'])/2:.2f} us={st['us']}",flush=True))
rclpy.spin(n)
