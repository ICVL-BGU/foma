import sys, os, types, math
sys.path.insert(0, os.path.dirname(__file__))
import fakeros
P={'/FOMA_CAMERA_FRAME_SHAPE':[640,640],'/DIRECTION_EPSILON':30,'/SAFETY_DISTANCE':300,
   '/MOTOR_TOP_BOTTOM_RESET':1,'/MOTOR_RIGHT_LEFT_RESET':2,'/MOTOR_PORT':'x','/MOTOR_SPEED':127,
   '/LIDAR_STALE_S':0.03}
for k in 'TOP BOTTOM LEFT RIGHT'.split():
    P[f'/MOTOR_{k}_CHA']=1; P[f'/MOTOR_{k}_CHB']=2
r,Sub,Any,V3=fakeros.install(P)
clock=[1000.0]
class Dur(float):
    def to_sec(s): return float(s)
class T:
    def __init__(s,x=0.0): s.x=float(x)
    def to_sec(s): return s.x
    def __sub__(s,o): return Dur(s.x-o.x)
T.now=staticmethod(lambda: T(clock[0]))
r.Time=T; r.get_time=lambda: clock[0]
r.logwarn_throttle=lambda *a,**k:None; r.logerr_throttle=lambda *a,**k:None
class Rate:
    def __init__(s,*a): pass
r.Rate=Rate
def mod(n,**a):
    m=types.ModuleType(n); m.__dict__.update(a); sys.modules[n]=m
class Msg:
    def __init__(s,*a,**k):
        s.__dict__.update(k)
        if a: s.data=a[0]
mod('std_msgs'); mod('std_msgs.msg',Bool=Msg,Float32=Msg,Header=Msg,String=Msg)
sys.modules['geometry_msgs.msg'].Twist=Msg; sys.modules['geometry_msgs.msg'].TwistStamped=Msg
sys.modules['sensor_msgs.msg'].LaserScan=Msg
mod('std_srvs.srv',SetBool=Msg,SetBoolRequest=Msg,SetBoolResponse=Msg,Trigger=Msg,TriggerRequest=Msg,TriggerResponse=Msg)
fs=sys.modules['foma.srv']; fs.Float=fs.FloatRequest=fs.FloatResponse=Msg
class BadPinFactory(Exception): pass
mod('gpiozero',BadPinFactory=BadPinFactory)
calls=[]
class MC:
    def __init__(s,**k):
        s.encoderLeft=s.encoderRight=s.encoderTop=s.encoderBottom=types.SimpleNamespace(steps=0)
    def reset_encoders(s): pass
    def move_by_components(s,h,v): calls.append(('m',h,v,0.0))
    def move(s,h,v,rot): calls.append(('m',h,v,rot))
    def rotate(s,z): calls.append(('r',z))
    def shutdown(s): pass
SRC=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','src'))
sys.path.insert(0,SRC)
import importlib
etc=importlib.import_module('etc')
mod('etc.MotorControl',MotorControl=MC,__all__=['MotorControl'])
class Rot:
    active=False
    def __init__(s,cb): pass
    def on_scan(s,x): pass
    def request_cancel(s,w): pass
    def shutdown(s): pass
mod('etc.rotation',Rotator=Rot)
import motor_control_node as mcn
n=mcn.MotorControlNode()
tick=n._MotorControlNode__tick
vec=n._MotorControlNode__handle_vector
upd=n._MotorControlNode__update_lidar
def scan(age=0.0, rng=3000.0):
    upd(Msg(ranges=[rng]*360, header=Msg(stamp=T(clock[0]-age))))
def step(k=1, dt=0.02, fresh=True):
    for _ in range(k):
        clock[0]+=dt
        if fresh: scan()
        vec(V3(1,0,0)); tick()
def last(): return calls[-1]
# 1 no scans: no translation
for _ in range(10): clock[0]+=0.02; vec(V3(1,0,0)); tick()
assert all(c[1]==0 and c[2]==0 for c in calls if c[0]=='m'), calls[-3:]
print("1 no LIDAR scan: wheels stay at 0")
# 2 fresh scans: ramps up
step(40)
assert last()[1]>0.9, last()
print("2 fresh scans: drives, h =", round(last()[1],2))
# 3 blip: 50 ms late -> zero this tick, ramp kept
cur=n._MotorControlNode__current_h
clock[0]+=0.05; vec(V3(1,0,0)); tick()
assert last()[1]==0 and last()[2]==0, last()
assert n._MotorControlNode__current_h==cur
step(1)
assert last()[1]>0.9, last()
print("3 one late scan (50 ms): one zero tick, then full speed again (no re-ramp)")
# 4 long outage: ramp resets
clock[0]+=0.2; vec(V3(1,0,0)); tick()
assert n._MotorControlNode__current_h==0
step(1); assert last()[1]<0.1, last()
print("4 outage 200 ms: stops, ramps up from 0 afterwards")
# 5 obstacle in front blocks forward
step(5, fresh=False) if False else None
clock[0]+=0.02; scan(rng=100.0); vec(V3(1,0,0)); tick()
assert last()[1]==0
print("5 obstacle at 100 mm: blocked")
# 6 bypass: drives with no scans
n._MotorControlNode__set_bypass(True)
for _ in range(40): clock[0]+=0.02; vec(V3(1,0,0)); tick()
assert last()[1]>0.9
n._MotorControlNode__set_bypass(False)
print("6 LIDAR bypassed: drives without scans")
# 7 speed 0 + heading hold on: no rotation mixed in
n._MotorControlNode__hold_enabled=True; n._MotorControlNode__hold_auto=False
n._MotorControlNode__speed=0.0
calls.clear()
for _ in range(20): clock[0]+=0.02; scan(); vec(V3(1,0,0)); tick()
assert all(c[0]=='m' and c[1]==0 and c[2]==0 and c[3]==0 for c in calls), calls[-3:]
print("7 speed 0 with heading hold on: wheels fully still")
