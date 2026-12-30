import os
SRC=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','src'))
import sys, os, time, types, threading
sys.path.insert(0, os.path.dirname(__file__))
import fakeros
r,Sub,Any,V3=fakeros.install({'/LIDAR_OFFSET':0,'/LIDAR_PORT':'x','/LIDAR_PORT_SPEED':1,'/SAFETY_DISTANCE':300})
class T(float):
    def to_sec(s): return float(s)
    def __sub__(s,o): return T(float(s)-float(o))
r.Time=types.SimpleNamespace(now=lambda: T(time.time()))
stop=[False]
r.is_shutdown=lambda: stop[0]
class Rate:
    def __init__(s,hz): s.p=1/hz
    def sleep(s): time.sleep(s.p)
r.Rate=Rate
mode={'connect_fail':3,'meas':0,'crash_after':None}
class RPLidarException(Exception): pass
class RPLidar:
    def __init__(s,*a,**k):
        if mode['connect_fail']>0:
            mode['connect_fail']-=1; raise RPLidarException("Failed to connect")
    def stop(s): pass
    def start(s): pass
    def stop_motor(s): pass
    def reset(s): mode['resets']=mode.get('resets',0)+1
    def disconnect(s): pass
    def iter_measurements(s):
        n=0; quiet=0
        while True:
            n+=1
            if mode['crash_after'] and n>mode['crash_after']:
                mode['crash_after']=None; raise RPLidarException("Descriptor length mismatch")
            if mode['meas']==0:
                # the real driver raises when a read times out (timeout=3)
                time.sleep(0.01); quiet+=1
                if quiet>150: raise RPLidarException("read timeout")
                continue
            quiet=0
            time.sleep(0.002); yield (0,15,n%360,1000.0)
sys.modules['adafruit_rplidar']=types.SimpleNamespace(RPLidar=RPLidar,RPLidarException=RPLidarException)
sys.modules['std_msgs']=types.ModuleType('std_msgs')
class S:
    def __init__(s,d=''): s.data=d
sys.modules['std_msgs.msg']=types.SimpleNamespace(Int16MultiArray=Any,String=S)
class LS:
    def __init__(s): s.header=types.SimpleNamespace(stamp=None,frame_id=''); s.ranges=None
sys.modules['sensor_msgs.msg'].LaserScan=LS
sys.path.insert(0,SRC)
import lidar_node
lidar_node.RECONNECT_WAIT_S=0.05; lidar_node.CONNECT_GRACE_S=0.3; lidar_node.LOST_RESET_S=1.0
n=lidar_node.LIDARNode()
pub=n._LIDARNode__lidar_pub
sp=n._LIDARNode__status_pub
def statuses(): 
    out=[]
    for m in sp.msgs:
        if not out or out[-1]!=m.data: out.append(m.data)
    return out
th=threading.Thread(target=n.run,daemon=True); th.start()
time.sleep(0.5)
assert len(pub.msgs)==0, "published with no sensor data"
assert statuses()[:2]==['connecting','reconnecting'], statuses()
print("no sensor: nothing published; status", statuses())
mode['meas']=1; time.sleep(0.3)
k=len(pub.msgs); assert k>10, k
stamps=[m for m in pub.msgs]
assert statuses()[-1]=='ok', statuses()
print(f"connected after 3 failed attempts; {k} messages in 0.3 s; status ok")
mode['meas']=0; time.sleep(0.1); k2=len(pub.msgs); st=n.scan_msg.header.stamp; time.sleep(0.3)
assert len(pub.msgs)>k2+20, "100 Hz kept"
assert n.scan_msg.header.stamp==st and time.time()-float(st)>=0.25, 'stamp must freeze'
time.sleep(0.4); assert statuses()[-1]=='sensor_lost', statuses()
print("sensor silent: still 100 Hz, stamp frozen; status sensor_lost")
mode['meas']=1; mode['crash_after']=5; time.sleep(0.4)
assert len(pub.msgs)>k2+10
assert statuses()[-3:]==['reconnecting','ok'][-2:] or statuses()[-1]=='ok', statuses()
print("reconnected after a read error; status sequence", statuses())
# service lidar/reconnect: reset command sent, status reconnecting then ok
time.sleep(0.2); r0=mode.get('resets',0); k3=len(sp.msgs)
resp=n.reconnect(None); assert resp.success
time.sleep(0.5)
after=[m.data for m in sp.msgs[k3:]]
assert 'reconnecting' in after and after[-1]=='ok', after
assert mode.get('resets',0)==r0+1, mode
print("reconnect service: sensor reset, status", after)
# silent longer than LOST_RESET_S: node resets the sensor by itself
r1=mode['resets']; mode['meas']=0; time.sleep(2.5)
assert mode['resets']>r1, "no automatic reset when the sensor stayed silent"
mode['meas']=1; time.sleep(0.5); assert statuses()[-1]=='ok', statuses()
print("silent sensor: automatic reset, then ok again")
stop[0]=True
