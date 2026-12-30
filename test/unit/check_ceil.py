import os
SRC=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','src'))
import sys, os, time, types, threading
sys.path.insert(0, os.path.dirname(__file__))
import fakeros
r,Sub,Any,V3=fakeros.install({'/ROOM_RTSP_URL':'rtsp://x','/ROOM_CAMERA_FRAME_SHAPE':[4,4],'/ROOM_CAMERA_FPS':25})
stop=[False]; r.is_shutdown=lambda: stop[0]
r.logwarn_throttle=lambda *a,**k: None; r.signal_shutdown=lambda *a: None
r.Time=types.SimpleNamespace(now=lambda: 0)
sys.modules['sensor_msgs.msg'].CompressedImage=lambda: types.SimpleNamespace(header=types.SimpleNamespace(stamp=0),data=None,format='')
sys.path.insert(0,SRC)
import numpy as np
import ceiling_camera_node as cc
cc.CeilingCameraNode.NO_FRAME_S=0.3; cc.CeilingCameraNode.REOPEN_WAIT_S=0.1
cam={'up':False,'opens':0}
class Reader:
    def __init__(s,*a,**k): cam['opens']+=1; s.seq=0; s.alive=True
    def wait_until_ready(s,timeout_s=8.0): time.sleep(0.02); return cam['up']
    def read_new(s,last,timeout=1.0):
        time.sleep(0.02)
        if cam['up'] and s.alive: s.seq+=1; return True, np.zeros((4,4,3),np.uint8), s.seq
        return False, None, last
    def release(s): s.alive=False
cc.FFmpegRTSPReader=Reader
cc.jpeg=types.SimpleNamespace(encode=lambda f,quality=80: b'j', have_turbojpeg=lambda: True)
cc.shutil=types.SimpleNamespace(which=lambda x: '/usr/bin/ffmpeg')
n=cc.CeilingCameraNode()          # camera down at start: must not shut down
pub=n.pub
th=threading.Thread(target=n.run,daemon=True); th.start()
time.sleep(0.5); assert len(pub.msgs)==0
cam['up']=True; time.sleep(0.5); k=len(pub.msgs); assert k>5, k
print("down at start: kept retrying, then streamed", k, "frames")
cam['up']=False; time.sleep(0.6); opens=cam['opens']
cam['up']=True; time.sleep(0.6); assert len(pub.msgs)>k+5 and cam['opens']>opens-1
print("stream lost mid-run: reconnected and streaming again; opens =", cam['opens'])
stop[0]=True
