import os
SRC=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','src'))
import sys, os, time, types, threading, tempfile
sys.path.insert(0, os.path.dirname(__file__))
import fakeros
r,Sub,Any,V3=fakeros.install({'~topic':'fish_camera/image','~msg_type':'CompressedImage','~filename':'foma_video.mp4','~fps':20,'~frame_shape':[4,4]})
r.get_name=lambda:'/video_writer_foma'
sys.modules['sensor_msgs.msg'].Image=Any; sys.modules['sensor_msgs.msg'].CompressedImage=Any
sys.modules['cv_bridge']=types.SimpleNamespace(CvBridge=Any)
sys.path.insert(0,SRC)
import numpy as np
import video_writer_node as vw
released=[]
class W:
    n=0
    def __init__(s,path,fps,size): W.n+=1; s.id=W.n; s.path=path; s.frames=0
    def isOpened(s): return True
    def write(s,f): s.frames+=1
    def release(s): time.sleep(0.3); released.append(s.id)
vw.FFmpegNVENCWriter=W
vw.jpeg=types.SimpleNamespace(decode=lambda d: np.zeros((4,4,3),np.uint8))
n=vw.VideoWriterNode(); sw=n._VideoWriterNode__set_write
a,b=tempfile.mkdtemp(),tempfile.mkdtemp()
sw(Any(msg='start',folder=a,stamp=r.Time(1)))
cb=Sub.all[-1].cb
for _ in range(5): cb(Any(data=b''))
sw(Any(msg='stop',stamp=r.Time(2)))
sw(Any(msg='start',folder=b,stamp=r.Time(3)))   # immediately
cur=n._VideoWriterNode__video_writer
assert cur is not None and cur.id==2 and cur.path.startswith(b)
assert released==[1], released
cb=Sub.all[-1].cb
for _ in range(3): cb(Any(data=b''))
sw(Any(msg='stop',stamp=r.Time(4))); time.sleep(0.6)
assert released==[1,2], released
print("video writer ok: trial 1 closed before trial 2 started; trial 2 untouched")
# double start without stop
sw(Any(msg='start',folder=a,stamp=r.Time(5))); sw(Any(msg='start',folder=b,stamp=r.Time(6)))
assert released==[1,2,3] and len(Sub.all)==1, (released,len(Sub.all))
print("double start ok: previous video finished, one subscriber")
