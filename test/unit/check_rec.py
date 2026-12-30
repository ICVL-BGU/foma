import os
SRC=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','src'))
import sys, os, time, types, tempfile, threading
sys.path.insert(0, os.path.dirname(__file__))
import fakeros
r,Sub,Any,V3=fakeros.install({'/ROOM_RTSP_URL':'rtsp://x'})
r.get_name=lambda:'/room_recorder'
stop=[False]; r.is_shutdown=lambda: stop[0]
r.logwarn_throttle=lambda *a,**k: None
sys.path.insert(0,SRC)
import room_recorder_node as rr
rr.RoomRecorderNode.RESTART_WAIT_S=0.2
mode={'cmd':'drop'}
def pipe(self, path):
    if mode['cmd']=='drop':   # writes video, then the stream drops
        return ['sh','-c',f'echo video > "{path}"; sleep 0.3; exit 1']
    if mode['cmd']=='down':   # camera unreachable: exits at once, no file
        return ['sh','-c','exit 1']
    return ['sh','-c',f'echo video > "{path}"; trap "exit 0" INT; while true; do sleep 0.05; done']
rr.RoomRecorderNode._RoomRecorderNode__build_pipeline=pipe
n=rr.RoomRecorderNode(); sw=n._RoomRecorderNode__set_write
d=tempfile.mkdtemp()
sw(Any(msg='start',folder=d)); time.sleep(0.45); mode['cmd']='down'; time.sleep(1.0)
before=sorted(f for f in os.listdir(d) if f.endswith('.mp4'))
time.sleep(1.5)   # camera still down: many retries
during=sorted(f for f in os.listdir(d) if f.endswith('.mp4'))
assert during==before and len(before)>=2, (before, during)
mode['cmd']='ok'; time.sleep(0.6)
files=sorted(f for f in os.listdir(d) if f.endswith('.mp4'))
assert len(files)==len(before)+1 and all(os.path.getsize(os.path.join(d,f))>0 for f in files), files
sw(Any(msg='stop')); 
assert n._RoomRecorderNode__proc is None
print("room recorder ok: dropped stream -> part2, outage -> no extra files, stop clean:", files)
d2=tempfile.mkdtemp(); d3=tempfile.mkdtemp()
sw(Any(msg='start',folder=d2)); time.sleep(0.2); sw(Any(msg='start',folder=d3)); time.sleep(0.2)
assert os.listdir(d3) and n._RoomRecorderNode__folder==d3
sw(Any(msg='stop')); stop[0]=True
print("double start ok: second folder recording, first stopped")
