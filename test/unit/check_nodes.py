import sys, os, threading, time, csv, importlib, tempfile
sys.path.insert(0, os.path.dirname(__file__))
SRC=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','src'))
import fakeros
params={'/FEEDER_HOLE_OFFSET_ANGLE_DIVISOR':24,'/FEEDER_STEPS_PER_REVOLUTION':200,'/FEEDER_DIR_PIN':1,
 '/FEEDER_STEP_PIN':2,'/FEEDER_ENABLE_PIN':3,'/FEEDER_RPM':10,'/FEEDER_MICROSTEPS':1,
 '~topic':'fish_detection/state','~msg_type':'TwistStamped','~filename':'fish_location.csv',
 '~fields':['time','x','y','angle','detected'],'~data_type':'fish_state',
 '/ROOM_CAMERA_FRAME_SHAPE':[100,100],'/ROOM_MAP_FRAME_SHAPE':[100,100]}
r,Sub,Any,V3=fakeros.install(params)
sys.path.insert(0,SRC); sys.path.insert(0,SRC+'/etc')

# --- feeder: overlapping requests must never move at once, order kept
active=[0]; peak=[0]; log=[]
class Stepper:
    def __init__(s,*a): pass
    def begin(s,*a): pass
    def rotate(s,deg):
        active[0]+=1; peak[0]=max(peak[0],active[0]); time.sleep(0.01); log.append(deg); active[0]-=1
import types; sys.modules['PololuStepper']=types.SimpleNamespace(DRV8834=Stepper)
import feeder_node
f=feeder_node.FeederNode()
res=[]
ts=[threading.Thread(target=lambda: res.append(f.feed(None).success)) for _ in range(5)]+[threading.Thread(target=lambda: res.append(f.reverse(None).success))]
for t in ts: t.start()
for t in ts: t.join()
assert peak[0]==1 and all(res) and log.count(15.0)==5 and log.count(-15.0)==1, (peak,res,log)
f.empty(None)
assert f.feed(None).success is False and f.empty(None).success is False
time.sleep(0.2+24*0.12)
assert f.feed(None).success is True
assert peak[0]==1 and log.count(15.0)==5+24+1, log
print("feeder ok: never two moves at once; feeds during Empty refused, work after;", len(log), "moves")

# --- csv writer: double start -> one subscriber, rows once; fish rows
import csv_writer_node as cw
d=tempfile.mkdtemp(); d2=tempfile.mkdtemp()
w=cw.CSVWriterNode()
set_write=w._CSVWriterNode__set_write
set_write(Any(msg='start',folder=d)); set_write(Any(msg='start',folder=d2))
assert len(Sub.all)==1, len(Sub.all)
cb=Sub.all[0].cb
def msg(t,x,y,ax,ay,z): return Any(header=Any(stamp=r.Time(t)),twist=Any(linear=V3(x,y,z),angular=V3(ax,ay,0)))
cb(msg(1.0,10,20,1,0,1.0)); cb(msg(2.0,10,20,1,0,0.0)); cb(msg(3.0,0,0,0,0,0))
set_write(Any(msg='stop'))
cb(msg(4.0,1,1,1,0,1))   # after stop: ignored, no crash
rows=list(csv.reader(open(os.path.join(d2,'fish_location.csv'))))
print(rows)
assert rows[0]==['time','x','y','angle','detected']
assert rows[1]==['1.0','10','20','0.0','1'] and rows[2][-1]=='0' and rows[3][1]=='nan'
assert len(rows)==4
first=list(csv.reader(open(os.path.join(d,'fish_location.csv'))))
assert first==[['time','x','y','angle','detected']]
# old 4-column config: same rows as before (no nan row, no column)
params['~fields']=['time','x','y','angle']; w2=cw.CSVWriterNode(); d3=tempfile.mkdtemp()
w2._CSVWriterNode__set_write(Any(msg='start',folder=d3)); cb=Sub.all[-1].cb
cb(msg(1.0,10,20,1,0,1.0)); cb(msg(3.0,0,0,0,0,0)); w2._CSVWriterNode__set_write(Any(msg='stop'))
assert list(csv.reader(open(os.path.join(d3,'fish_location.csv'))))==[['time','x','y','angle'],['1.0','10','20','0.0']]
print("csv writer ok")

# --- robot location: detected column; nan until the first detection
params.update({'~topic':'localization/location','~msg_type':'FomaLocation','~filename':'foma_location.csv',
 '~data_type':'foma_location','~fields':['time','x_w','y_w','x_i','y_i','detected']})
def loc(t,x,y,z): return Any(header=Any(stamp=r.Time(t)),image=V3(x,y,0),world=V3(x,y,z))
def record(msgs):
    w=cw.CSVWriterNode(); d=tempfile.mkdtemp(); w._CSVWriterNode__set_write(Any(msg='start',folder=d))
    for m in msgs: Sub.all[-1].cb(m)
    w._CSVWriterNode__set_write(Any(msg='stop'))
    return list(csv.reader(open(os.path.join(d,'foma_location.csv'))))
got=record([loc(1.0,0,0,0.0),loc(2.0,0.5,0.25,1.0),loc(3.0,0.5,0.25,0.0)])
assert got[1]==['1.0','nan','nan','nan','nan','0'], got
assert got[2]==['2.0','50.0','25.0','50.0','25.0','1'] and got[3]==['3.0','50.0','25.0','50.0','25.0','0'], got
params['~fields']=['time','x_w','y_w','x_i','y_i']      # old config: old rows
assert record([loc(2.0,0.5,0.25,1.0)])[1]==['2.0','50.0','25.0','50.0','25.0']
print("robot location detected column ok")

# --- new fish file through trial_data + sidebyside filter
import trial_data, numpy as np
os.utime
st,msg_=trial_data.convert_trial(d2)
assert st=='converted', msg_
dd=trial_data.load(d2)['fish_location']
assert dd['detected'].tolist()==[1,0,0] and np.isnan(dd['x'][2])
import math
rows=trial_data.read_rows(d2,'fish_location')
kept=[r for r in rows if all(math.isfinite(v) for v in r[:4])]
assert len(kept)==2
print("hdf5 + sidebyside filter ok")
