import ast, os, sys, types, re, random, tempfile, json, math
SRC=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','src'))
os.environ['FOMA_PROTOCOL_DIR']=tempfile.mkdtemp()
sys.path.insert(0,SRC+'/etc')
import protocol as P
# ---- protocol module
d=P.default_protocol(); assert P.validate(d)==[] and d['reset']['return_to']=='manual'
for rt in P.RETURN_TO_CHOICES:
    x=P.default_protocol(); x['name']='t_'+rt; x['reset']['return_to']=rt
    x['reset']['rotate']={'enabled':True,'steps':'full','direction':'random','num_rotations':'random'}
    path=P.save(x); assert P.load(path)['reset']['return_to']==rt
bad=P.default_protocol(); bad['reset']['return_to']='moon'; assert P.validate(bad)
assert len(P.list_protocols())==4
print("protocol module: defaults valid (return manual), save/load all options, validation ok")

# ---- extract MainWindow methods
src=open(SRC+'/gui_node.py').read(); tree=ast.parse(src)
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='MainWindow')
want={'__reset_cfg','__start_reset_sequence','__cancel_reset_sequence','__reset_next_step','__reset_step_ended',
      '__return_target','__apply_reset_return','__apply_reset_rotation','__update_rotate_result',
      '__update_go_home_result','__on_fish_fed',
      '__return_drive_to_fish','__start_setup','__give_fish_control','__fish_may_drive','__apply_lights'}
fns=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in want]
assert len(fns)==len(want), {f.name for f in fns}^want
import textwrap
_lines=src.splitlines()
code='class W:\n'+'\n'.join(textwrap.indent(textwrap.dedent('\n'.join(_lines[f.lineno-1-len(f.decorator_list):f.end_lineno])),'    ') for f in fns)
code=code.replace('self.__','self._MainWindow__').replace("'_MainWindow__","'_MainWindow__")
code=re.sub(r'def __(\w+)\(', r'def _MainWindow__\1(', code)
timers=[]
ns={'protocol_mod':P,'re':re,'math':math,'StringMsg':lambda x: x,'Vector3':lambda *a: a,'Float32':lambda x:x,
    'time':__import__('time'),'QTimer':types.SimpleNamespace(singleShot=lambda ms,f: timers.append(f)),'rospy':None}
exec(code,ns); W=ns['W']
class Pub:
    def __init__(s): s.msgs=[]
    def publish(s,m): s.msgs.append(m)
def make(proto=None):
    w=W(); calls=[]
    a=lambda **k: [setattr(w,'_MainWindow__'+n,v) for n,v in k.items()]
    a(active_protocol=proto, reset_steps=[], reset_step_running=None, cam_align_offset=90.0, cam_heading=0.0,
      video_turn_sign=-1.0, cam_rotation_pub=Pub(), control_mode_pub=Pub(), motor_control_vector=Pub(),
      ongoing_trial=True, fish_done=False, fish_started=True, setup_running=False, current_trial=1,
      trial_start_time=None, trial_timer=types.SimpleNamespace(start=lambda ms: calls.append(('timer',ms))),
      trial_timer_value_label=types.SimpleNamespace(setText=lambda t:None), dim_lights=lambda b: calls.append(('light',b)),
      lights_slider=types.SimpleNamespace(blockSignals=lambda b:None,setValue=lambda v:None), control_mode='trial', manual_control_window=None,
      go_home_active=False, goto_in_trial=False, rotate_active=False, rotate_button=types.SimpleNamespace(setToolTip=lambda t:None))
    a(go_home_enable=lambda on: calls.append(('home',on)),
      go_to=lambda x,y,n: (calls.append(('goto',round(x,3),round(y,3))), types.SimpleNamespace(success=True,message='',x=x,y=y))[1],
      rotate_quarter_turns=lambda q: (calls.append(('rot',q)), types.SimpleNamespace(result=True))[1],
      motor_set_speed=lambda v: None, motor_set_mode=lambda m: calls.append(('mode',m)))
    w._MainWindow__log_event=lambda *x: calls.append(('event',x[0]))
    w._MainWindow__session_log=lambda *x: None
    w.logwarn=lambda m: calls.append(('warn',m)); w.loginfo=lambda m: None
    w.statusBar=lambda: types.SimpleNamespace(showMessage=lambda *a: calls.append(('status',a[0])))
    return w,calls
def proto(rt,rot=None):
    p=P.normalize({'reset':{'return_to':rt}})
    if rot: p['reset']['rotate']=dict(enabled=True,**rot)
    return p
def go_home_done(w,status='success'):
    w._MainWindow__update_go_home_result(f"go_home {status} (err=0.0, 1.0s)")
    while timers: timers.pop(0)()
def rot_done(w,status,req,ach):
    w._MainWindow__update_rotate_result(f"{status}: {req:+.1f} deg requested, {ach:+.1f} achieved, 0 trim(s)")

# no protocol: Reset moves nothing
w,c=make(None); w._MainWindow__fish_started=False; w._MainWindow__start_setup(); assert not [x for x in c if x[0] in('home','goto','rot')]
print("no protocol: Reset doesn't move the robot")
# setup_start is logged before the setup lights (operator test checks order)
w,c=make(proto('center')); w._MainWindow__fish_started=False; w._MainWindow__start_setup()
ev=[x[1] for x in c if x[0]=='event']
assert 'setup_start' in ev and ('light_control' not in ev or ev.index('setup_start')<ev.index('light_control')), ev
print("setup_start logged before setup lights")
# center then rotate cw 2 quarters, sequential
w,c=make(proto('center',dict(steps='quarter',direction='cw',num_rotations=2)))
w._MainWindow__fish_started=False; w._MainWindow__start_setup()
assert [x for x in c if x[0] in('home','rot')]==[('home',True)], c
go_home_done(w)
assert ('rot',-2.0) in c, c
rot_done(w,'success',-180,-179.0)
assert w._MainWindow__reset_step_running is None
print("center + 2 quarter CW: Go Home, then rotate -2 only after Go Home finished; done")
# custom / random -> go_to
w,c=make(P.normalize({'reset':{'return_to':'custom','custom_xy':[0.3,0.7]}})); w._MainWindow__fish_started=False; w._MainWindow__start_setup()
assert ('goto',0.3,0.7) in c
random.seed(1); w,c=make(proto('random')); w._MainWindow__fish_started=False; w._MainWindow__start_setup()
g=[x for x in c if x[0]=='goto'][0]; assert 0.2<=g[1]<=0.8 and 0.2<=g[2]<=0.8
print("custom -> Go To (0.3,0.7); random -> Go To", g[1:], "inside margins")
# full turn = 4 quarters, ccw positive
w,c=make(proto('manual',dict(steps='full',direction='ccw',num_rotations=1))); w._MainWindow__fish_started=False; w._MainWindow__start_setup()
assert ('rot',4.0) in c
print("manual + 1 full CCW: no return, rotate +4 quarters")
# cancelled return -> no rotation
w,c=make(proto('center',dict(steps='quarter',direction='cw',num_rotations=1)))
w._MainWindow__fish_started=False; w._MainWindow__start_setup(); go_home_done(w,'cancelled')
assert not [x for x in c if x[0]=='rot']
print("Go Home stopped by operator: rotation not started")
# failed return (timeout) -> continues to rotation
w,c=make(proto('center',dict(steps='quarter',direction='cw',num_rotations=1)))
w._MainWindow__fish_started=False; w._MainWindow__start_setup(); go_home_done(w,'timeout')
assert ('rot',-1.0) in c
print("Go Home timed out: rotation still runs")
# unrelated go_home result doesn't start anything
w,c=make(None); go_home_done(w); assert not [x for x in c if x[0]=='rot']
# Go To refused -> skips to rotation
w,c=make(P.normalize({'reset':{'return_to':'custom','rotate':{'enabled':True,'steps':'quarter','direction':'ccw','num_rotations':1}}}))
w._MainWindow__go_to=lambda x,y,n: types.SimpleNamespace(success=False,message='busy',x=x,y=y)
w._MainWindow__fish_started=False; w._MainWindow__start_setup(); assert ('rot',1.0) in c
print("Go To refused: skips straight to rotation")
# feed ends fish control
w,c=make(None); w._MainWindow__on_fish_fed()
assert ('mode','idle') in c and w._MainWindow__fish_done and w._MainWindow__control_mode_pub.msgs==['idle']
n=len(c); w._MainWindow__on_fish_fed(); assert len(c)==n   # second feed: nothing
w._MainWindow__goto_in_trial=True; w._MainWindow__return_drive_to_fish(); assert ('mode','trial') not in c
print("feed while fish drives: idle, logged; later Go To end doesn't hand back to fish")
for k,v in dict(control_mode='joystick',ongoing_trial=False,go_home_active=True,rotate_active=True,manual_control_window=object()).items():
    w,c=make(None); setattr(w,'_MainWindow__'+k,v); w._MainWindow__on_fish_fed()
    assert ('mode','idle') not in c, k
print("feed when the fish doesn't drive (joystick, no trial, Go Home, turn, manual window): no change")

# ---- setup at Start: lights off, move, rotate, lights on, then fish
w,c=make(proto('center',dict(steps='quarter',direction='cw',num_rotations=1)))
w._MainWindow__fish_started=False; w._MainWindow__start_setup()
k=[x for x in c if x[0] in('light','home','rot','mode','timer')]
assert k==[('light',0),('home',True)], k
assert not w._MainWindow__fish_may_drive()
go_home_done(w); rot_done(w,'success',-90,-89.0)
k=[x for x in c if x[0] in('light','home','rot','mode','timer')]
assert k==[('light',0),('home',True),('rot',-1.0),('light',255),('mode','trial'),('timer',1000)], k
assert w._MainWindow__fish_may_drive() and w._MainWindow__control_mode_pub.msgs[-1]=='trial'
print("Start setup: lights off -> Go Home -> rotate -> lights on -> fish drives, timer starts")
# no moves: no flicker, fish at once
w,c=make(None); w._MainWindow__fish_started=False; w._MainWindow__start_setup()
assert [x for x in c if x[0]=='light']==[('light',255)] and ('mode','trial') in c
print("no setup moves: lights straight to trial state, fish drives")
# cancelled during setup: fish not given control
w,c=make(proto('center')); w._MainWindow__fish_started=False; w._MainWindow__start_setup()
go_home_done(w,'cancelled')
assert ('mode','trial') not in c and not w._MainWindow__setup_running and not w._MainWindow__fish_may_drive()
print("setup cancelled: fish does not get control")
# dim trial lights
p=proto('center'); p['reset']['lights']={'state':'off','trial_state':'dim','dim_level':0.5}
assert P.validate(p)==[]
w,c=make(p); w._MainWindow__fish_started=False; w._MainWindow__start_setup(); go_home_done(w)
assert ('light',128) in c
print("trial lights dim 0.5 -> 128")
# old protocol file (no trial_state) still loads
old=P.default_protocol(); del old['reset']['lights']['trial_state']; old['name']='old'
json.dump(old,open(os.path.join(os.environ['FOMA_PROTOCOL_DIR'],'old.json'),'w'))
assert P.load(os.path.join(os.environ['FOMA_PROTOCOL_DIR'],'old.json'))['reset']['lights']['trial_state']=='on'
print("old protocol file without trial_state loads (trial lights on)")
