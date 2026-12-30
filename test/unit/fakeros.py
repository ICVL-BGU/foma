import sys, types, time, threading
def install(params):
    r=types.ModuleType('rospy')
    r.get_param=lambda k,d=None: params.get(k,d)
    r.get_name=lambda:'/csv_writer_fish_location'
    r.Service=lambda *a,**k:None
    class Pub:
        def __init__(s,*a,**k): s.msgs=[]
        def publish(s,m): s.msgs.append(m)
    r.Publisher=Pub
    class Sub:
        def __init__(s,*a,**k): s.cb=a[2]; Sub.all.append(s)
        def unregister(s): Sub.all.remove(s)
    Sub.all=[]
    r.Subscriber=Sub
    r.on_shutdown=lambda f:None
    r.is_shutdown=lambda:False
    r.sleep=lambda t: time.sleep(t)
    for n in 'loginfo logwarn logerr logdebug'.split(): setattr(r,n,lambda *a,**k:None)
    r.logwarn_throttle=lambda *a,**k:None
    class T:
        def __init__(s,x=0.0): s.x=x
        def to_sec(s): return s.x
    r.Time=T
    sys.modules['rospy']=r
    def mod(name, **attrs):
        m=types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name]=m; return m
    class Any:
        def __init__(s,*a,**k): s.__dict__.update(k)
    class V3:
        def __init__(s,x=0,y=0,z=0): s.x,s.y,s.z=x,y,z
        def __eq__(s,o): return (s.x,s.y,s.z)==(o.x,o.y,o.z)
    mod('foma'); mod('foma.srv',String=Any,StringRequest=Any,StringResponse=Any,Write=Any,WriteRequest=Any,WriteResponse=Any)
    mod('foma.msg',FomaLocation=Any,TrialEvent=Any)
    mod('geometry_msgs'); mod('geometry_msgs.msg',Twist=Any,Vector3=V3,TwistStamped=Any)
    mod('sensor_msgs'); mod('sensor_msgs.msg',LaserScan=Any)
    mod('std_srvs'); mod('std_srvs.srv',Trigger=Any,TriggerRequest=Any,TriggerResponse=Any)
    return r, Sub, Any, V3
