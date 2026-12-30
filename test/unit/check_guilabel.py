import os
SRC=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','src'))
import ast, time, types
src=open(SRC+'/gui_node.py').read()
tree=ast.parse(src)
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='MainWindow')
fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='__refresh_lidar_status')
mod=ast.Module(body=[fn],type_ignores=[])
# name-mangle like Python does inside the class
import textwrap
lines=src.splitlines()
code=textwrap.dedent('\n'.join(lines[fn.lineno-1:fn.end_lineno])).replace('self.__','self._MainWindow__').replace('def __refresh','def refresh')
ns={'time':time}; exec(code,ns)
class L:
    def setText(s,t): s.t=t
    def setStyleSheet(s,c): s.c=c
w=types.SimpleNamespace(_MainWindow__lidar_seen_t=None,_MainWindow__lidar_status=None,_MainWindow__lidar_label_state=None,
   _MainWindow__blocked_directions=[1,2],_MainWindow__lidar_status_value_label=L(),LIDAR_SILENT_S=0.5)
r=lambda: (ns['refresh_lidar_status'](w), w._MainWindow__lidar_status_value_label.t)[1]
assert r()=='lidar_node not publishing' and w._MainWindow__blocked_directions is None
w._MainWindow__lidar_seen_t=time.monotonic(); w._MainWindow__lidar_status='ok'; w._MainWindow__blocked_directions=[1]
assert r()=='OK' and w._MainWindow__blocked_directions==[1] and 'green' in w._MainWindow__lidar_status_value_label.c
w._MainWindow__lidar_status='sensor_lost'; assert r()=='Sensor not measuring' and w._MainWindow__blocked_directions is None
w._MainWindow__lidar_status='ok'; w._MainWindow__lidar_seen_t=time.monotonic()-1; assert r()=='lidar_node not publishing'
w._MainWindow__lidar_status='reconnecting'; assert r()=='Lost - reconnecting'
print("GUI LIDAR label: OK / not publishing / sensor lost / reconnecting all correct; stale obstacles cleared")
