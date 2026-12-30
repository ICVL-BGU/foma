"""light_dimmer_node: a failed write reopens the port and retries once;
light_dimmer/reconnect reopens the port; a missing port gives result False."""
import os, sys, types
SRC = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))
import fakeros
r, Sub, Any, V3 = fakeros.install({'/DIMMER_PORT': '/dev/light_dimmer', '/DIMMER_PORT_SPEED': 9600})
sys.modules['foma.srv'].Float = Any
sys.modules['foma.srv'].FloatRequest = Any
sys.modules['foma.srv'].FloatResponse = Any

state = {'opens': 0, 'present': True, 'fail_writes': 0, 'written': []}


class SerialException(Exception):
    pass


class Serial:
    def __init__(s, *a, **k):
        if not state['present']:
            raise SerialException("could not open port")
        state['opens'] += 1
        s.is_open = True

    def write(s, b):
        if state['fail_writes'] > 0:
            state['fail_writes'] -= 1
            raise SerialException("write failed: [Errno 5] Input/output error")
        state['written'].append(b)

    def close(s):
        s.is_open = False


sys.modules['serial'] = types.SimpleNamespace(Serial=Serial, SerialException=SerialException)
sys.path.insert(0, SRC)
import light_dimmer_node as d
d.ARDUINO_BOOT_S = 0
n = d.LightDimmerNode()
assert state['opens'] == 1

assert n.dim(Any(data=128.0)).result and state['written'][-1] == b"128"
print("normal write ok")

state['fail_writes'] = 1
assert n.dim(Any(data=255.0)).result, "retry after reopen failed"
assert state['opens'] == 2 and state['written'][-1] == b"255"
print("failed write: port reopened, retried, ok")

state['fail_writes'] = 2
assert not n.dim(Any(data=10.0)).result
print("two failed writes: result False")

resp = n.reconnect(None)
assert resp.success and state['opens'] == 4, (resp.__dict__, state)
print("reconnect service reopened the port")

state['present'] = False
resp = n.reconnect(None)
assert not resp.success and "replug" in resp.message
assert not n.dim(Any(data=0.0)).result
print("port missing: reconnect and dim report failure")

state['present'] = True
assert n.dim(Any(data=0.0)).result and state['written'][-1] == b"0"
print("port back: dim reopens it and works")
