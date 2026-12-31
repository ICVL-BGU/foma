"""localization_node: world.z = 1 only for a detection inside the room; a
detection mapped outside the room is ignored and the last position is held."""
import os, sys, types, tempfile
os.environ['HOME'] = tempfile.mkdtemp()
SRC = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))
import numpy as np
import fakeros
r, Sub, Any, V3 = fakeros.install({'~detection_model_path': 'm', '~mapper_path': 'j',
    '/ROOM_CAMERA_NATIVE_SHAPE': [2560, 2560], '/ROOM_FLOOR_MAP_SHAPE': [5000, 5000]})
r.get_time = lambda: 0.0
sys.modules['sensor_msgs.msg'].CompressedImage = Any
sys.modules['geometry_msgs.msg'].Point = V3


class Loc:
    def __init__(s):
        s.header = types.SimpleNamespace(stamp=None); s.image = V3(); s.world = V3()


sys.modules['foma.msg'].FomaLocation = Loc


class Boxes:
    def __init__(s, rows):          # rows: (x, y, conf, tag)
        a = np.array(rows, float).reshape(-1, 4)
        s.data = a; s.conf = a[:, 2]
        s.xywhn = np.hstack([a[:, :2], np.zeros((len(a), 2))])


frame = []


class YOLO:
    def __init__(s, p): pass
    def track(s, *a, **k): return [types.SimpleNamespace(boxes=Boxes(frame))]


sys.modules['ultralytics'] = types.SimpleNamespace(YOLO=YOLO)
sys.path.insert(0, SRC)
import localization_node as ln
ln.load_mappers = lambda p: {'lidar': None, 'foma': None}
# image 0..1 -> world 0..10000 mm: anything past 0.5 is outside the 5 m room
ln.map_point = lambda params, x, y: (x / 2560 * 10000, y / 2560 * 10000)
n = ln.LocalizationNode()


def step(rows):
    frame[:] = rows
    n.process_image(None)
    w = n.location.world
    return round(w.x, 3), round(w.y, 3), w.z


FOMA, LIDAR = ln.FOMA_TAG, ln.LIDAR_TAG
assert step([]) == (0, 0, 0)
assert step([(0.25, 0.1, 0.9, FOMA)]) == (0.5, 0.2, 1)
assert step([]) == (0.5, 0.2, 0), "held position must be marked not detected"
assert step([(0.9, 0.1, 0.9, FOMA)]) == (0.5, 0.2, 0), "outside the room must be ignored"
# one tag outside: the other one alone gives the position
assert step([(0.9, 0.1, 0.9, LIDAR), (0.2, 0.2, 0.9, FOMA)]) == (0.4, 0.4, 1)
print("localization detected flag ok")
