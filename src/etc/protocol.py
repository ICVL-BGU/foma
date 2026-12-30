#!/usr/bin/env python3
"""Experiment protocol: a small JSON document describing how each trial is
set up when it starts (lights during setup, start position, robot rotation,
lights for the fish). Stored one-per-file under PROTOCOL_DIR so operators can
load / create / tweak / save them from the GUI.

The setup lives under the "reset" key so protocol files saved before the
setup moved from Reset to Start still load.

This module is pure Python (no ROS/Qt) so it can be unit-tested and reused.
"""
import os
import json
import glob
import copy

# Where protocol files live. Overridable via env for tests.
PROTOCOL_DIR = os.environ.get(
    "FOMA_PROTOCOL_DIR", os.path.expanduser("~/foma_protocols")
)

# Enumerations kept here so GUI widgets and validation share one source.
RETURN_TO_CHOICES = ("center", "manual", "random", "custom")
ROTATE_STEPS_CHOICES = ("full", "quarter")          # full = 360 deg, quarter = 90 deg
ROTATE_DIR_CHOICES = ("cw", "ccw", "random")
LIGHTS_STATE_CHOICES = ("off", "on", "dim")

# return_to "random": a floor point drawn uniformly, this far (normalised,
# 0..1) from every edge; go_home then clamps it to its allowed area too.
RANDOM_RETURN_MARGIN = 0.2

# Degrees turned per "step" unit.
STEP_DEGREES = {"full": 360.0, "quarter": 90.0}


def default_protocol():
    """A fresh protocol with sane defaults. Returned as a new dict each call."""
    return {
        "name": "default",
        "trial": {
            "cap_seconds": 600,
        },
        # Trial setup, run at Start (and by Reset for the next trial):
        # lights "state", drive to return_to, rotate, lights "trial_state",
        # then the fish gets control.
        "reset": {
            # manual = the robot stays where the operator left it.
            "return_to": "manual",          # center | manual | random | custom
            "custom_xy": [0.5, 0.5],        # only meaningful when return_to == custom
            "rotate": {
                "enabled": False,
                "steps": "quarter",         # full | quarter
                "direction": "cw",          # cw | ccw | random
                "num_rotations": 1,         # positive int, or "random"
            },
            "lights": {
                "state": "off",             # during setup: off | on | dim
                "trial_state": "on",        # when the fish drives: off | on | dim
                "dim_level": 0.5,           # 0..1, only meaningful when state == dim
            },
        },
    }


def validate(protocol):
    """Return a list of human-readable problems. Empty list == valid."""
    errs = []
    if not isinstance(protocol, dict):
        return ["protocol must be a JSON object"]

    name = protocol.get("name")
    if not isinstance(name, str) or not name.strip():
        errs.append("name must be a non-empty string")

    trial = protocol.get("trial", {})
    cap = trial.get("cap_seconds")
    if not isinstance(cap, (int, float)) or cap <= 0:
        errs.append("trial.cap_seconds must be a positive number")

    reset = protocol.get("reset", {})
    if not isinstance(reset, dict):
        errs.append("reset must be an object")
        return errs

    if reset.get("return_to") not in RETURN_TO_CHOICES:
        errs.append(f"reset.return_to must be one of {RETURN_TO_CHOICES}")
    if reset.get("return_to") == "custom":
        xy = reset.get("custom_xy")
        if (not isinstance(xy, (list, tuple)) or len(xy) != 2
                or not all(isinstance(v, (int, float)) for v in xy)):
            errs.append("reset.custom_xy must be [x, y] numbers when return_to == custom")

    rot = reset.get("rotate", {})
    if not isinstance(rot, dict):
        errs.append("reset.rotate must be an object")
    else:
        if not isinstance(rot.get("enabled"), bool):
            errs.append("reset.rotate.enabled must be a boolean")
        if rot.get("enabled"):
            if rot.get("steps") not in ROTATE_STEPS_CHOICES:
                errs.append(f"reset.rotate.steps must be one of {ROTATE_STEPS_CHOICES}")
            if rot.get("direction") not in ROTATE_DIR_CHOICES:
                errs.append(f"reset.rotate.direction must be one of {ROTATE_DIR_CHOICES}")
            n = rot.get("num_rotations")
            if n != "random" and not (isinstance(n, int) and n > 0):
                errs.append("reset.rotate.num_rotations must be a positive int or 'random'")

    lights = reset.get("lights", {})
    if not isinstance(lights, dict):
        errs.append("reset.lights must be an object")
    else:
        for key in ("state", "trial_state"):
            if lights.get(key) not in LIGHTS_STATE_CHOICES:
                errs.append(f"reset.lights.{key} must be one of {LIGHTS_STATE_CHOICES}")
        if "dim" in (lights.get("state"), lights.get("trial_state")):
            lvl = lights.get("dim_level")
            if not isinstance(lvl, (int, float)) or not (0.0 <= lvl <= 1.0):
                errs.append("reset.lights.dim_level must be a float in [0, 1] when a state is dim")

    return errs


def normalize(protocol):
    """Merge a (possibly partial) protocol over the defaults so downstream
    code can read every key without guarding. Returns a new dict."""
    base = default_protocol()

    def deep_merge(dst, src):
        for k, v in (src or {}).items():
            if isinstance(v, dict) and isinstance(dst.get(k), dict):
                deep_merge(dst[k], v)
            else:
                dst[k] = copy.deepcopy(v)
        return dst

    return deep_merge(base, protocol or {})


def _safe_filename(name):
    keep = "-_. "
    cleaned = "".join(c for c in name if c.isalnum() or c in keep).strip()
    cleaned = cleaned.replace(" ", "_")
    return cleaned or "protocol"


def path_for(name):
    return os.path.join(PROTOCOL_DIR, _safe_filename(name) + ".json")


def list_protocols():
    """Return sorted list of (name, path) for every *.json in PROTOCOL_DIR."""
    if not os.path.isdir(PROTOCOL_DIR):
        return []
    out = []
    for p in sorted(glob.glob(os.path.join(PROTOCOL_DIR, "*.json"))):
        out.append((os.path.splitext(os.path.basename(p))[0], p))
    return out


def load(path):
    """Load + normalize a protocol from disk. Raises ValueError if invalid."""
    with open(path, "r") as f:
        data = json.load(f)
    proto = normalize(data)
    errs = validate(proto)
    if errs:
        raise ValueError("Invalid protocol:\n- " + "\n- ".join(errs))
    return proto


def save(protocol, path=None):
    """Validate + write a protocol. If path is None, derive it from name.
    Returns the path written."""
    proto = normalize(protocol)
    errs = validate(proto)
    if errs:
        raise ValueError("Refusing to save invalid protocol:\n- " + "\n- ".join(errs))
    if path is None:
        path = path_for(proto["name"])
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(proto, f, indent=2)
    return path
