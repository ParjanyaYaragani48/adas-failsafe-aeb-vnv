#!/usr/bin/env python3
"""Compatibility & 1x real-time pacing launcher for CARLA 1.0 ScenarioRunner (ue58-dev)."""

from pathlib import Path
import runpy
import sys
import time

import carla
import py_trees

repo_root = Path(__file__).resolve().parent.parent
sr_dir = repo_root / "third_party/scenario_runner"
sr_script = sr_dir / "scenario_runner.py"

if str(sr_dir) not in sys.path:
    sys.path.insert(0, str(sr_dir))

# 1. Guard upstream ue58-dev bugs with py-trees 2.x:
#    - Blackboard.get raises KeyError instead of returning None for unregistered keys
#    - Blackboard.set/get/unset renamed keyword 'name' -> 'variable_name'
#    - Blackboard.set no longer accepts 'overwrite'
_orig_bb_get = py_trees.blackboard.Blackboard.get
_orig_bb_set = py_trees.blackboard.Blackboard.set
_orig_bb_unset = py_trees.blackboard.Blackboard.unset


def _safe_bb_get(*args, **kwargs):
    if "name" in kwargs and "variable_name" not in kwargs:
        kwargs["variable_name"] = kwargs.pop("name")
    try:
        return _orig_bb_get(*args, **kwargs)
    except KeyError:
        if "srunner" in sys._getframe(1).f_code.co_filename:
            return None
        raise


def _safe_bb_set(*args, **kwargs):
    if "name" in kwargs and "variable_name" not in kwargs:
        kwargs["variable_name"] = kwargs.pop("name")
    overwrite = kwargs.pop("overwrite", True)
    if len(args) >= 3:
        overwrite = args[2]
        args = args[:2]

    var_name = args[0] if len(args) >= 1 else kwargs.get("variable_name")
    if not overwrite and var_name is not None:
        key = py_trees.blackboard.Blackboard.absolute_name("/", var_name)
        if key in py_trees.blackboard.Blackboard.storage:
            return False

    _orig_bb_set(*args, **kwargs)
    return True


def _safe_bb_unset(*args, **kwargs):
    if "name" in kwargs and "variable_name" not in kwargs:
        kwargs["variable_name"] = kwargs.pop("name")
    return _orig_bb_unset(*args, **kwargs)


py_trees.blackboard.Blackboard.get = staticmethod(_safe_bb_get)
py_trees.blackboard.Blackboard.set = staticmethod(_safe_bb_set)
py_trees.blackboard.Blackboard.unset = staticmethod(_safe_bb_unset)

# 2. Inject CARLA 1.0 native ROS 2 attributes onto hero blueprint without importing srunner internals
_orig_set_attr = carla.ActorBlueprint.set_attribute


def _ensure_hero_ros_attrs(bp):
    if bp.has_attribute("ros_name"):
        _orig_set_attr(bp, "ros_name", "hero")
    if bp.has_attribute("ros2_ackermann_control"):
        _orig_set_attr(bp, "ros2_ackermann_control", "true")


def _ros_hero_set_attr(self, attr_id, value):
    res = _orig_set_attr(self, attr_id, value)
    if attr_id == "role_name" and str(value) == "hero":
        _ensure_hero_ros_attrs(self)
    return res


carla.ActorBlueprint.set_attribute = _ros_hero_set_attr

_orig_spawn = carla.World.spawn_actor
_orig_try_spawn = carla.World.try_spawn_actor


def _wrap_spawn(orig_fn):
    def _wrapped(self, *args, **kwargs):
        bp = args[0] if args else kwargs.get("blueprint")
        if isinstance(bp, carla.ActorBlueprint):
            if bp.has_attribute("role_name") and bp.get_attribute("role_name").as_str() == "hero":
                _ensure_hero_ros_attrs(bp)
        return orig_fn(self, *args, **kwargs)
    return _wrapped


carla.World.spawn_actor = _wrap_spawn(_orig_spawn)
carla.World.try_spawn_actor = _wrap_spawn(_orig_try_spawn)

# 3. Pace synchronous ticks to 1x real-time (matching --frameRate)
_target_dt = 0.05
if "--frameRate" in sys.argv:
    try:
        idx = sys.argv.index("--frameRate")
        _target_dt = 1.0 / max(1.0, float(sys.argv[idx + 1]))
    except (ValueError, IndexError):
        pass

_orig_tick = carla.World.tick
_last_tick_wall = [0.0]


def _paced_tick(self, *args, **kwargs):
    now = time.monotonic()
    if _last_tick_wall[0] > 0.0:
        sleep_s = _target_dt - (now - _last_tick_wall[0])
        if sleep_s > 0.0:
            time.sleep(sleep_s)
    _last_tick_wall[0] = time.monotonic()
    return _orig_tick(self, *args, **kwargs)


carla.World.tick = _paced_tick

sys.argv[0] = str(sr_script)
runpy.run_path(str(sr_script), run_name="__main__")
