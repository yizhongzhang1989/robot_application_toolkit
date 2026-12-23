"""Keep process-wide collector tests isolated from the pytest process."""

import os
import subprocess
import sys
from pathlib import Path


def run(code):
    root = Path(__file__).resolve().parents[1] / "ros2/robot_application_toolkit"
    env = dict(os.environ, PYTHONPATH=str(root) + os.pathsep + os.environ.get("PYTHONPATH", ""))
    return subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True)


def test_freeze_preserves_collection_of_new_cycles_and_thresholds():
    result = run("""
import gc, weakref
before = gc.get_threshold(), gc.isenabled(), gc.get_freeze_count()
from robot_application_toolkit.process_gc import freeze_startup_heap
assert before == (gc.get_threshold(), gc.isenabled(), gc.get_freeze_count())
class Item: pass
startup = Item(); startup.cycle = startup
old = weakref.ref(startup)
report = freeze_startup_heap()
assert report['automatic_collection_enabled'] and report['frozen_objects'] > 0
assert gc.get_threshold() == before[0]
fresh = Item(); fresh.cycle = fresh
new = weakref.ref(fresh)
del startup, fresh
gc.collect()
assert old() is not None, 'Startup cycles are explicitly retained'
assert new() is None, 'New cycles must still be collectible'
try: freeze_startup_heap()
except RuntimeError: pass
else: raise AssertionError('Repeated global freeze must not silently retain new heaps')
""")
    assert result.returncode == 0, result.stderr


def test_disabled_collector_is_rejected_without_enabling_it():
    result = run("""
import gc
from robot_application_toolkit.process_gc import freeze_startup_heap
gc.disable()
try: freeze_startup_heap()
except RuntimeError: pass
else: raise AssertionError('Disabled collector was accepted')
assert not gc.isenabled() and gc.get_freeze_count() == 0
""")
    assert result.returncode == 0, result.stderr
