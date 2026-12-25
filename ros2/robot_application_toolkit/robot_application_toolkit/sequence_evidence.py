"""Bounded, read-only observations keyed by the standard action goal UUID.

This is supplementary verification evidence, not a motion command protocol.
The standard action result remains authoritative for execution success.
"""

import copy
import threading
from collections import OrderedDict


class SequenceEvidence:
    def __init__(self, capacity=16):
        self.lock = threading.RLock()
        self.records = OrderedDict()
        self.capacity = capacity

    def begin(self, goal_id, *, joint_names, base_frame, link, target_offset):
        with self.lock:
            if goal_id in self.records:
                raise ValueError("Sequence evidence UUID cannot be reused")
            self.records[goal_id] = dict(
                id=goal_id,
                kind="moveit_sequence",
                evidence_schema=1,
                status="running",
                joint_names=list(joint_names),
                base_frame=base_frame,
                link=link,
                target_offset=list(target_offset),
                completed=[],
                stop_confirmed=False,
            )
            while len(self.records) > self.capacity:
                self.records.popitem(last=False)

    def append(self, goal_id, record):
        with self.lock:
            target = self.records[goal_id]
            if target["status"] != "running" or record["segment"] != len(target["completed"]):
                raise ValueError("Sequence evidence must be appended in execution order")
            target["completed"].append(copy.deepcopy(record))

    def finish(self, goal_id, *, succeeded, stop_confirmed, final_generation=None):
        with self.lock:
            self.records[goal_id].update(
                status="succeeded" if succeeded and stop_confirmed else "aborted",
                stop_confirmed=bool(stop_confirmed),
                final_generation=final_generation,
            )

    def get(self, goal_id, *, cursor=None):
        with self.lock:
            record = self.records.get(goal_id)
            if record is None:
                return None
            if cursor is None:
                return copy.deepcopy(record)
            count = len(record["completed"])
            if type(cursor) is not int or not 0 <= cursor <= count:
                raise ValueError("Sequence evidence cursor is outside the observed prefix")
            return copy.deepcopy(
                dict(
                    record,
                    completed=record["completed"][cursor : cursor + 128],
                    offset=cursor,
                    completed_count=count,
                )
            )
