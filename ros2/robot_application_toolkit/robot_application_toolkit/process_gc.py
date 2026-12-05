"""Explicit process-startup GC policy; importing this module has no side effects."""

import gc


def freeze_startup_heap():
    """Exclude the initialized heap from later cyclic-GC traversals.

    Call once, before accepting commands or starting a control loop. This is a
    process-wide choice: startup cycles remain retained until process exit.
    New objects still participate in ordinary automatic garbage collection.
    It does not provide a scheduling guarantee or replace feedback watchdogs.
    """
    if not gc.isenabled():
        raise RuntimeError("Startup heap freezing requires automatic GC to remain enabled")
    if gc.get_freeze_count():
        raise RuntimeError("A frozen heap already exists in this process")
    collected = gc.collect()
    gc.freeze()
    return {
        "policy": "freeze_startup_heap",
        "automatic_collection_enabled": gc.isenabled(),
        "collected_before_freeze": collected,
        "frozen_objects": gc.get_freeze_count(),
        "thresholds": list(gc.get_threshold()),
        "scope": "process startup objects retained; later objects remain collectible; no real-time guarantee",
    }
