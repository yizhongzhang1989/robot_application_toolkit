"""Keep large ROS sequence messages outside the hardware control interpreter.

The inherited, private pipe carries plain plans and execution receipts. It is
not a ROS command endpoint. One parent actor owns the provider context, lease,
observations and confirmed stop; the child owns only the standard ROS frontend.
"""

import math
import multiprocessing as mp
import threading
import time
import uuid
from collections import OrderedDict
from contextlib import contextmanager
from types import SimpleNamespace

from .motion_sequence import parse_sequence
from .moveit_server import MoveItSequenceServer, SequenceInterrupted


class _Flag:
    """Single-byte shared flag, with no lock a killed child can leave owned."""

    def __init__(self, context):
        self.value = context.Value("b", False, lock=False)

    def is_set(self):
        return bool(self.value.value)

    def set(self):
        self.value.value = True

    def clear(self):
        self.value.value = False


class _Peer:
    def __init__(self, connection, cancelled):
        self.connection, self.cancelled = connection, cancelled
        self.lock = threading.Lock()
        self.failed = False

    def call(self, operation, payload=None, *, check=None):
        with self.lock:
            if self.failed:
                raise RuntimeError("Sequence provider connection is unavailable")
            try:
                self.connection.send((operation, payload))
                deadline = time.monotonic() + 15
                while not self.connection.poll(0.01):
                    if check:
                        try:
                            check()
                        except SequenceInterrupted:
                            # Do not abandon an unknown begin result. Notify the
                            # actor immediately, then observe that same receipt.
                            self.cancelled.set()
                    if time.monotonic() >= deadline:
                        raise TimeoutError("Sequence provider result unknown; not retried")
                success, value = self.connection.recv()
            except (OSError, EOFError, TimeoutError):
                self.failed = True
                self.cancelled.set()
                raise
            if not success:
                kind, message = value
                raise (SequenceInterrupted if kind == "interrupted" else RuntimeError)(message)
            return value


class _Provider:
    def __init__(self, peer, profile):
        self.peer, self.profile = peer, profile

    def prepare(self, request):
        sequence = parse_sequence(
            request, max_items=self.profile["max_items"], pipelines=[self.profile["pipeline"]]
        )
        token, prepared = self.peer.call("prepare", sequence)
        return SimpleNamespace(token=token, response=prepared.response)

    @contextmanager
    def execution(self, prepared, goal_id, check):
        self.peer.cancelled.clear()
        begun = finished = False
        try:
            self.peer.call("begin", (prepared.token, goal_id), check=check)
            begun = True
            check()
            yield SimpleNamespace(poll=lambda: self.peer.call("poll", goal_id, check=check))
            finished = True
        finally:
            if begun:
                # The original actor must confirm hold, including when the
                # frontend's action was cancelled or its producer disappeared.
                self.peer.call("end", (goal_id, finished))


def _frontend(connection, cancelled, shutdown, alive, namespace, profile, timeout):
    import signal

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: shutdown.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("sequence_interface", namespace=namespace)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    server = MoveItSequenceServer(
        node, _Provider(_Peer(connection, cancelled), profile), heartbeat_timeout=timeout
    )
    worker = threading.Thread(target=executor.spin)
    worker.start()
    try:
        connection.send(("ready", None))
        while not shutdown.is_set():
            alive.value = time.monotonic()
            time.sleep(0.025)
        server.retire(10)
    finally:
        cancelled.set()
        executor.shutdown(timeout_sec=10)
        worker.join(10)
        server.close()
        node.destroy_node()
        rclpy.shutdown()
        connection.close()


class ProcessSequenceServer:
    """A provider with plain-data preparation and lazy ROS response construction.

    No worker is respawned and no RPC is retried. Losing it stops the original
    context through its existing provider, never through a second command path.
    """

    def __init__(self, node, provider, *, heartbeat_timeout=1.5):
        self.provider, self.node = provider, node
        context = mp.get_context("spawn")
        self.connection, child = context.Pipe()
        self.cancelled, self.shutdown = _Flag(context), _Flag(context)
        self.alive = context.Value("d", time.monotonic(), lock=False)
        self.timeout = heartbeat_timeout
        self.ready = threading.Event()
        self.error = None
        self.process = context.Process(
            target=_frontend,
            args=(
                child,
                self.cancelled,
                self.shutdown,
                self.alive,
                node.get_namespace(),
                provider.profile(),
                heartbeat_timeout,
            ),
            name="moveit-sequence-frontend",
        )
        self.process.start()
        child.close()
        self.actor = threading.Thread(target=self._serve, name="sequence-provider", daemon=True)
        self.actor.start()
        if not self.ready.wait(15) or self.error:
            self.close()
            raise RuntimeError(self.error or "Sequence frontend did not start")

    def _check(self):
        if self.cancelled.is_set() or self.shutdown.is_set():
            raise SequenceInterrupted("Sequence frontend cancelled or closing")
        stamp = self.alive.value
        age = time.monotonic() - stamp
        if not math.isfinite(age) or not 0 <= age < self.timeout:
            raise SequenceInterrupted("Sequence frontend heartbeat expired")

    def _serve(self):
        plans = OrderedDict()
        terminal = OrderedDict()
        active = None

        def end(succeeded):
            nonlocal active
            if active is None:
                return
            context, _, goal_id = active
            active = None
            try:
                if succeeded:
                    context.__exit__(None, None, None)
                else:
                    error = SequenceInterrupted("Sequence frontend interrupted")
                    context.__exit__(type(error), error, None)
                terminal[goal_id] = None
            except Exception as exc:
                terminal[goal_id] = str(exc)
                raise
            finally:
                while len(terminal) > 8:
                    terminal.popitem(last=False)

        try:
            while True:
                if not self.connection.poll(0.025):
                    if active:
                        try:
                            self._check()
                        except SequenceInterrupted:
                            end(False)
                    if not self.process.is_alive():
                        break
                    continue
                operation, payload = self.connection.recv()
                if operation == "ready":
                    self.ready.set()
                    continue
                try:
                    if operation == "prepare":
                        if active:
                            raise RuntimeError("Sequence execution owns the provider")
                        prepared = self.provider.prepare(payload)
                        token = uuid.uuid4().hex
                        plans[token] = (time.monotonic() + 30, prepared)
                        while len(plans) > 8:
                            plans.popitem(last=False)
                        value = (token, prepared)
                    elif operation == "begin":
                        if active:
                            raise RuntimeError("Sequence execution already active")
                        token, goal_id = payload
                        expires, prepared = plans.pop(token)
                        self._check()
                        if time.monotonic() >= expires:
                            raise RuntimeError("Sequence preparation expired")
                        context = self.provider.execution(prepared, goal_id, self._check)
                        run = context.__enter__()
                        active = (context, run, goal_id)
                        value = None
                    elif operation in ("poll", "end"):
                        goal_id = payload if operation == "poll" else payload[0]
                        if active is None or goal_id != active[2]:
                            if goal_id not in terminal:
                                raise RuntimeError("Sequence execution receipt is no longer active")
                            if terminal[goal_id]:
                                raise RuntimeError(terminal[goal_id])
                            if operation == "poll" or payload[1]:
                                raise SequenceInterrupted(
                                    "Sequence frontend interrupted; hold confirmed"
                                )
                            self.connection.send((True, None))
                            continue
                        if operation == "poll":
                            self._check()
                            value = active[1].poll()
                        else:
                            end(payload[1])
                            value = None
                    else:
                        raise ValueError("Unknown private sequence operation")
                    reply = (True, value)
                except Exception as exc:
                    if isinstance(exc, SequenceInterrupted) and active:
                        try:
                            end(False)
                        except Exception as hold_error:
                            exc = hold_error
                    reply = (
                        False,
                        (
                            "interrupted" if isinstance(exc, SequenceInterrupted) else "failed",
                            str(exc),
                        ),
                    )
                self.connection.send(reply)
        except (EOFError, OSError):
            pass
        except Exception as exc:
            self.error = str(exc)
        finally:
            try:
                end(False)
            except Exception as exc:
                self.error = "Sequence provider hold failed: " + str(exc)
            self.ready.set()
            self.connection.close()

    def retire(self, timeout=5.0):
        self.cancelled.set()
        self.shutdown.set()
        self.process.join(timeout)
        self.actor.join(timeout)
        if self.process.is_alive() or self.actor.is_alive():
            raise RuntimeError("Sequence frontend/provider still has unresolved shutdown")
        if self.error:
            raise RuntimeError(self.error)

    def close(self, timeout=5.0):
        self.retire(timeout)
