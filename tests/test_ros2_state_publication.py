"""State throttling must not throttle action/ownership/stop monitoring."""

import threading
from types import SimpleNamespace

import pytest
from robot_application_toolkit.ros2_controller import Ros2ManagedControllerMixin


@pytest.mark.parametrize("period", [0.0, 0.05])
def test_publication_schedule_retains_every_control_tick_and_fault_stop(monkeypatch, period):
    clock = [20.0]
    calls = []
    publications = []
    holds = []
    monkeypatch.setattr(
        "robot_application_toolkit.ros2_controller.time.monotonic", lambda: clock[0]
    )

    class Closed:
        n = 0

        def wait(self, dt):
            self.n += 1
            clock[0] += dt
            return self.n > 100

    class Controller(Ros2ManagedControllerMixin):
        def _tick(self, now, dt):
            calls.append((now, dt))
            if len(calls) == 17:
                raise RuntimeError("injected ownership failure")

        def state(self):
            return {"tick": len(calls)}

        def _record(self, status, error):
            self.recorded = (status, error, len(calls))

    c = Controller()
    c._closed = Closed()
    c._lock = threading.RLock()
    c._state_publication_period_s = period
    c.backend = SimpleNamespace(
        publish_state=lambda s: publications.append((clock[0], s)),
        hold=lambda: holds.append(len(calls)),
    )
    c._run()
    assert len(calls) == 100 and holds == [17]
    assert c.recorded == ("aborted", "injected ownership failure", 17)
    assert all(abs(dt - 0.01) < 1e-10 for _, dt in calls)
    assert publications[0][1]["tick"] == 1
    assert [x[1]["application_observation"]["publication_sequence"] for x in publications] == list(
        range(1, len(publications) + 1)
    )
    if period:
        assert 17 <= len(publications) <= 21
        assert all(b[0] - a[0] >= period - 1e-10 for a, b in zip(publications, publications[1:]))
    else:
        assert len(publications) == 99
