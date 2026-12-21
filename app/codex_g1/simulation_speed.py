"""Control Gazebo's pacing without changing its physics step or robot commands."""
from collections import deque
import threading
import time


def _seconds(stamp):
    return stamp.sec + stamp.nsec * 1e-9


class PhysicsPacer:
    """Bound the lead of Gazebo's actual clock over wall time on the physics thread.

    Slow sensor frames may borrow up to 20 ms of wall time. Never replay a
    backlog after pausing, loading geometry or losing CPU time to another job.
    """
    def __init__(self):
        self.origin = None
        self.previous = None

    def tick(self, sim):
        now = time.monotonic()
        if self.previous is None or sim <= self.previous:
            self.origin = now - sim / 3.
        self.previous = sim
        remaining = self.origin + sim / 3. - now
        if remaining < -.020:
            self.origin = now - .020 - sim / 3.
        elif remaining > 0.:
            time.sleep(remaining)


class SimulationSpeed:
    """The requested target and the observed world clock can differ under load."""

    def __init__(self, call, *, paced=False):
        self._paced = paced
        self._loaded = False
        self.target = 1  # Initial real_time_factor in district.sdf
        self._call = call
        self._changing = threading.Lock()
        self._lock = threading.Lock()
        self._samples = deque(maxlen=64)
        self._received = None

    def _fresh(self):
        return self._received is not None and time.monotonic() - self._received <= 2.

    def on_stats(self, msg):
        # Both clocks come from the same WorldStatistics frame. Network latency
        # and browser polling intervals therefore do not affect the ratio.
        real = _seconds(msg.real_time)
        sim = _seconds(msg.sim_time)
        with self._lock:
            if msg.paused:
                self._samples.clear()
                self._received = None
                return
            if self._samples and (not self._fresh() or real <= self._samples[-1][0]
                                  or sim < self._samples[-1][1]):
                self._samples.clear()
            self._received = time.monotonic()
            self._samples.append((real, sim))
            while real - self._samples[0][0] > 3.:
                self._samples.popleft()

    def state(self):
        with self._lock:
            measured = None
            if self._samples and self._fresh():
                real, sim = self._samples[-1]
                r0, s0 = self._samples[0]
                if real - r0 >= 1.:
                    measured = round((sim - s0) / (real - r0), 3)
            return dict(target=self.target, measured=measured)

    def payload(self, held):
        """Use the finer integration grid while carrying a dynamic package."""
        if not self._paced or self._loaded == held:
            return
        from gz.msgs10.physics_pb2 import Physics
        with self._changing:
            request = Physics(real_time_factor=6 if self.target == 3 else 1,
                              max_step_size=.005 if held else .010)
            if not self._call('set_physics', request):
                raise RuntimeError('Gazebo 未确认持货步长')
            self._loaded = held

    def change(self, factor):
        if type(factor) is not int or factor not in (1, 3):
            raise ValueError('仿真倍速只能选择 1× 或 3×')
        if not self._changing.acquire(blocking=False):
            raise BlockingIOError('正在切换仿真倍速')
        try:
            with self._lock:
                if not self._fresh():
                    raise RuntimeError('未收到最新的 Gazebo 仿真时钟')
            from gz.msgs10.physics_pb2 import Physics
            # The service acknowledges the target only. Always allow a fresh
            # request, even for the last target, after a possible lost reply.
            # With the in-process pacer enforcing 3x, allow a slow render
            # step to be followed by a shorter one. Gazebo alone otherwise
            # sleeps after fast steps even when the whole window is behind.
            ceiling = 6 if self._paced and factor == 3 else factor
            if not self._call('set_physics', Physics(real_time_factor=ceiling)):
                raise RuntimeError('Gazebo 未确认倍速设置')
            with self._lock:
                self.target = factor
                self._samples.clear()
                return dict(target=factor, measured=None)
        finally:
            self._changing.release()
