"""Interruptible navigation sessions, independent of ROS and Gazebo."""
import asyncio
from dataclasses import dataclass, field
import threading
import time

MAX_ACTIONS = 500
EPISODE_SECONDS = 2400
ACTIONS = {
    'MOVE_FORWARD', 'TURN_LEFT', 'TURN_RIGHT', 'LOOK_UP', 'LOOK_DOWN',
    'STOP', 'END_SESSION',
}
CONTROL_ACTIONS = {'STOP', 'END_SESSION'}


class ActionInterrupted(Exception):
    """The current batch must stop without issuing another command."""


class UnsupportedAction(Exception):
    """An optional robot capability is absent; keep the session usable."""


@dataclass
class _Batch:
    session: object
    actions: tuple[str, ...]
    cancelled: threading.Event = field(default_factory=threading.Event)
    done: threading.Event = field(default_factory=threading.Event)
    attempted: int = 0
    executed: int = 0

    def check(self):
        with self.session._lock:
            self.session._check(self)

    def publish(self, callback, *args, **kwargs):
        # Check and publish under the same lock as STOP. A cancelled batch can
        # never publish another nonzero velocity or camera target after STOP.
        with self.session._lock:
            self.session._check(self)
            return callback(*args, **kwargs)


class NavigationSession:
    def __init__(self, perform, halt, *, max_actions=MAX_ACTIONS,
                 episode_seconds=EPISODE_SECONDS, clock=time.monotonic):
        self._perform = perform
        self._halt = halt
        self._clock = clock
        self._started_at = clock()
        self._max_actions = max_actions
        self._episode_seconds = episode_seconds
        self._count = 0
        self._termination_reason = None
        self._lock = threading.RLock()
        self._active = None
        self._stopping = 0

    def _update_limits(self, *, action_limit=True):
        if self._termination_reason is None:
            if self._clock() - self._started_at >= self._episode_seconds:
                self._termination_reason = 'time_budget'
            elif action_limit and self._count >= self._max_actions:
                self._termination_reason = 'action_budget'
        if self._termination_reason and self._active is not None:
            self._active.cancelled.set()

    def _check(self, batch):
        # The final allowed action may finish; only the next action is refused.
        # The wall-clock limit, however, also applies during an action.
        self._update_limits(action_limit=False)
        if self._termination_reason or batch.cancelled.is_set():
            raise ActionInterrupted()

    def _result(self, status, executed=0, attempted=0, message=None):
        reason = self._termination_reason
        if status != 'error':
            if reason in ('action_budget', 'time_budget'):
                status = 'budget_exhausted'
            elif reason and status != 'ended':
                status = 'terminated'
        result = {
            'status': status,
            'executed': executed,
            'attempted': attempted,
            'remaining': max(0, self._max_actions - self._count),
            'terminated': reason is not None,
            'termination_reason': reason,
        }
        if message is not None:
            result['message'] = message
        return result

    async def step(self, actions: list[str]) -> dict:
        """Execute ordered actions: MOVE_FORWARD 0.25m, TURN_LEFT/RIGHT 15deg,
        LOOK_UP/DOWN 30deg, STOP, END_SESSION. STOP parks and discards the rest
        of the batch but keeps the session open. Send a standalone STOP to
        interrupt an active batch, then observe and send a new batch.
        END_SESSION permanently ends the session. Cancellation also parks.
        Use short batches for interactive navigation (1-4 actions recommended,
        50 maximum). attempted counts started actions, including interrupted
        ones; executed counts completed actions. Budgets never reset on STOP.
        Returns execution status and budgets only, never pose/depth.
        """
        with self._lock:
            if (not isinstance(actions, list) or not actions or len(actions) > 50
                    or any(not isinstance(a, str) or a not in ACTIONS for a in actions)):
                return self._result(
                    'error', message='actions 必须是 1–50 个有效动作名；STOP 停车，END_SESSION 结束会话')
            self._update_limits(
                action_limit=self._active is None or actions[0] in CONTROL_ACTIONS)
            if actions[0] in CONTROL_ACTIONS:
                previous = self._active
                if previous is not None:
                    previous.cancelled.set()
                executed = 0
                status = 'terminated'
                if self._termination_reason is None:
                    self._count += 1
                    executed = 1
                    status = 'stopped' if actions[0] == 'STOP' else 'ended'
                    if actions[0] == 'END_SESSION':
                        self._termination_reason = 'end_session'
                self._stopping += 1
                try:
                    self._halt()
                except Exception as exc:
                    self._stopping -= 1
                    return self._result('error', attempted=executed, message=str(exc))
            else:
                if self._termination_reason:
                    self._halt()
                    return self._result('terminated')
                if self._active is not None or self._stopping:
                    return self._result('busy', message='已有动作正在执行或停车中；请先单独调用 STOP，再观察并提交新动作')
                batch = _Batch(self, tuple(actions))
                self._active = batch

        if actions[0] in CONTROL_ACTIONS:
            try:
                # Do not acknowledge STOP until the old worker has cleaned up.
                # This makes STOP followed immediately by a new goal reliable.
                if previous is not None:
                    await asyncio.to_thread(previous.done.wait)
                with self._lock:
                    self._update_limits()
                    return self._result(status, executed, executed)
            finally:
                with self._lock:
                    self._stopping -= 1

        # Sync ROS control must not block the MCP event loop. Shield the worker
        # so a cancelled request still reaches its finally block and releases
        # the session. Cancellation signals only this batch, never a later one.
        worker = asyncio.create_task(asyncio.to_thread(self._run, batch))
        try:
            return await asyncio.shield(worker)
        except asyncio.CancelledError:
            with self._lock:
                if self._active is batch:
                    batch.cancelled.set()
                    self._halt()
            raise

    def _run(self, batch):
        status, message = 'completed', None
        try:
            for action in batch.actions:
                with self._lock:
                    self._check(batch)
                    self._update_limits()
                    self._check(batch)
                    # Charge at dispatch so partial/cancelled/failed movements
                    # cannot be used to evade the 500-action limit.
                    self._count += 1
                    batch.attempted += 1
                    if action in CONTROL_ACTIONS:
                        batch.cancelled.set()
                        if action == 'END_SESSION':
                            self._termination_reason = 'end_session'
                        self._halt()
                        batch.executed += 1
                        status = 'stopped' if action == 'STOP' else 'ended'
                        break
                self._perform(action, batch)
                with self._lock:
                    batch.executed += 1
                    self._check(batch)
        except ActionInterrupted:
            status = 'interrupted'
        except UnsupportedAction as exc:
            status, message = 'unsupported', str(exc)
        except Exception as exc:
            status, message = 'error', str(exc)
        finally:
            with self._lock:
                try:
                    self._halt()
                except Exception as exc:
                    status, message = 'error', str(exc)
                finally:
                    self._update_limits()
                    if self._active is batch:
                        self._active = None
                    batch.done.set()
                result = self._result(status, batch.executed, batch.attempted, message)
        return result

    def shutdown(self):
        """Stop before tearing down ROS; this is not a session reset."""
        with self._lock:
            if self._termination_reason is None:
                self._termination_reason = 'end_session'
            if self._active is not None:
                self._active.cancelled.set()
            self._halt()
