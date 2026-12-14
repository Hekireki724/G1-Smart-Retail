"""Reserve the shared actuator lock while cancelling an order and resetting physics."""
import json
import os
import threading
import time
import uuid


SWITCH_FILE = "runtime/course/mode_switch.json"


def pending_switch(root):
    try:
        record = json.loads((root / SWITCH_FILE).read_text())
        if record["instance"] == os.environ.get("G1_COURSE_INSTANCE"):
            return {k:v for k,v in record.items() if k != "instance"}
    except (FileNotFoundError, KeyError, ValueError):
        pass
    return None


def write_switch(root, record):
    path = root / SWITCH_FILE
    tmp = path.with_suffix("." + uuid.uuid4().hex + ".tmp")
    tmp.write_text(json.dumps(dict(record, instance=os.environ["G1_COURSE_INSTANCE"])))
    tmp.replace(path)


class MotionOperations:
    def __init__(self, env):
        self.env = env
        self.changed = threading.Condition()
        self.owned = False
        self.operation = dict(id=None, operation=None, status="idle", error=None, started_at=0)

    def acquire(self, blocking=True, timeout=-1):
        with self.changed:
            def available():
                return not self.owned and not self._busy()
            if not available() and (not blocking or not self.changed.wait_for(
                    available, None if timeout < 0 else timeout)):
                return False
            self.owned = True
            return True

    def release(self):
        with self.changed:
            self.owned = False
            self.changed.notify_all()

    def locked(self):
        with self.changed:
            return self.owned or self._busy()

    def actual_mode(self):
        path = self.env.root / "runtime/locomotion/logs/state.json"
        try:
            with path.open() as stream:
                if time.time() - os.fstat(stream.fileno()).st_mtime > 5:
                    return None
                mode = json.load(stream).get("motion_mode")
            return mode if mode in ("articulated", "locked") else None
        except (OSError, ValueError):
            return None

    def current(self):
        switch = pending_switch(self.env.root)
        if switch and switch["started_at"] >= self.operation["started_at"]:
            return switch
        return self.operation

    def _busy(self):
        return self.current()["status"] == "running"

    def state(self):
        with self.changed:
            state = self.current()
            return dict(state, mode=self.actual_mode(), busy=state["status"] == "running")

    def start(self, action):
        if action not in ("articulated", "locked", "spawn", "posture", "unstick"):
            raise ValueError("未知运动模式或复位操作")
        with self.changed:
            if self._busy():
                raise RuntimeError("机器人正在切换模式或复位")
            self.operation = dict(id=uuid.uuid4().hex, operation=action, status="running", error=None, started_at=time.time())
            if action in ("articulated", "locked") and self.actual_mode() == action:
                # A repeated selection from another browser must preserve the active order.
                self.operation.update(status="success", result={"mode":action})
                return dict(self.operation)
            receipt = dict(self.operation)
            threading.Thread(target=self.run, args=(action,), daemon=True).start()
            return receipt

    def run(self, action):
        c = self.env.controller
        try:
            # Acquisitions already in flight can still clear their cancellation flag.
            # Reassert stop until their worker has sealed its result and released ownership.
            deadline = time.monotonic() + 150
            while True:
                with c.command_lock:
                    c.navigation_cancel.set()
                c.stop()
                with self.changed:
                    if not self.owned:
                        break
                    if time.monotonic() >= deadline:
                        raise RuntimeError("旧控制任务未退出，已请求停车")
                    self.changed.wait(.25)
            c.navigation_cancel.clear()
            result = self.apply(action)
            status, error = "success", None
        except Exception as exc:
            status, error, result = "failed", str(exc), None
        finally:
            try:
                c.stop()
            finally:
                with self.changed:
                    self.operation.update(status=status, error=error, result=result)
                    self.changed.notify_all()

    def apply(self, action):
        if action in ("articulated", "locked"):
            if self.actual_mode() == action:
                return {"mode":action}
            write_switch(self.env.root, dict(self.operation, busy=True, mode=None))
            # The supervisor owns the durable receipt from here until verified startup.
            return {"requested_mode":action}
        from .recovery import recover_robot
        result = recover_robot(self.env, action)
        with self.env.course.lock:
            self.env.course.task = {"status":"idle"}
        with self.env.district.lock:
            self.env.district.mission = {"status":"idle"}
        return result
