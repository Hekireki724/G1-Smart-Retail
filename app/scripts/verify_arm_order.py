"""Send one real browser order and record actual joints, arm photos and delivery checks."""
import argparse
import gzip
import json
from pathlib import Path
import re
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = ROOT / "app/scripts"
LOGS = ROOT / "app/runtime/locomotion/logs"


def read(path):
    return json.loads(path.read_text())


def record(order_id, folder, worker):
    mission = ROOT / "app/runtime/course/missions" / order_id / "result.json"
    previous_time = None
    previous_mtime = None
    stage = "accepted"
    finished = None
    with gzip.open(folder / "joint-trace.jsonl.gz", "wt") as stream:
        while finished is None or time.monotonic() - finished < 6:
            if finished is None and worker.poll() is not None:
                finished = time.monotonic()
            if mission.exists():
                stamp = mission.stat().st_mtime_ns
                if stamp != previous_mtime:
                    stage = read(mission)["stage"]
                    previous_mtime = stamp
            body = read(LOGS / "state.json")
            if body["t"] != previous_time:
                arm = read(LOGS / "arms_state.json")
                row = dict(stage=stage, t=body["t"], mode=body["motion_mode"], joints=body["joints"],
                           arm_sim_time=arm["sim_time"], arm_phase=arm["phase"], held=arm["held"],
                           posture_fault=arm.get("posture_fault"), joint_fault=body["fault"])
                stream.write(json.dumps(row) + "\n")
                previous_time = body["t"]
            time.sleep(.06)


def run(mode, product='course_milk', observe_order=None):
    if read(LOGS / "state.json")["motion_mode"] != mode:
        raise RuntimeError("指定模式与当前实际控制器不一致")
    options = ["--observe-order",observe_order] if observe_order else ["--fetch","--product",product]
    with subprocess.Popen([sys.executable, "-u", str(ROOT / "verify_task.py"), *options],
                          cwd=ROOT, stdout=subprocess.PIPE, text=True) as worker:
        order_id = worker.stdout.readline().strip()
        if not re.fullmatch("[0-9a-f]{32}", order_id):
            raise RuntimeError("取货接口未返回订单编号 " + order_id)
        print(mode, order_id, flush=True)
        folder = ROOT / "evidence" / order_id
        with subprocess.Popen([sys.executable, str(SCRIPTS / "observe_order_arms.py"), order_id],
                              cwd=ROOT) as camera:
            record(order_id, folder, worker)
            print(worker.stdout.read(), flush=True)
            camera.wait(timeout=75)
    audit = subprocess.run([sys.executable, str(SCRIPTS / "audit_delivery.py"), str(folder), "--out",
                            str(folder / "delivery-audit.json")], stdout=subprocess.DEVNULL)
    posture = subprocess.run([sys.executable, str(SCRIPTS / "audit_arm_pose.py"),
                              str(folder / "joint-trace.jsonl.gz"), str(folder / "arm-audit.json"), "--order"])
    codes = dict(order=worker.returncode, delivery=audit.returncode, posture=posture.returncode, camera=camera.returncode)
    print(json.dumps(codes), flush=True)
    return int(any(codes.values()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("locked", "articulated"), help="expected actual controller at the entrance")
    parser.add_argument('--product', default='course_milk')
    parser.add_argument("--observe-order",help="record an existing browser order without submitting another")
    args=parser.parse_args()
    sys.exit(run(args.mode,args.product,args.observe_order))
