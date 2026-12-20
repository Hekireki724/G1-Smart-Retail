#!/usr/bin/env python3
"""Submit one real course task via the browser service, recording live physics telemetry."""
import argparse
import gzip
import json
import re
from pathlib import Path
import shutil
import sys
import time
import uuid
from urllib.request import ProxyHandler, Request, build_opener

root = Path(__file__).resolve().parent
http = build_opener(ProxyHandler({}))


def call(path, body=None):
    data = json.dumps(body).encode() if body is not None else None
    req = Request("http://127.0.0.1:19381" + path, data, {"Content-Type":"application/json"})
    with http.open(req, timeout=12) as res:
        return json.load(res)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--fetch", action="store_true", help="从饮品乳品架取所选商品并放到收银台")
    group.add_argument("--observe-order", metavar="ORDER_ID",help="只记录已由浏览器提交的指定购物订单")
    group.add_argument("--deliver", metavar="HOUSE_ID", help="从真实货架取货，经收银台模拟扫码，送到所选住宅")
    group.add_argument("--navigate", metavar="DESTINATION", help="在实际街区、超市一楼或二楼导航")
    group.add_argument("--restock", action="store_true", help="将已释放的所选商品放回饮品乳品架货位并核对位姿")
    group.add_argument("--arm", choices=["pick","place","reach","carry","rest","symmetric_raise","wrist_scan"],
                       help="在当前真实站位执行一项网页双臂动作并保存反馈")
    parser.add_argument("--product", help="已在架商品的实体 ID")
    args = parser.parse_args()
    product = args.product or "course_milk"
    if args.observe_order:
        if not re.fullmatch("[0-9a-f]{32}",args.observe_order):
            parser.error("无效的订单编号")
        receipt = call("/course/state")["task"]
        if receipt.get("id") != args.observe_order or receipt.get("mode") not in ("fetch","delivery"):
            raise RuntimeError("当前购物订单编号与观察请求不匹配")
    else:
        route = "/course/task"
        if args.fetch:
            body = {"product":product, "destination":"course_delivery"}
        elif args.deliver:
            body = {"mode":"delivery", "product":product, "destination":args.deliver}
        elif args.restock or args.arm:
            route = "/course/arm"
            body = {"action": "restock" if args.restock else args.arm}
            if args.restock or (args.arm == "pick" and args.product is not None):
                body["product"] = product
        else:
            body = {"mode":"navigate", "destination":args.navigate}
        body["request_id"] = uuid.uuid4().hex
        receipt = call(route, body)
    task_id = receipt["id"]
    folder = root / "evidence" / task_id
    folder.mkdir(exist_ok=bool(args.observe_order))
    if (folder/"telemetry.jsonl.gz").exists():
        raise RuntimeError("该购物订单已有遥测采样")
    if not (folder / "receipt.json").exists():
        (folder / "receipt.json").write_text(json.dumps(receipt, ensure_ascii=False, indent=2)+"\n")
    print(task_id, flush=True)
    previous = None
    deadline = time.monotonic() + (2700 if receipt.get("mode")=="delivery" else 1600)
    with gzip.open(folder/"telemetry.jsonl.gz", "wt", encoding="utf-8") as stream:
        while time.monotonic() < deadline:
            state = call("/course/state")
            task = state["task"]
            if task.get("id") != task_id:
                raise RuntimeError("任务所有权已变化，请核对服务端记录")
            arm = state["arm"]
            try:
                pose = json.loads((root/"app/runtime/locomotion/logs/state.json").read_text())
            except (OSError, ValueError):
                pose = {}
            sample = {"wall_time":time.time(), "scene":state["scene_id"], "stage":task["stage"],
                      "status":task["status"], "arm":arm,
                      "body":{k:pose.get(k) for k in ("motion_mode","planar_axes","joints","t","p","yaw","fault","obstacle_contacts","grasp_contacts","grasp_pairs",
                                                      "up","velocity_world","speed_control","cmd","rear_scan_valid","rear_scan_age_s","station_reverse")}}
            stream.write(json.dumps(sample, ensure_ascii=False)+"\n")
            if task["stage"] != previous or task["status"] != "running":
                print(task["stage"], task["status"], task.get("error",""), flush=True)
                stream.flush()
                previous = task["stage"]
            if task["status"] != "running":
                # The adapter writes the terminal result at the end of the same control cycle.
                mission = root/"app/runtime/course/missions"/task_id
                src = mission/"result.json"
                for _ in range(20):
                    result = json.loads(src.read_text())
                    if "finished_at" in result:
                        break
                    time.sleep(.1)
                else:
                    raise RuntimeError("未收到封存后的服务端任务结果")
                (folder/"result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n")
                for capture in mission.glob("*.jpg"):
                    shutil.copyfile(capture, folder/capture.name)
                return int(result["status"] != "success")
            # The release audit requires samples at most .65 simulation
            # seconds apart. Keep sampling densely only during placement.
            placing = task["stage"] in ("placing", "doorstep_placing") or arm.get("action") == "place"
            time.sleep(.10 if placing else .7)
    if not args.observe_order and call("/course/state")["task"].get("id") == task_id:
        call("/course/cancel", {"task_id":task_id})
    raise TimeoutError("仿真验收超时")


if __name__ == "__main__":
    sys.exit(main())
