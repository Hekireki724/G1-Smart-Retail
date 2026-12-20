"""ROS 2 controller for G1, with all motion routed through the guarded velocity API."""
from __future__ import annotations

from contextvars import ContextVar
import base64
import json
import math
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import threading
import time
from typing import Any

import cv2
import numpy as np
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan, PointCloud2
from std_msgs.msg import Bool, Float64

route_observer = ContextVar("route_observer", default=None)

from .dynamic_obstacles import LaserTracks, OdomHistory, ObstacleWait, checked_path, clusters, detour, dynamic_cells, fuse_tracks
from .geometry import normalize_angle
from .adaptive_speed import feedback_interval, ROUTE_POLL_SECONDS, STATION_POLL_SECONDS
from .adaptive_speed import load_config,scan_points,corridor_limit,path_limit,stopping_speed,rotation_map_is_free
from .station_reverse import EXIT_DISTANCE, FLOOR, MAX_SPEED, REAR_SCAN_OFFSET, reverse_guard, scan_valid, station_at


def quaternion_yaw(q: Any) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class G1Controller(Node):
    def __init__(self, oracle: Any, *, max_linear: float | None = None,
                 max_angular: float | None = None):
        super().__init__("g1_codex_adapter")
        self.oracle = oracle
        self.max_linear = float(
            max_linear if max_linear is not None
            else os.environ.get("G1_MAX_LINEAR", "0.15"))
        self.max_angular = float(
            max_angular if max_angular is not None
            else os.environ.get("G1_MAX_ANGULAR", "0.30"))
        self.speed_config=load_config()
        self.max_linear=min(self.max_linear,self.speed_config["max_linear"])
        self.speed_status={}
        self.command_topic = os.environ.get("G1_CMD_VEL_TOPIC", "/nav/cmd_vel_request")
        self.vision_enabled = os.environ.get("G1_VISION_ENABLED", "true").lower() == "true"
        self.fast_tracking = os.environ.get("G1_FAST_TRACKING", "true").lower() == "true"
        self.lookahead_m = float(os.environ.get("G1_LOOKAHEAD_M", "0.45"))
        self.arrival_radius_m = float(os.environ.get("G1_ARRIVAL_RADIUS_M", "0.06"))
        if os.environ.get('G1_EXECUTION_BACKEND')=='joint_policy':
            self.arrival_radius_m=min(self.arrival_radius_m,.07)  # Leave room for measured post-command settling.
        self.turn_in_place_deg = float(os.environ.get("G1_TURN_IN_PLACE_DEG", "100"))
        self.clearance_margin_m = float(os.environ.get(
            "G1_CLEARANCE_MARGIN_M", str(self.oracle.grid.clearance_m)))
        self.clearance_speed_gain = float(
            os.environ.get("G1_CLEARANCE_SPEED_GAIN", "1.5"))
        self.lock = threading.RLock()
        self.command_lock = threading.RLock()
        self.navigation_cancel = threading.Event()
        self.bridge = CvBridge()
        self.locomotion_fault = False
        self.scan_origin_x = float(os.environ.get("G1_SCAN_ORIGIN_X", "0"))
        self.reset_obstacle_tracks()
        self.odom: Odometry | None = None
        self.odom_time = 0.0
        self.image: Image | None = None
        self.image_time = 0.0
        self.depth: Image | None = None
        self.depth_time = 0.0
        self.points: PointCloud2 | None = None
        self.points_time = 0.0
        self.scan: LaserScan | None = None
        self.scan_time = 0.0
        self.rear_scan: LaserScan | None = None
        self.rear_scan_time = 0.0
        self.counts = {"rgb": 0, "depth": 0, "points": 0, "scan": 0, "rear_scan": 0, "odom": 0}
        self.contacts: list[tuple[str, str]] = []
        self.contacts_time = 0.0
        self.blocked = False
        self.front_clearance: float | None = None
        self.safe_command: Twist | None = None
        self.safe_time = 0.0
        self.emergency = False
        self.path: list[list[float]] = []
        self.stop_called = False
        self.replans = 0
        self.distance_command = 0.0
        self.distance_command_total = 0.0
        self.velocity_messages = 0
        self.last_was_zero = True
        self.stop_command_events = 0
        self.max_observed_linear = 0.0
        self.max_observed_angular = 0.0
        self.collision_events = 0
        self.contact_active = False
        self.progress_path = Path(os.environ.get(
            "G1_RUNTIME_DIR",
            str(Path(__file__).resolve().parents[1] / "runtime"),
        )) / "controller_progress.jsonl"
        self.progress_path.parent.mkdir(parents=True, exist_ok=True)
        self.progress_log = RotatingFileHandler(self.progress_path, maxBytes=4*1024*1024,
                                               backupCount=1, encoding="utf-8", delay=True)
        command_qos = (QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                       if self.command_topic == '/nav/cmd_vel_sim' else 10)
        self.velocity_pub = self.create_publisher(Twist, self.command_topic, command_qos)
        self.station_reverse_pub = self.create_publisher(Twist, "/nav/station_reverse", qos_profile_sensor_data)
        self.delivery_brake_pub = self.create_publisher(Bool, "/nav/loaded_delivery_brake", 10)
        self.transfer_scope_pub = self.create_publisher(Bool, "/nav/loaded_transfer", 10)
        self.approach_scope_pub = self.create_publisher(Bool, "/nav/loaded_approach", 10)
        self.emergency_pub = self.create_publisher(Bool, "/nav/emergency_stop", 10)
        self.create_subscription(Odometry, "/odom", self._on_odom,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        if self.command_topic == "/nav/cmd_vel_request":
            self.create_subscription(Twist, "/nav/cmd_vel_safe", self._on_safe, 10)
        if self.vision_enabled:
            self.create_subscription(
                Image, "/camera/image", self._on_image, qos_profile_sensor_data)
            self.create_subscription(
                Image, "/camera/depth_image", self._on_depth, qos_profile_sensor_data)
            self.create_subscription(
                PointCloud2, "/camera/points", self._on_points, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, "/nav/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, "/nav/rear_scan", self._on_rear_scan, qos_profile_sensor_data)
        from ros_gz_interfaces.msg import Contacts
        self.create_subscription(Contacts, "/nav/contacts", self._on_contacts, 10)
        self.create_subscription(Bool, "/nav/locomotion_fault", self._on_locomotion_fault, 10)

    def _progress(self, event: str, **fields: Any) -> None:
        row = json.dumps({"wall_time": time.time(), "event": event, **fields},
                         ensure_ascii=False)
        self.progress_log.handle(logging.LogRecord(
            "course.motion", logging.INFO, __file__, 0, row, (), None))

    def _on_locomotion_fault(self, msg: Bool) -> None:
        self.locomotion_fault = bool(msg.data)

    def _on_odom(self, msg: Odometry) -> None:
        with self.lock:
            p = msg.pose.pose.position
            stamp = msg.header.stamp
            self.obstacle_odom.add(stamp.sec+stamp.nanosec/1e9,p.x,p.y,quaternion_yaw(msg.pose.pose.orientation))
            self.odom = msg
            self.odom_time = time.monotonic()
            self.max_observed_linear = max(
                self.max_observed_linear, abs(float(msg.twist.twist.linear.x)))
            self.max_observed_angular = max(
                self.max_observed_angular, abs(float(msg.twist.twist.angular.z)))
            self.counts["odom"] += 1

    def reset_obstacle_tracks(self):
        with self.lock:
            self.obstacle_odom = OdomHistory()
            self.lidar_tracks = {side:LaserTracks(side) for side in ('front','rear')}
            self.pedestrian_status = {}

    def _track_scan(self, msg, side):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        pose = self.obstacle_odom.at(stamp)
        if pose is None:
            return
        offset = self.scan_origin_x if side=='front' else REAR_SCAN_OFFSET
        points = scan_points(msg.ranges,msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,offset)
        if side=='rear' and points is not None:
            points = -points
        self.lidar_tracks[side].update(stamp,clusters(points,pose,self.oracle.grid))

    def pedestrians(self):
        # Keep simulator IDs where available. Unregistered obstacles use lidar measurements.
        reported = self.reported_pedestrians() if hasattr(self,'reported_pedestrians') else []
        with self.lock:
            if self.odom is None:
                return []
            stamp = self.odom.header.stamp
            sim = stamp.sec+stamp.nanosec/1e9
            laser = []
            now = time.monotonic()
            for side,received in (('front',self.scan_time),('rear',self.rear_scan_time)):
                if now-received < self.speed_config['scan_max_wall_age']:
                    laser.extend(self.lidar_tracks[side].active(sim))
        return fuse_tracks(laser,reported,sim)

    def _on_safe(self, msg: Twist) -> None:
        with self.lock:
            self.safe_command = msg
            self.safe_time = time.monotonic()

    def _on_image(self, msg: Image) -> None:
        with self.lock:
            self.image = msg
            self.image_time = time.monotonic()
            self.counts["rgb"] += 1

    def _on_depth(self, msg: Image) -> None:
        with self.lock:
            self.depth = msg
            self.depth_time = time.monotonic()
            self.counts["depth"] += 1

    def _on_points(self, msg: PointCloud2) -> None:
        with self.lock:
            self.points = msg
            self.points_time = time.monotonic()
            self.counts["points"] += 1

    def _on_scan(self, msg: LaserScan) -> None:
        with self.lock:
            self._track_scan(msg,"front")
            self.scan = msg
            self.scan_time = time.monotonic()
            values = [
                math.hypot(self.scan_origin_x + float(distance)*math.cos(msg.angle_min + index*msg.angle_increment),
                           float(distance)*math.sin(msg.angle_min + index*msg.angle_increment))
                for index, distance in enumerate(msg.ranges)
                if abs(msg.angle_min + index * msg.angle_increment) < math.radians(38)
                and math.isfinite(float(distance))
                and float(distance) >= msg.range_min
            ]
            self.front_clearance = min(values) if values else float(msg.range_max)
            self.counts["scan"] += 1

    def _on_blocked(self, msg: Bool) -> None:
        with self.lock:
            self.blocked = bool(msg.data)

    def _on_rear_scan(self, msg: LaserScan) -> None:
        with self.lock:
            self._track_scan(msg,"rear")
            self.rear_scan = msg
            self.rear_scan_time = time.monotonic()
            self.counts["rear_scan"] += 1

    def _on_clearance(self, msg: Float64) -> None:
        with self.lock:
            self.front_clearance = None if msg.data < 0 else float(msg.data)

    def _on_contacts(self, msg: Any) -> None:
        with self.lock:
            self.contacts = [(c.collision1.name, c.collision2.name) for c in msg.contacts]
            self.contacts_time = time.monotonic()
            active = bool(self.contacts)
            if active and not self.contact_active:
                self.collision_events += 1
                self._progress("contact_started", count=self.collision_events, pairs=self.contacts)
            self.contact_active = active

    def wait_ready(self, timeout: float = 20.0, need_image: bool = True,
                   need_scan: bool = True) -> None:
        need_image = bool(need_image and self.vision_enabled)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self.lock:
                odom_ok = self.odom is not None and time.monotonic() - self.odom_time < 10.0
                image_ok = not need_image or (
                    self.image is not None and time.monotonic() - self.image_time < 10.0)
                scan_ok = not need_scan or (
                    self.scan is not None and time.monotonic() - self.scan_time < 10.0)
                clearance_ok = not need_scan or self.front_clearance is not None
            if odom_ok and image_ok and scan_ok and clearance_ok:
                return
            time.sleep(feedback_interval(self, 0.05))
        raise RuntimeError("G1 ROS state is not ready")

    def _odom(self) -> Odometry:
        with self.lock:
            msg = self.odom
            stamp = self.odom_time
        if msg is None or time.monotonic() - stamp > 10.0:
            raise RuntimeError("no fresh /odom")
        return msg

    def pose(self) -> dict:
        msg = self._odom()
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist
        return {
            "position": [float(p.x), float(p.y), float(p.z)],
            "orientation_xyzw": [float(q.x), float(q.y), float(q.z), float(q.w)],
            "rotation_wxyz": [float(q.w), float(q.x), float(q.y), float(q.z)],
            "yaw": quaternion_yaw(q),
            "linear_velocity": [float(v.linear.x), float(v.linear.y), float(v.linear.z)],
            "angular_velocity": [float(v.angular.x), float(v.angular.y), float(v.angular.z)],
            "sim_stamp": {
                "sec": int(msg.header.stamp.sec),
                "nanosec": int(msg.header.stamp.nanosec),
            },
            "source": "gazebo_ground_truth_odometry",
            "execution_backend": ("locked_planar" if os.environ.get("G1_MOTION_MODE") == "locked"
                                  else os.environ.get("G1_EXECUTION_BACKEND", "planar")),
            "locomotion_fault": self.locomotion_fault,
            "speed_control": {**self.speed_status,"max_linear":self.max_linear},
            "pedestrian_control": getattr(self,'pedestrian_status',{}),
        }

    def control_pose(self, need_scan=True) -> dict:
        """Pause during stale telemetry instead of holding an old motion command."""
        deadline = time.monotonic() + 15.0
        paused = False
        while time.monotonic() < deadline:
            if self.locomotion_fault:
                self.stop()
                raise RuntimeError("physical locomotion fault; navigation stopped")
            if self.navigation_cancel.is_set():
                raise RuntimeError('navigation cancelled by user')
            now = time.monotonic()
            with self.lock:
                fresh = self.odom is not None and now-self.odom_time < 2.5
                fresh = fresh and (not need_scan or (self.scan is not None and now-self.scan_time < 2.5))
            if fresh:
                pose = self.pose()
                monitor = route_observer.get()
                if monitor is not None:
                    monitor(pose)
                return pose
            if not paused:
                self.stop();paused=True
                self._progress('waiting_for_fresh_sensors')
            time.sleep(.05)
        raise RuntimeError('odometry/scan updates stalled; motion stopped')

    def scan_payload(self) -> dict | None:
        with self.lock:
            scan = self.scan
            stamp = self.scan_time
        if scan is None or time.monotonic() - stamp > 1.0:
            return None
        return {
            "frame_id": scan.header.frame_id,
            "origin_in_base_xy": [self.scan_origin_x, 0.0],
            "angle_min": float(scan.angle_min),
            "angle_max": float(scan.angle_max),
            "angle_increment": float(scan.angle_increment),
            "range_min": float(scan.range_min),
            "range_max": float(scan.range_max),
            "ranges": [None if not math.isfinite(float(v)) else float(v) for v in scan.ranges],
        }

    def obstacle_state(self) -> dict:
        state = self.pose()
        payload = self.oracle.local_obstacles(state, self.scan_payload())
        payload["live_tracks"] = self.pedestrians()
        payload["predictive_control"] = dict(self.pedestrian_status)
        payload["safety_chain"] = {
            "blocked": (bool(self.speed_status.get("hard_stop",False))
                        if os.environ.get("G1_EXECUTION_BACKEND")=="joint_policy" else
                        self.front_clearance is not None and self.front_clearance < self.clearance_margin_m),
            "directional_speed_control": dict(self.speed_status),
            "front_clearance_m": self.front_clearance,
            "request_subscribers": int(self.velocity_pub.get_subscription_count()),
            "command_topic": self.command_topic,
            "safe_command_age_s": (round(time.monotonic() - self.safe_time, 3)
                                   if self.safe_command is not None else None),
            "safe_linear_x": (float(self.safe_command.linear.x)
                              if self.safe_command is not None else None),
            "safe_angular_z": (float(self.safe_command.angular.z)
                               if self.safe_command is not None else None),
        }
        return payload

    def performance_state(self) -> dict:
        state = self.pose()
        with self.lock:
            counts = dict(self.counts)
        return {
            "state": state,
            "counts": counts,
            "queue_sizes": {},
        }

    def stop(self) -> None:
        msg = Twist()
        self._record_zero_command()
        self.safe_command = msg
        self.safe_time = time.monotonic()
        with self.command_lock:
            for _ in range(5):
                self.velocity_pub.publish(msg)
                self.station_reverse_pub.publish(msg)
                time.sleep(0.025)
        self.distance_command = 0.0

    def emergency_stop(self, enabled: bool = True) -> None:
        msg = Bool()
        msg.data = bool(enabled)
        self.emergency_pub.publish(msg)
        self.stop()

    def publish_velocity(self, linear: float, angular: float) -> None:
        with self.command_lock:
            if self.locomotion_fault:
                self.stop()
                raise RuntimeError("physical locomotion fault; navigation stopped")
            if self.navigation_cancel.is_set():
                raise RuntimeError("navigation cancelled by user")
            self._publish_velocity_unlocked(linear, angular)

    def _publish_velocity_unlocked(self, linear: float, angular: float) -> None:
        if (os.environ.get('G1_EXECUTION_BACKEND') == 'joint_policy'
                and self.contact_active and time.monotonic()-self.contacts_time < 2.5
                and (abs(linear)>1e-6 or abs(angular)>1e-6)):
            self.stop()
            raise RuntimeError('physical obstacle contact; motion stopped')
        if os.environ.get('G1_EXECUTION_BACKEND')=='joint_policy':
            with self.lock:scan=self.scan;age=time.monotonic()-self.scan_time
            if scan is None or age>self.speed_config['scan_max_wall_age']:
                linear=angular=0.;self.speed_status={'reason':'scan_expired','limit':0.}
            else:
                points=scan_points(scan.ranges,scan.angle_min,scan.angle_increment,
                    scan.range_min,scan.range_max,self.scan_origin_x)
                self.speed_status=corridor_limit(points,linear,angular,self.speed_config)
                if self.speed_status['hard_stop']:linear=angular=0.
                else:linear=min(linear,self.speed_status['limit'])
            if abs(linear)<.005 and abs(angular)>.001:
                # The static map covers the rear half outside the frontal lidar's view.
                state=self.pose()
                radius=math.hypot(max(self.speed_config['front_extent'],self.speed_config['rear_extent'])+self.speed_config['margin'],
                                  self.speed_config['half_width']+self.speed_config['margin'])
                extra=self.oracle.grid.clearance_at(state['position'])
                if extra<max(0.,radius-self.oracle.grid.clearance_m):
                    if not hasattr(self,'rotation_footprints'):
                        import xml.etree.ElementTree as ET
                        from .map_builder import _collision_footprints
                        scene=Path(self.oracle.manifest.get('source_sdf') or Path(__file__).resolve().parents[2]/'scene/supermarket_scene_bundle_updated/supermarket_items_obstacles.sdf')
                        self.rotation_footprints=_collision_footprints(ET.parse(scene).getroot().find('world'))[0]
                    if not rotation_map_is_free(self.rotation_footprints,state['position'],state['yaw'],angular,
                                                self.speed_config,state['angular_velocity'][2]):
                        linear=angular=0.
                        self.speed_status={'reason':'map_rotation_footprint','limit':0.,'hard_stop':True}
        msg = Twist()
        msg.linear.x = max(-self.max_linear, min(self.max_linear, float(linear)))
        msg.angular.z = max(-self.max_angular, min(self.max_angular, float(angular)))
        self.velocity_pub.publish(msg)
        self.safe_command = msg
        self.safe_time = time.monotonic()
        is_zero = abs(msg.linear.x) < 1e-9 and abs(msg.angular.z) < 1e-9
        if is_zero and not self.last_was_zero:
            self.stop_command_events += 1
        self.last_was_zero = is_zero
        self.velocity_messages += 1
        self.distance_command += abs(msg.linear.x) * 0.05
        self.distance_command_total += abs(msg.linear.x) * 0.05

    def _record_zero_command(self) -> None:
        if not self.last_was_zero:
            self.stop_command_events += 1
        self.last_was_zero = True

    def _turn_to(self, target_yaw: float, timeout: float = 90.0, *, tolerance_deg: float = 1.5) -> dict:
        start = self.pose()
        initial = float(start["yaw"])
        target = float(initial + normalize_angle(target_yaw - initial))
        angle_span = abs(normalize_angle(target_yaw - initial))
        deadline = time.monotonic() + max(
            timeout, angle_span / max(self.max_angular, 0.05) * 8.0 + 15.0)
        self._progress("turn_start", target_yaw=target_yaw, initial_yaw=initial,
                       angle_span_deg=round(math.degrees(angle_span), 2),
                       wall_timeout_s=round(deadline - time.monotonic(), 2))
        last_progress = time.monotonic()
        last_yaw = initial
        try:
            while time.monotonic() < deadline:
                current = self.control_pose(need_scan=False)
                error = normalize_angle(target - float(current["yaw"]))
                if abs(error) <= math.radians(tolerance_deg):
                    self._progress("turn_done", target_yaw=target_yaw,
                                   actual_yaw=float(current["yaw"]),
                                   remaining_deg=round(math.degrees(error), 2))
                    return {
                        "requested_deg": round(math.degrees(normalize_angle(target_yaw - initial)), 2),
                        "actual_deg": round(math.degrees(normalize_angle(
                            float(current["yaw"]) - initial)), 2),
                    }
                angular = max(-self.max_angular, min(self.max_angular, 1.8 * error))
                if abs(error) < math.radians(5.0):
                    angular = math.copysign(max(0.035, abs(angular)), angular)
                self.publish_velocity(0.0, angular)
                if abs(float(current["yaw"]) - last_yaw) > math.radians(0.15):
                    last_progress = time.monotonic()
                    last_yaw = float(current["yaw"])
                elif time.monotonic() - last_progress > 10.0:
                    raise RuntimeError("turn made no progress")
                time.sleep(feedback_interval(self, 0.05))
            raise RuntimeError("turn timeout")
        finally:
            self.stop()

    def _move_segment(self, target_xy: tuple[float, float], timeout: float = 30.0) -> dict:
        start = self.pose()
        sx, sy = float(start["position"][0]), float(start["position"][1])
        tx, ty = float(target_xy[0]), float(target_xy[1])
        total = math.hypot(tx - sx, ty - sy)
        # Allow shared-host simulation time to advance, with a bounded wall timeout.
        deadline = time.monotonic() + max(
            timeout, total / max(self.max_linear, 0.02) * 12.0 + 45.0)
        self._progress("segment_start", target=list(target_xy),
                       requested_m=round(total, 4),
                       wall_timeout_s=round(deadline - time.monotonic(), 2))
        last_progress = time.monotonic()
        last_log = 0.0
        best = total
        try:
            while time.monotonic() < deadline:
                current = self.control_pose()
                x, y = float(current["position"][0]), float(current["position"][1])
                dx, dy = tx - x, ty - y
                remaining = math.hypot(dx, dy)
                if remaining <= 0.06:
                    self._progress("segment_done", target=list(target_xy),
                                   walked_m=round(math.hypot(x - sx, y - sy), 4),
                                   remaining_m=round(remaining, 4))
                    return {
                        "target": [round(tx, 4), round(ty, 4)],
                        "requested_m": round(total, 4),
                        "walked_m": round(math.hypot(x - sx, y - sy), 4),
                        "remaining_m": round(remaining, 4),
                    }
                heading_error = normalize_angle(math.atan2(dy, dx) - float(current["yaw"]))
                if abs(heading_error) > math.radians(55):
                    raise RuntimeError("segment heading error exceeded 55 degrees")
                if os.environ.get("G1_EXECUTION_BACKEND") != "joint_policy" and self.front_clearance is not None and self.front_clearance < self.clearance_margin_m:
                    raise RuntimeError(
                        "blocked by local safety chain "
                        f"(blocked={self.blocked}, front_clearance={self.front_clearance})")
                angular = max(-self.max_angular, min(self.max_angular, 1.5 * heading_error))
                linear = min(self.max_linear, max(0.06, 0.45 * remaining))
                from .district import pedestrian_limit
                predicted = pedestrian_limit(current,linear,angular,self.pedestrians(),self.speed_config)
                self.pedestrian_status = predicted
                if predicted['limit'] <= 0.:
                    angular = 0.
                linear = min(linear,predicted['limit'])
                self.publish_velocity(linear, angular)
                if time.monotonic() - last_log >= 2.0:
                    self._progress("segment_progress", position=[round(x, 4), round(y, 4)],
                                   remaining_m=round(remaining, 4),
                                   sim_stamp=current["sim_stamp"],
                                   blocked=self.blocked,
                                   front_clearance_m=self.front_clearance)
                    last_log = time.monotonic()
                if remaining < best - 0.008:
                    best = remaining
                    last_progress = time.monotonic()
                elif time.monotonic() - last_progress > 15.0:
                    raise RuntimeError("segment blocked without measured progress")
                time.sleep(feedback_interval(self, 0.05))
            raise RuntimeError("segment timeout")
        finally:
            self.stop()

    def _local_extra_blocked(self, state: dict) -> set[tuple[int, int]]:
        x, y, yaw = state["position"][0], state["position"][1], state["yaw"]
        cfg = self.speed_config
        radius = math.hypot(max(cfg['front_extent'],cfg['rear_extent']),cfg['half_width'])+cfg['margin']
        local = [p for p in self.pedestrians() if math.dist((x,y),p['position']) < 4.6]
        blocked = dynamic_cells(self.oracle.grid,local,radius)
        scan = self.scan_payload()
        if not scan:
            return blocked
        for i, distance in enumerate(scan["ranges"]):
            if distance is None:
                continue
            bearing = scan["angle_min"] + i * scan["angle_increment"]
            if abs(bearing) > math.radians(65) or distance > 0.9:
                continue
            angle = yaw + bearing
            px = x + self.scan_origin_x * math.cos(yaw) + distance * math.cos(angle)
            py = y + self.scan_origin_x * math.sin(yaw) + distance * math.sin(angle)
            cx, cy = self.oracle.grid.grid_index(px, py)
            radius_cells = int(math.ceil(0.45 / self.oracle.grid.resolution))
            for ix in range(cx - radius_cells, cx + radius_cells + 1):
                for iy in range(cy - radius_cells, cy + radius_cells + 1):
                    if math.hypot((ix - cx) * self.oracle.grid.resolution,
                                  (iy - cy) * self.oracle.grid.resolution) <= 0.45:
                        blocked.add((ix, iy))
        return blocked

    def _route_projection(self, route: list[list[float]], x: float, y: float,
                          first_segment: int) -> tuple[int, float, float, float]:
        """Return nearest segment, projected point, cross-track error and segment length."""
        best = (first_segment, x, y, float("inf"), 0.0)
        for index in range(first_segment, min(first_segment + 3, len(route) - 1)):
            ax, ay = route[index]
            bx, by = route[index + 1]
            vx, vy = bx - ax, by - ay
            length_sq = vx * vx + vy * vy
            if length_sq <= 1e-12:
                continue
            t = max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / length_sq))
            px, py = ax + t * vx, ay + t * vy
            error = math.hypot(x - px, y - py)
            if error < best[3]:
                best = (index, px, py, error, math.sqrt(length_sq))
        return best

    def _lookahead_point(self, route: list[list[float]], x: float, y: float,
                         first_segment: int) -> tuple[float, float, int, float]:
        index, px, py, cross_track, _ = self._route_projection(
            route, x, y, first_segment)
        remaining = min(self.lookahead_m, max(.15, self.oracle.grid.clearance_at((x,y))*.8))
        for seg in range(index, len(route) - 1):
            bx, by = route[seg + 1]
            distance = math.hypot(bx - px, by - py)
            if distance >= remaining and distance > 1e-12:
                ratio = remaining / distance
                return px + ratio * (bx - px), py + ratio * (by - py), index, cross_track
            remaining -= distance
            px, py = bx, by
        return route[-1][0], route[-1][1], len(route) - 2, cross_track

    def _follow_path(self, route: list[list[float]], approach_dock=None, goal_radius_m=None) -> dict:
        """Continuous pure-pursuit tracking without a stop at intermediate waypoints."""
        start = self.pose()
        start_xy = [float(start["position"][0]), float(start["position"][1])]
        goal = route[-1]
        arrival_radius = self.arrival_radius_m if goal_radius_m is None else goal_radius_m
        total_length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
        wall_start = time.monotonic()
        sim_start = start["sim_stamp"]["sec"] + start["sim_stamp"]["nanosec"] / 1e9
        wall_allowance = min(540.0, max(120.0, total_length / max(self.max_linear, 0.05) * 20 + 60))
        # Turning with a load on a shared physics host may take longer than a short
        # empty route. The simulation-time stall detector remains active throughout.
        deadline = wall_start + (max(240., wall_allowance) if approach_dock else wall_allowance)
        velocity_start = self.velocity_messages
        stop_events_start = self.stop_command_events
        collision_start = self.collision_events
        path = [start_xy]
        segment_hint = 0
        turn_wall = 0.0
        translation_wall = 0.0
        control_loops = 0
        zero_loops = 0
        physical_clock = os.environ.get("G1_EXECUTION_BACKEND") == "joint_policy"
        loaded_street = (physical_clock and approach_dock is not None and
                         self.oracle.manifest.get('scene_id') == 'outdoor')
        pickup_staging = False
        if physical_clock and approach_dock is not None and self.oracle.manifest.get('scene_id') == FLOOR:
            from .course_arms import PICK_DOCKS
            pickup_staging = tuple(approach_dock) in PICK_DOCKS
        if loaded_street:
            from .residential import loaded_bend_speed, SidewalkDeparture
            departure = SidewalkDeparture()
        last_progress = sim_start if physical_clock else wall_start
        best_goal_distance = math.dist(start_xy, goal)
        cumulative = [0.0]
        for a,b in zip(route,route[1:]):cumulative.append(cumulative[-1]+math.dist(a,b))
        best_route_progress = 0.0
        obstacle_wait = ObstacleWait()
        progress_yaw = float(start["yaw"])
        last_log = 0.0
        self._progress("fast_path_start", route=route, max_linear=self.max_linear,
                       max_angular=self.max_angular, lookahead_m=self.lookahead_m)
        try:
            while time.monotonic() < deadline:
                loop_started = time.monotonic()
                current = self.control_pose()
                progress_clock = (current["sim_stamp"]["sec"] + current["sim_stamp"]["nanosec"]/1e9
                                  if physical_clock else loop_started)
                x, y = float(current["position"][0]), float(current["position"][1])
                goal_remaining = math.hypot(float(goal[0]) - x, float(goal[1]) - y)
                near_lane = False
                if approach_dock is not None:
                    dx, dy = approach_dock[0]-x, approach_dock[1]-y
                    fx, fy = math.cos(approach_dock[2]), math.sin(approach_dock[2])
                    near_lane = (abs(dy*fx-dx*fy) <= .095 and .70 <= dx*fx+dy*fy <= 1.2
                                 and abs(normalize_angle(approach_dock[2]-current["yaw"])) <= math.radians(30))
                    # A shelf pre-stop is followed by an observed in-place turn
                    # and a separate centreline approach. Chasing the last few
                    # centimetres here can turn G1 away from the shelf first.
                    if (pickup_staging and goal_remaining <= .12
                            and abs(dy*fx-dx*fy) <= .07 and .77 <= dx*fx+dy*fy <= .93):
                        near_lane = True
                if goal_remaining <= arrival_radius or near_lane:
                    self._progress("fast_path_arrived", remaining_m=round(goal_remaining, 4),
                                   sim_stamp=current["sim_stamp"])
                    break
                look_x, look_y, segment_hint, cross_track = self._lookahead_point(
                    route, x, y, segment_hint)
                _, near_x, near_y, _, _ = self._route_projection(
                    route, x, y, segment_hint)
                heading_error = normalize_angle(
                    math.atan2(look_y - y, look_x - x) - float(current["yaw"]))

                entry_turn = loaded_street and departure.turning((x, y), heading_error)
                if entry_turn:
                    self.transfer_scope_pub.publish(Bool(data=True))
                if entry_turn or abs(heading_error) > math.radians(min(self.turn_in_place_deg, 40.0)):
                    linear = 0.0
                    angular = math.copysign(self.max_angular, heading_error)
                    turn_started = loop_started
                else:
                    angular = max(
                        -self.max_angular,
                        min(self.max_angular, 2.2 * heading_error),
                    )
                    turn_scale = max(
                        0.22, 1.0 - 0.72 * min(abs(heading_error), math.pi / 2) / (math.pi / 2))
                    # Reduce approach speed before the final docking coordinate.
                    goal_cap = min(self.speed_config['goal_gain']*goal_remaining,
                                   stopping_speed(max(0.,goal_remaining-arrival_radius*.5),self.speed_config))
                    cross_track_excess = max(0.0, cross_track - 0.05)
                    cross_track_cap = self.max_linear * max(
                        0.25, 1.0 - 0.8 * min(cross_track_excess / 0.35, 1.0))
                    corner_cap = self.max_linear
                    if segment_hint + 2 < len(route):
                        sx, sy = route[segment_hint]
                        cx, cy = route[segment_hint + 1]
                        nx, ny = route[segment_hint + 2]
                        turn = abs(normalize_angle(
                            math.atan2(ny - cy, nx - cx)
                            - math.atan2(cy - sy, cx - sx)))
                        if turn > math.radians(15):
                            distance_to_corner = math.hypot(
                                cx - near_x, cy - near_y)
                            corner_cap = max(0.25, 0.90 * distance_to_corner + 0.15)
                    clearance_cap=path_limit(route,[near_x,near_y],segment_hint,
                                             self.oracle.grid.clearance_at,self.speed_config)
                    linear = min(
                        self.max_linear,
                        self.max_linear * turn_scale,
                        goal_cap,
                        cross_track_cap,
                        corner_cap,
                        clearance_cap,
                    )
                    if loaded_street:
                        linear = loaded_bend_speed(linear, heading_error)
                        linear = departure.forward_limit((x, y), linear)
                    turn_started = None
                if os.environ.get('G1_EXECUTION_BACKEND') != 'joint_policy' and linear > 0 and self.front_clearance is not None and self.front_clearance < self.clearance_margin_m:
                    if abs(heading_error) > math.radians(10):
                        linear = 0.0
                    else:
                        raise RuntimeError('blocked by local safety chain')
                if linear > 0 and not self.motion_arc_is_free(x,y,float(current['yaw']),linear,angular):
                    if abs(heading_error) > math.radians(5):
                        linear = 0.0
                    else:
                        raise RuntimeError('planned motion arc blocked by map')
                from .district import pedestrian_limit
                people = self.pedestrians()
                predicted = pedestrian_limit(current,linear,angular,people,self.speed_config)
                self.pedestrian_status = predicted
                sensor_limited = self.speed_status.get('reason') in ('braking_clearance','body_clearance')
                ahead = (x, y)
                remaining = 3.2
                conflict = False
                for endpoint in route[segment_hint+1:]:
                    dx, dy = endpoint[0]-ahead[0], endpoint[1]-ahead[1]
                    length = math.hypot(dx,dy)
                    if length < 1e-6:
                        continue
                    span = min(length,remaining)
                    for person in people:
                        px,py = person['position']
                        along = ((px-ahead[0])*dx+(py-ahead[1])*dy)/length
                        if 0. <= along <= span and math.hypot(
                                px-ahead[0]-dx*along/length,py-ahead[1]-dy*along/length
                        ) < person.get('radius',.3)+.48:
                            conflict = True
                            break
                    remaining -= span
                    if conflict or remaining <= 0:
                        break
                    ahead = endpoint
                constrained = conflict or (linear > .015 and bool(people) and
                               (predicted['limit'] < .85*linear or sensor_limited))
                if obstacle_wait.should_replan(progress_clock,constrained):
                    self.publish_velocity(0.,0.)
                    repaired = detour(self.oracle.grid, (x,y), route[segment_hint+1:], people,
                                      self.speed_config, edge_reserve=.20 if loaded_street else 0.)
                    if repaired:
                        route = repaired
                        self.replans += 1
                        segment_hint = 0
                        cumulative = [0.]
                        for a,b in zip(route,route[1:]):
                            cumulative.append(cumulative[-1]+math.dist(a,b))
                        best_route_progress = 0.
                        last_progress = progress_clock
                        self._progress('dynamic_detour',route=route,obstacles=people,sim_stamp=current['sim_stamp'])
                        continue
                if predicted['limit'] <= 0.:
                    angular = 0.
                linear = min(linear,predicted['limit'])
                self.publish_velocity(linear, angular)
                control_loops += 1
                if abs(linear) < 1e-9:
                    zero_loops += 1
                route_progress = cumulative[segment_hint] + math.dist(route[segment_hint], [near_x,near_y])
                if route_progress > best_route_progress + 0.005:
                    best_route_progress = route_progress
                    last_progress = progress_clock
                elif (abs(linear) < 1e-9 and abs(normalize_angle(
                        float(current["yaw"]) - progress_yaw)) > 0.01):
                    # Turning is real progress even before distance decreases.
                    progress_yaw = float(current["yaw"])
                    last_progress = progress_clock
                elif progress_clock - last_progress > (18. if obstacle_wait.blocked_since is not None
                                                       else (6.0 if physical_clock else 20.0)):
                    raise RuntimeError("dynamic obstacle blocked continuous path progress")
                if not path or math.dist(path[-1], [x, y]) >= 0.01:
                    path.append([x, y])
                if time.monotonic() - last_log >= 1.0:
                    self._progress(
                        "fast_path_progress", position=[round(x, 4), round(y, 4)],
                        goal_remaining_m=round(goal_remaining, 4),
                        cross_track_m=round(cross_track, 4),
                        heading_error_deg=round(math.degrees(heading_error), 2),
                        linear_mps=round(linear, 4), angular_rps=round(angular, 4),
                        front_clearance_m=self.front_clearance,speed_control=self.speed_status,
                        dynamic_control=self.pedestrian_status,
                        sim_stamp=current["sim_stamp"])
                    last_log = time.monotonic()
                time.sleep(feedback_interval(self, ROUTE_POLL_SECONDS))
                elapsed = time.monotonic() - loop_started
                if turn_started is not None:
                    turn_wall += elapsed
                else:
                    translation_wall += elapsed
            else:
                raise RuntimeError("continuous path timeout")
        finally:
            self.stop()

        final = self.pose()
        final_sim = final["sim_stamp"]["sec"] + final["sim_stamp"]["nanosec"] / 1e9
        total_wall = time.monotonic() - wall_start
        path_length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        sim_delta = max(0.0, final_sim - sim_start)
        with self.lock:
            collision_events = self.collision_events - collision_start
        return {
            "status": "completed",
            "motion_mode": "continuous_pure_pursuit",
            "waypoints_executed": len(route) - 1,
            "path": path,
            "actual_path_length_m": round(path_length, 4),
            "wall_seconds": round(total_wall, 3),
            "simulation_seconds": round(sim_delta, 3),
            "average_rtf": round(sim_delta / max(total_wall, 1e-6), 4),
            "average_ground_truth_speed_mps": round(path_length / max(sim_delta, 1e-6), 4),
            "turn_wall_seconds": round(turn_wall, 3),
            "translation_wall_seconds": round(translation_wall, 3),
            "control_overhead_wall_seconds": round(
                max(0.0, total_wall - turn_wall - translation_wall), 3),
            "velocity_requests": self.velocity_messages - velocity_start,
            "velocity_request_hz": round(
                (self.velocity_messages - velocity_start) / max(total_wall, 1e-6), 3),
            "control_loop_hz": round(control_loops / max(total_wall, 1e-6), 3),
            "control_loops": control_loops,
            "zero_linear_loops": zero_loops,
            "stop_command_events": self.stop_command_events - stop_events_start,
            "collision_events": collision_events,
            "max_observed_linear_mps": round(self.max_observed_linear, 4),
            "max_observed_angular_rps": round(self.max_observed_angular, 4),
            "final_goal_distance_m": round(
                math.dist([final["position"][0], final["position"][1]], goal), 4),
            "replans": 0,
        }

    def motion_arc_is_free(self, x, y, yaw, linear, angular) -> bool:
        for _ in range(20):
            yaw += angular * .04
            nx,ny = x + linear*.04*math.cos(yaw), y + linear*.04*math.sin(yaw)
            if not self.oracle.grid.line_is_free((x,y),(nx,ny)):
                return False
            x,y=nx,ny
        return True

    def _station_scan_pair(self):
        def snapshot(scan, received, offset):
            if scan is None:
                return None
            stamp = scan.header.stamp
            points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                 scan.range_min, scan.range_max, offset)
            return points, stamp.sec + stamp.nanosec / 1e9, received
        with self.lock:
            return (snapshot(self.scan, self.scan_time, self.scan_origin_x),
                    snapshot(self.rear_scan, self.rear_scan_time, REAR_SCAN_OFFSET))

    def carry_to_staging(self, source, destination):
        from .course_arms import ArmClient
        from .station_transfer import transfer
        return transfer(self, source, destination, ArmClient())

    def approach_station(self, dock, *, carrying=False, monitor=None, support_feedback=None):
        """Track the fixed table centerline and brake before the stationary arm operation."""
        from .course_arms import SHOP_DOCKS, PICK_DOCKS, DROP_DOCKS, PickupAlignmentRetry, DeliveryAlignmentRetry
        from .district import pedestrian_limit
        from .station_reverse import entry_half_width
        if tuple(dock) not in SHOP_DOCKS or self.oracle.manifest.get('scene_id') != FLOOR:
            raise ValueError("仅支持一楼已登记的货架操作位和收银台")
        initial = self.control_pose()
        sx, sy = initial['position'][:2]
        tx, ty, heading = dock
        delivery = tuple(dock) in DROP_DOCKS
        loaded_delivery = carrying and delivery
        articulated_pickup = tuple(dock) in PICK_DOCKS and not carrying and initial.get('execution_backend') == 'joint_policy'
        scope_approach = (loaded_delivery or articulated_pickup) and initial.get('execution_backend') == 'joint_policy'
        locked_base = initial.get('execution_backend') == 'locked_planar'
        # The extended receiving shelf was physically verified with a 6 cm
        # lateral offset. Grasping a carton still needs the narrower pickup stance.
        settled_lateral_limit = .060 if delivery else .052
        if abs(sx-tx) > entry_half_width(dock, ty-sy) or not .45 <= ty-sy <= 1.42:
            raise RuntimeError("底盘未处于操作台前方的进站通道")
        contacts = self.collision_events
        start_wall = time.monotonic()
        previous, travelled, actual_path = [sx, sy], 0., [[sx, sy]]
        last_sample = last_stamp = -1.
        remaining_best, last_advance = ty-sy, start_wall
        last_trace, max_command = 0., 0.
        braking_stamp = None
        loaded_standstill_since = None
        checkout_stuck_since = checkout_pause_until = None
        settled = []
        self._progress('station_approach_start', start=previous, target=list(dock))
        try:
            while time.monotonic()-start_wall < 125.:
                state = self.control_pose()
                if monitor is not None:
                    monitor(state)
                support = support_feedback(state) if support_feedback is not None else None
                xy = state['position'][:2]
                yaw = float(state['yaw'])
                stamp = state['sim_stamp']
                sim = stamp['sec'] + stamp['nanosec']/1e9
                if (self.navigation_cancel.is_set() or self.locomotion_fault
                        or self.contact_active or self.collision_events != contacts):
                    raise RuntimeError("进站操作被取消、步态故障或检测到碰撞")
                front, rear = self._station_scan_pair()
                # A ROS callback may update a scan before the snapshot lock is
                # acquired. Read the clock afterwards to avoid negative ages.
                now = time.monotonic()
                cfg = self.speed_config
                if (now-self.odom_time > cfg['scan_max_wall_age'] or sim < last_stamp
                        or not scan_valid(front, sim, now, cfg) or not scan_valid(rear, sim, now, cfg)):
                    self.stop()
                    self._progress('station_telemetry_stop', sim_time=sim, previous_sim=last_stamp,
                                   odom_wall_age=now-self.odom_time,
                                   scan_ages=[None if s is None else dict(sim=sim-s[1], wall=now-s[2])
                                              for s in (front, rear)])
                    raise RuntimeError("进站前后雷达或里程计数据无效")
                travelled += math.dist(previous, xy)
                previous = xy
                lateral, remaining = xy[0]-tx, ty-xy[1]
                if abs(lateral) > entry_half_width(dock, remaining, .19) or remaining > 1.45 or remaining < -.08:
                    raise RuntimeError("底盘偏离进站通道")
                angle_to_table = normalize_angle(heading-yaw)
                velocity = math.hypot(*state['linear_velocity'][:2])
                if sim-last_sample >= .2:
                    actual_path.append(xy)
                    last_sample = sim
                # At the loaded receiving shelf the physical base can still move at
                # .2-.4 m/s on a .07-.16 request. Lead the stop using actual speed.
                if locked_base:
                    # The restrained base stops on its rails with the configured
                    # slew deceleration. A walking-gait standoff overextends the
                    # arms here and can bring the carton into a forearm.
                    brake_distance = .008 + velocity**2 / (2 * cfg['deceleration'])
                else:
                    brake_distance = .055
                    if loaded_delivery:
                        brake_distance += min(.045, .24 * velocity)
                    if articulated_pickup:
                        # Gazebo's odometry twist is expressed in the pelvis frame.
                        vx, vy = state['linear_velocity'][:2]
                        world_vx = math.cos(yaw)*vx - math.sin(yaw)*vy
                        forward_speed = max(0., math.sin(yaw)*vx + math.cos(yaw)*vy)
                        # The unloaded base rocks back slightly as both feet settle.
                        brake_distance = .011 + min(.054, .18 * forward_speed)
                if scope_approach and loaded_delivery and support is not None:
                    # Feet, not just the swaying pelvis, must reach a stance from
                    # which the held box can be placed on the real checkout belt.
                    stop_depth = .505 + min(.035, .20*velocity)
                    if support['depth'] <= stop_depth:
                        brake_distance = max(brake_distance,.085)
                    elif velocity < .22:
                        # A moving footstep can carry the pelvis past the final
                        # map-clear cell while the soles are still behind it.
                        # Brake on measured forward travel; a true standstill
                        # may still make a fresh map- and lidar-checked step.
                        vx,vy = state['linear_velocity'][:2]
                        toward = max(0.,math.sin(yaw)*vx+math.cos(yaw)*vy)
                        # When both soles are planted well behind a moving
                        # pelvis, reserve up to 12 mm for the last step.
                        # At rest or when retreating no extra distance is
                        # used. This only moves the brake earlier.
                        reserve = 0.
                        if support['both_down']:
                            reserve = min(.012, .40*max(0.,support['lead']-.060), .25*toward)
                        brake_distance = min(brake_distance,.012+.40*toward+reserve)
                if braking_stamp is None and remaining <= brake_distance:
                    self.stop()
                    braking_stamp = sim
                if braking_stamp is not None and loaded_delivery:
                    self.delivery_brake_pub.publish(Bool(data=True))
                if braking_stamp is None:
                    # Aim across a fixed lookahead, then blend back to the table heading.
                    # This never turns toward a moving azimuth in the last few centimetres.
                    blend = min(1., max(0., (remaining-.15)/.24))
                    loaded_far = delivery and remaining > .38
                    correction_limit = .40 if loaded_far else .22
                    correction = blend*max(-correction_limit, min(correction_limit, math.atan2(lateral,.35)))
                    if scope_approach and loaded_delivery and support is not None:
                        # The physically held carton tracks this dock's lateral
                        # centerline in the gait. Keep yaw close to the belt
                        # heading while both feet step onto that centerline.
                        correction *= .42
                    linear = min(.16, max(.07, .62*(remaining-.035)))
                    # Before the final straight section, use the available distance to
                    # correct the unloaded pickup gait's measured lateral drift.
                    if not delivery and not carrying and .15 < remaining < .55 and abs(lateral) > .028:
                        blend = min(1., (remaining-.15)/.10)
                        correction = blend*max(-.29, min(.29, math.atan2(lateral,.20)))
                        if abs(lateral) > .040 and abs(angle_to_table+correction) > .06:
                            linear = min(linear, .095)
                    if articulated_pickup:
                        # Steer for the projected cross-track position. The pelvis
                        # continues sideways for part of a step after crossing center.
                        predicted = lateral + .55 * world_vx
                        correction = min(1., max(0., (remaining-.12)/.27)) * max(
                            -.29, min(.29, math.atan2(predicted,.30)))
                        linear = min(linear, .14, max(.048,.46*(remaining-.035)))
                    error = normalize_angle(heading+correction-yaw)
                    angular = max(-.17, min(.17, 1.25*error)) if abs(error) > .018 else 0.
                    if loaded_delivery:
                        linear = min(linear, .12, max(.035, .37*(remaining-.045)))
                        if remaining < .32 and velocity > .15:
                            linear = min(linear, .055)
                        # A heavy carton can leave both feet planted on a tiny
                        # crawl command just outside the stopping window. A
                        # measured standstill allows one ordinary approach step.
                        minimum_step = .012 if support is not None and support['depth'] > .52 else .06
                        aligned_standstill = (scope_approach and minimum_step < remaining < .20
                            and abs(lateral) <= .065 and abs(angle_to_table) <= .12 and velocity < .07)
                        if aligned_standstill:
                            if loaded_standstill_since is None:
                                loaded_standstill_since = sim
                            elif sim-loaded_standstill_since >= .90:
                                linear = .115
                        else:
                            loaded_standstill_since = None
                        # A simultaneous turn and centerline correction can
                        # leave the loaded stance planted before the belt.
                        # Pause once to reset the gait's forward integrator.
                        # Use the regular guards on every tick, and keep the
                        # independent no-progress deadline running.
                        if checkout_pause_until is None:
                            planted = (scope_approach and support is not None and support['both_down']
                                       and .45 < remaining < 1.40 and abs(lateral) <= .075
                                       and abs(angle_to_table) < .12 and velocity < .012
                                       and abs(state['angular_velocity'][2]) < .035)
                            if not planted:
                                checkout_stuck_since = None
                            elif checkout_stuck_since is None:
                                checkout_stuck_since = sim
                            elif sim-checkout_stuck_since >= 1.25:
                                checkout_pause_until = sim + .52
                                self._progress('checkout_stance_pause', sim_time=sim,
                                               remaining=remaining, lateral=lateral)
                        if checkout_pause_until is not None and sim < checkout_pause_until:
                            linear = angular = 0.
                    if loaded_far and abs(lateral) > .10:
                        linear = min(linear, .105)
                    if locked_base and remaining < .12:
                        linear = min(linear,.04)
                    if abs(angle_to_table) > (.50 if loaded_far else .35):
                        linear = 0.
                else:
                    linear = angular = 0.
                direct_clear = self.oracle.grid.line_is_free(xy, (tx,ty))
                sweep_clear = self.motion_arc_is_free(*xy, yaw, linear, angular)
                map_step_limit = None
                if (not sweep_clear and direct_clear and scope_approach and loaded_delivery
                        and support is not None and braking_stamp is None and linear > 0.
                        and 0. <= remaining <= .10 and abs(lateral) <= .075
                        and abs(angle_to_table) <= .14 and velocity <= .10):
                    # The proposed next step sweeps beyond the checkout footprint.
                    # Stop before making it. Check how far the actual pelvis can
                    # coast and keep the original two-lidar moving envelope.
                    vx,vy = state['linear_velocity'][:2]
                    coast_time = cfg['reaction_time'] + velocity/(2*cfg['braking_deceleration'])
                    coast = (xy[0]+coast_time*(math.cos(yaw)*vx-math.sin(yaw)*vy),
                             xy[1]+coast_time*(math.sin(yaw)*vx+math.cos(yaw)*vy))
                    clouds = np.concatenate((front[0],-rear[0]))
                    moving_guard = corridor_limit(clouds,linear,angular,cfg,velocity,state['angular_velocity'][2])
                    standing_clear = self.motion_arc_is_free(*xy,yaw,0.,0.)
                    coast_clear = self.oracle.grid.line_is_free(xy,coast)
                    if not moving_guard['hard_stop'] and standing_clear and coast_clear:
                        # A shorter ordinary step can still bring the soles into
                        # reach when the full step would sweep past the counter.
                        # Every candidate gets the same full map sweep; the actual
                        # selected arc is then checked against both lasers below.
                        if support['depth'] > .52:
                            for shorter in (.095,.080,.065,.050):
                                if shorter < linear and self.motion_arc_is_free(*xy,yaw,shorter,angular):
                                    linear = shorter
                                    map_step_limit = shorter
                                    sweep_clear = True
                                    break
                        if not sweep_clear:
                            self.stop()
                            linear = angular = 0.
                            sweep_clear = standing_clear
                            braking_stamp = sim
                            self.delivery_brake_pub.publish(Bool(data=True))
                            self._progress('checkout_stopped_before_step',sim_time=sim,position=xy,
                                           coast_stop=coast,measured_speed_mps=velocity,remaining=remaining)
                if not direct_clear or not sweep_clear:
                    self._progress('station_approach_map_stop', position=xy, target=list(dock),
                                   sim_time=sim, remaining=remaining, lateral=lateral,
                                   speed_mps=velocity, yaw=yaw, angular=angular, linear=linear,
                                   phase='braking' if braking_stamp is not None else 'approaching',
                                   loaded_delivery=loaded_delivery, line_clear=direct_clear,
                                   arc_clear=sweep_clear, grid_index=self.oracle.grid.grid_index(*xy),
                                   extra_clearance_m=self.oracle.grid.clearance_at(xy),
                                   front_scan_age_s=sim-front[1], rear_scan_age_s=sim-rear[1])
                    raise RuntimeError("进站扫掠路径的地图净空不足")
                # Rear sensor rays are measured in the opposite frame. Include the current
                # rear footprint and the measured body speed in the forward braking sweep.
                points = np.concatenate((front[0], -rear[0]))
                guard = corridor_limit(points, linear, angular, cfg, velocity, state['angular_velocity'][2])
                if guard['hard_stop']:
                    raise RuntimeError("进站激光扫掠路径阻挡 " + guard['reason'])
                pedestrians = self.pedestrians()
                person = pedestrian_limit(state, linear, angular, pedestrians, cfg)
                if any(math.dist(xy, p['position'][:2]) < .80 for p in pedestrians):
                    raise RuntimeError("行人进入操作台进站安全距离")
                self.pedestrian_status = person
                linear = min(linear, guard['limit'], person['limit'])
                if person['limit'] <= 0.:
                    angular = 0.
                if braking_stamp is None:
                    if scope_approach:
                        self.approach_scope_pub.publish(Bool(data=True))
                    self.publish_velocity(linear, angular)
                    max_command = max(max_command, linear)
                    if remaining_best-remaining >= .012:
                        remaining_best, last_advance = remaining, now
                    if now-last_advance > 28.:
                        raise RuntimeError("进站没有实测推进，已制动")
                elif sim > last_stamp:
                    # Demand a sustained low-speed window. Walking gait can cross zero
                    # instantaneously several times before the body stops translating.
                    empty_redock = tuple(dock) in PICK_DOCKS and not carrying and math.dist(xy,dock[:2]) < .12
                    loaded_redock = loaded_delivery and not locked_base and math.dist(xy,dock[:2]) < .14
                    if (abs(lateral) <= .065 or empty_redock or loaded_redock) and -.045 <= remaining <= .10 and abs(angle_to_table) <= .14:
                        settled.append((sim, xy, velocity))
                    else:
                        settled.clear()
                    while len(settled)>1 and sim-settled[1][0] >= .75:
                        settled.pop(0)
                    quiet_off_center = False
                    if settled and sim-settled[0][0] >= .75 and len(settled) >= 5:
                        cloud = np.asarray([sample[1] for sample in settled])
                        mean_speed = sum(s[2] for s in settled)/len(settled)
                        quiet = np.linalg.norm(np.ptp(cloud,axis=0)) <= .045 and mean_speed <= .08 and velocity <= .075
                        centered = (abs(cloud[:,0].mean()-tx) <= settled_lateral_limit
                                    and np.max(np.abs(cloud[:,0]-tx)) <= .065)
                        quiet_off_center = quiet and not centered
                        if quiet and centered and scope_approach and loaded_delivery and support is not None:
                            if not (.33 <= support['depth'] <= .54 and support['lead'] < .060 and support['both_down']):
                                raise DeliveryAlignmentRetry("收银台前已停稳，双足未进入放货支撑范围")
                        if quiet and centered:
                            actual_path.append(xy)
                            result = dict(mode='station_centerline', final=state, actual_path=actual_path,
                                          target=list(dock), path_length_m=round(travelled,4),
                                          distance_to_goal_m=round(math.dist(xy,dock[:2]),4),
                                          yaw_error_deg=round(math.degrees(-angle_to_table),3),
                                          lateral_error_m=round(lateral,4),
                                          settled_sim_seconds=round(sim-settled[0][0],3),
                                          settled_mean_speed_mps=round(mean_speed,4),
                                          collision_events=self.collision_events-contacts,
                                          max_forward_command=max_command)
                            self._progress('station_approach_done', **result)
                            return result
                    if sim-braking_stamp > 9.:
                        if empty_redock and quiet_off_center:
                            raise PickupAlignmentRetry("底盘已持续稳定，但未进入取货台横向操作窗口")
                        if loaded_redock and quiet_off_center:
                            raise DeliveryAlignmentRetry("收银台前已停稳，横向位置偏离放货窗口")
                        raise RuntimeError("制动后底盘未在进站位置持续稳定")
                if now-last_trace >= 1.:
                    self._progress('station_approach_progress', position=xy, remaining=remaining,
                                   lateral=lateral, yaw_error_deg=math.degrees(angle_to_table),
                                   linear=linear, angular=angular, speed_mps=velocity, loaded_delivery=loaded_delivery,
                                   brake_distance_m=brake_distance, checkout_support=support if loaded_delivery else None,
                                   map_step_limit_mps=map_step_limit,
                                   phase='braking' if braking_stamp is not None else 'approaching',
                                   front_scan_age_s=sim-front[1], rear_scan_age_s=sim-rear[1], pedestrian=person['pedestrian'])
                    last_trace = now
                last_stamp = sim
                time.sleep(feedback_interval(self, STATION_POLL_SECONDS))
            raise RuntimeError("操作台进站超时")
        finally:
            self.stop()
            if scope_approach:
                self.approach_scope_pub.publish(Bool(data=False))

    def _reverse_from_station(self, station, initial, monitor=None):
        start, start_yaw = initial['position'][:2], initial['yaw']
        contacts = self.collision_events
        self._progress('station_reverse_start', station=station, start=start, yaw=start_yaw)
        deadline = time.monotonic() + 100.
        last_progress, last_trace = time.monotonic(), 0.
        best_distance, max_command = 0., 0.
        braking_stamp = None
        initial_stamp = initial['sim_stamp']['sec'] + initial['sim_stamp']['nanosec']/1e9
        try:
            while time.monotonic() < deadline:
                # The odometry message supplies both the measured pose and its simulation stamp.
                state = self.control_pose()
                if monitor is not None:
                    monitor(state)
                xy, yaw = state['position'][:2], state['yaw']
                stamp = state['sim_stamp']
                sim_now = stamp['sec'] + stamp['nanosec']/1e9
                front, rear = self._station_scan_pair()
                wall_now = time.monotonic()
                if wall_now-self.odom_time > self.speed_config['scan_max_wall_age'] or sim_now < initial_stamp:
                    raise RuntimeError("离台后退时里程计过期")
                scene = self.oracle.manifest.get('scene_id')
                speed = min(MAX_SPEED, max(.09, .65 * (EXIT_DISTANCE+.02-best_distance)))
                guard = reverse_guard(scene, station, start, start_yaw, xy, yaw, speed,
                                      math.hypot(*state['linear_velocity'][:2]), front, rear,
                                      sim_now, wall_now, self.speed_config, self.oracle.grid,
                                      self.pedestrians())
                self.speed_status = dict(guard, mode='station_reverse')
                if guard['hard_stop']:
                    raise RuntimeError("离台后退保护停止: " + guard['reason'])
                distance = guard['travel_m']
                if distance > best_distance + .012:
                    best_distance, last_progress = distance, wall_now
                if wall_now - last_progress > 22.:
                    raise RuntimeError("离台后退没有实测进展")
                if wall_now - last_trace >= 1.:
                    self._progress('station_reverse_progress', position=xy, yaw=yaw, **guard)
                    last_trace = wall_now
                with self.command_lock:
                    if self.navigation_cancel.is_set() or self.locomotion_fault:
                        raise RuntimeError("navigation cancelled or physical locomotion fault")
                    if self.contact_active or self.collision_events != contacts:
                        raise RuntimeError("离台后退时检测到碰撞")
                    if braking_stamp is not None:
                        if sim_now >= braking_stamp + .16:
                            if distance < EXIT_DISTANCE:
                                raise RuntimeError("制动后的实测后退距离不足")
                            result = dict(mode='station_reverse', start=start, actual_exit=xy,
                                          travel_m=round(distance, 4), lateral_m=round(guard['lateral_m'], 4),
                                          max_reverse_command=max_command, sim_stamp=sim_now)
                            self._progress('station_exit_done', **result)
                            return result
                    elif distance >= EXIT_DISTANCE + .02:
                        self.stop()
                        braking_stamp = sim_now
                    else:
                        command = Twist()
                        command.linear.x = -float(min(speed, guard['limit']))
                        self.station_reverse_pub.publish(command)
                        self.safe_command, self.safe_time = command, wall_now
                        self.last_was_zero = command.linear.x == 0.
                        self.velocity_messages += 1
                        max_command = max(max_command, -command.linear.x)
                time.sleep(feedback_interval(self, STATION_POLL_SECONDS))
            raise RuntimeError("操作台后退离台超时")
        except Exception as exc:
            self._progress('station_reverse_stopped', station=station, start=start,
                           best_travel_m=round(best_distance,4), reason=str(exc))
            raise
        finally:
            self.stop()

    def leave_station(self, station, exit_point, monitor=None):
        """Back away when facing the table; otherwise use the mapped side aisle."""
        from .course_arms import SHOP_DOCKS
        from .district import pedestrian_limit
        if list(station) not in [list(dock[:2]) for dock in SHOP_DOCKS]:
            raise ValueError("无效的操作台离台位置")
        state = self.control_pose()
        start = state['position'][:2]
        scene = self.oracle.manifest.get('scene_id')
        if scene != FLOOR:
            raise RuntimeError("操作台离台仅可在一楼执行")
        if station_at(scene, start, state['yaw']) == tuple(station):
            if monitor is not None:
                return self._reverse_from_station(station,state,monitor)
            return self._reverse_from_station(station, state)
        if (math.dist(start, station) > .40 or abs(exit_point[0]-station[0]) > 1.
                or not station[1]-.55 <= exit_point[1] <= station[1]-.25
                or not self.oracle.grid.line_is_free(start, exit_point)):
            raise RuntimeError("当前位姿不满足操作台侧向离台净空")
        self._progress('station_exit_start', station=station, start=start, target=exit_point)
        contact_count = self.collision_events
        deadline = time.monotonic() + 100
        last_trace = 0.
        max_command = 0.
        travelled = 0.
        previous = start
        try:
            while time.monotonic() < deadline:
                state = self.control_pose()  # Raises on cancellation, fall or stale odometry/scan.
                if monitor is not None:
                    monitor(state)
                xy = state['position'][:2]
                travelled += math.dist(previous, xy)
                previous = xy
                if self.collision_events != contact_count or self.contact_active:
                    raise RuntimeError("离台时检测到碰撞")
                if (xy[1] > min(station[1]+.12, start[1]+.16) and abs(xy[0]-station[0]) < .48):
                    raise RuntimeError("离台时底盘向操作台偏移")
                remaining = math.dist(xy, exit_point)
                if remaining < .09:
                    self.stop()
                    if math.dist(xy, station) > .65 and xy[1] < station[1]-.25:
                        result = dict(start=start, actual_exit=xy, target=exit_point,
                                      path_m=round(travelled,4), max_forward_command=max_command)
                        self._progress('station_exit_done', **result)
                        return result
                    raise RuntimeError("底盘尚未离开操作台边缘")
                if not self.oracle.grid.line_is_free(xy, exit_point):
                    raise RuntimeError("侧方离台通道不可通行")
                yaw = float(state['yaw'])
                heading = math.atan2(exit_point[1]-xy[1], exit_point[0]-xy[0])
                error = normalize_angle(heading-yaw)
                angular = max(-.24, min(.24, 1.6*error))
                # The physical carrying posture can drift considerably if forward gait
                # begins partway through a turn. Keep turning until strictly aligned.
                linear = min(.16, .55*remaining) if abs(error) <= math.radians(8) else 0.
                if linear and not self.motion_arc_is_free(*xy, yaw, linear, angular):
                    raise RuntimeError("离台前向步态扫掠区净空不足")
                pedestrians = self.pedestrians() if hasattr(self,'pedestrians') else []
                prediction = pedestrian_limit(state, linear, angular, pedestrians, self.speed_config)
                self.pedestrian_status = prediction
                linear = min(linear, prediction['limit'])
                if any(math.dist(xy, n['position']) < .83 for n in pedestrians):
                    linear = angular = 0.
                max_command = max(max_command, linear)
                self.publish_velocity(linear, angular)  # Existing lidar, contacts and rotation guards.
                now = time.monotonic()
                if now-last_trace >= 1.:
                    self._progress('station_exit_progress', position=xy,
                                   yaw_error_deg=round(math.degrees(error),2), forward=linear,
                                   guard=self.speed_status.get('reason'))
                    last_trace = now
                time.sleep(feedback_interval(self, STATION_POLL_SECONDS))
            raise RuntimeError("操作台侧向离台超时")
        finally:
            self.stop()

    def follow_route(self, waypoints: list[list[float]], goal_yaw: float | None = None,
                     max_replans: int = 2, station_exit=None, approach_dock=None, goal_radius_m=None) -> dict:
        if not self.fast_tracking and station_exit is None:
            return self._follow_route_legacy(waypoints, goal_yaw, max_replans)
        self.wait_ready(timeout=30.0, need_image=False, need_scan=True)
        if len(waypoints) < 2:
            raise ValueError("route needs at least two waypoints")
        route = [[float(point[0]), float(point[1])] for point in waypoints]
        departure = None
        if station_exit is not None:
            if len(route) < 3:
                raise ValueError("缺少离台后的航点")
            departure = self.leave_station(station_exit, route[1])
            xy = departure['actual_exit']
            if departure.get('mode') == 'station_reverse':
                # Keep every later approach/docking waypoint, including route[2].
                if self.oracle.grid.line_is_free(xy, route[2]):
                    route = [xy, *route[2:]]
                elif self.oracle.grid.line_is_free(xy, route[1]):
                    route = [xy, *route[1:]]
                else:
                    raise RuntimeError("实测离台位置无法连接原导航路径")
            else:
                route = [xy, *route[1:]]
        if not self.fast_tracking:
            result = self._follow_route_legacy(route, goal_yaw, max_replans)
            result["station_departure"] = departure
            return result
        replans_start = self.replans
        fallback_count = 0
        try:
            while True:
                try:
                    options = {}
                    if approach_dock is not None:
                        options["approach_dock"] = approach_dock
                    if goal_radius_m is not None:
                        options["goal_radius_m"] = goal_radius_m
                    result = self._follow_path(route, **options)
                    if goal_yaw is not None:
                        if approach_dock:
                            self._turn_to(float(goal_yaw), tolerance_deg=5.)
                        else:
                            self._turn_to(float(goal_yaw))
                    result["replans"] = self.replans - replans_start
                    if departure:
                        result["station_departure"] = departure
                    return result
                except Exception as exc:
                    if "blocked" not in str(exc).lower() or fallback_count >= max_replans:
                        raise
                    self.stop()
                    state = self.pose()
                    extra = self._local_extra_blocked(state)
                    route = checked_path(self.oracle.grid,state["position"][:2],route[-1],extra)
                    if route is None:
                        raise RuntimeError("local obstacle blocked route and no replan exists") from exc
                    self.replans += 1
                    fallback_count += 1
        except Exception:
            self.stop()
            raise

    def _follow_route_legacy(
            self, waypoints: list[list[float]], goal_yaw: float | None = None,
            max_replans: int = 2) -> dict:
        self.wait_ready(timeout=30.0, need_image=False, need_scan=True)
        if len(waypoints) < 2:
            raise ValueError("route needs at least two waypoints")
        start = self.pose()
        route_wall_start = time.monotonic()
        route_sim_start = (
            start["sim_stamp"]["sec"] + start["sim_stamp"]["nanosec"] / 1e9)
        velocity_start = self.velocity_messages
        turn_wall = 0.0
        segment_wall = 0.0
        self.path = [[float(start["position"][0]), float(start["position"][1])]]
        traversed = 0.0
        route = [list(map(float, p)) for p in waypoints]
        index = 1
        replans_start = self.replans
        try:
            while index < len(route):
                target = (route[index][0], route[index][1])
                self._progress("route_waypoint", index=index, waypoint=target,
                               total_waypoints=len(route))
                before = self.pose()
                dx = target[0] - before["position"][0]
                dy = target[1] - before["position"][1]
                if math.hypot(dx, dy) < 0.06:
                    index += 1
                    continue
                try:
                    heading_error = abs(normalize_angle(
                        math.atan2(dy, dx) - float(before["yaw"])))
                    if heading_error > math.radians(35.0):
                        turn_started = time.monotonic()
                        self._turn_to(math.atan2(dy, dx))
                        turn_wall += time.monotonic() - turn_started
                    segment_started = time.monotonic()
                    moved = self._move_segment(target)
                    segment_wall += time.monotonic() - segment_started
                    traversed += float(moved["walked_m"])
                    after = self.pose()
                    self.path.append([float(after["position"][0]), float(after["position"][1])])
                    index += 1
                except Exception as exc:
                    if "blocked" not in str(exc).lower() or self.replans-replans_start >= max_replans:
                        raise
                    self.stop()
                    state = self.pose()
                    extra = self._local_extra_blocked(state)
                    route = checked_path(self.oracle.grid,state["position"][:2],route[-1],extra)
                    if route is None:
                        raise RuntimeError("local obstacle blocked route and no replan exists") from exc
                    index = 1
                    self.replans += 1
            if goal_yaw is not None:
                turn_started = time.monotonic()
                self._turn_to(float(goal_yaw))
                turn_wall += time.monotonic() - turn_started
            final = self.pose()
            final_sim = (
                final["sim_stamp"]["sec"] + final["sim_stamp"]["nanosec"] / 1e9)
            total_wall = time.monotonic() - route_wall_start
            path_length = sum(
                math.dist(a, b) for a, b in zip(self.path, self.path[1:]))
            sim_delta = max(0.0, final_sim - route_sim_start)
            return {
                "status": "completed",
                "waypoints_executed": len(self.path),
                "distance_command_approx_m": round(self.distance_command_total, 3),
                "path": self.path,
                "actual_path_length_m": round(path_length, 4),
                "wall_seconds": round(total_wall, 3),
                "simulation_seconds": round(sim_delta, 3),
                "average_rtf": round(sim_delta / max(total_wall, 1e-6), 4),
                "average_ground_truth_speed_mps": round(
                    path_length / max(sim_delta, 1e-6), 4),
                "turn_wall_seconds": round(turn_wall, 3),
                "translation_wall_seconds": round(segment_wall, 3),
                "control_overhead_wall_seconds": round(
                    max(0.0, total_wall - turn_wall - segment_wall), 3),
                "velocity_requests": self.velocity_messages - velocity_start,
                "velocity_request_hz": round(
                    (self.velocity_messages - velocity_start) / max(total_wall, 1e-6), 3),
                "replans": self.replans-replans_start,
            }
        except Exception:
            self.stop()
            raise
        finally:
            self.stop()

    def primitive(self, action: int) -> dict:
        action = int(action)
        if action == 0:
            self.stop()
            self.stop_called = True
            return {"action": 0, "name": "STOP", "status": "completed"}
        if action == 1:
            self.wait_ready(timeout=30.0, need_image=False, need_scan=True)
            state = self.pose()
            yaw = float(state["yaw"])
            x, y = state["position"][0], state["position"][1]
            target = (x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw))
            self._turn_to(yaw)
            result = self._move_segment(target, timeout=12.0)
            return {"action": 1, "name": "MOVE_FORWARD", "status": "completed", **result}
        if action in (2, 3):
            delta = math.radians(15.0 if action == 2 else -15.0)
            result = self._turn_to(float(self.pose()["yaw"]) + delta)
            return {"action": action,
                    "name": "TURN_LEFT" if action == 2 else "TURN_RIGHT",
                    "status": "completed", **result}
        raise ValueError("action must be 0..3")

    def image_jpeg(self, size: int = 512, quality: int = 88) -> bytes:
        if not self.vision_enabled:
            raise RuntimeError("vision is disabled for this navigation profile")
        self.wait_ready(need_image=True)
        with self.lock:
            msg = self.image
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        if bgr.size == 0 or float(bgr.mean()) < 0.5:
            raise RuntimeError("RGB image is empty or black")
        h, w = bgr.shape[:2]
        scale = min(size / w, size / h)
        resized = cv2.resize(bgr, (round(w * scale), round(h * scale)),
                             interpolation=cv2.INTER_AREA)
        canvas = np.zeros((size, size, 3), dtype=np.uint8)
        y = (size - resized.shape[0]) // 2
        x = (size - resized.shape[1]) // 2
        canvas[y:y + resized.shape[0], x:x + resized.shape[1]] = resized
        ok, encoded = cv2.imencode(".jpg", canvas, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            raise RuntimeError("JPEG encoding failed")
        return encoded.tobytes()
