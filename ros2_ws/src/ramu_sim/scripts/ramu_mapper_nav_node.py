#!/usr/bin/env python3
"""
Ramu Stage-1 — Official slam_toolbox Map Renderer + Nav2 MPPI Bridge + 360° Panoramic Explorer
===============================================================================================
- Consumes the pose-graph-optimized /map & map -> base_footprint TF directly from OFFICIAL
  ROS 2 Humble slam_toolbox (Ceres scan matching + loop closure on /virtual_lidar/wall_scan)!
- Renders a crisp, LiDAR-like 480x480 live map (/tmp/ramu_live_map.png) for the Ubuntu Command
  Center with:
    * Crisp straight black/crimson architectural walls + bright white free floor
    * Live cyan 120-ray Virtual-LiDAR beams projected in real time!
    * Official Nav2 MPPI /plan trajectory, semantic AI tags, Wall Dock ArUco landmark & footprint
- Runs "Stop-Spin-Scan" 360° Panoramic Sweeps (6 crisp 60° stops with 0.65 s zero-blur pauses)
  + Clustered Information-Gain (NBV) Frontier Auto-Exploration feeding Nav2 /navigate_to_pose!
"""

import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

try:
    from slam_toolbox.srv import Reset as SlamReset
except Exception:
    SlamReset = None

ROBOT_RADIUS_M = 0.25
MAP_DIR = os.path.expanduser("~/ramu_ws/maps")
LIVE_PNG = "/tmp/ramu_live_map.png"
VIEW_HALF_M = 5.0  # 10m x 10m Command Center click viewport (-5..+5 m)


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class RamuSlamNavBridge(Node):
    def __init__(self):
        super().__init__("ramu_mapper_nav")
        os.makedirs(MAP_DIR, exist_ok=True)

        # SLAM pose (map -> base_footprint via TF2) + odom fallback
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.rx = self.ry = self.ryaw = self.rwz = 0.0
        self.odom_x = self.odom_y = self.odom_yaw = 0.0
        self.have_odom = False
        self.have_slam_tf = False

        # Latest official slam_toolbox OccupancyGrid
        self.slam_map = None
        self.latest_wall_scan = None
        self.dock_world = None
        self.semantic_tags = []

        # Official Nav2 ActionClient + live /plan
        self.nav2_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.active_goal_handle = None
        self.nav_state = "SLAM_READY"
        self.goal_xy = None
        self.nav2_plan_pts = []

        # 8-Stop 360-deg Event-Driven Zero-Blur Panoramic Sweep + NBV Frontier Auto-Explorer
        self.exploring = False
        self.sweep_active = False
        self.sweep_step_idx = 0
        self.sweep_total_stops = 8
        self.sweep_phase = "IDLE"     # "SETTLE", "CAPTURE", or "TURN"
        self.sweep_settle_until = 0.0
        self.sweep_capture_target = 0
        self.sweep_capture_deadline = 0.0
        self.sweep_start_odom_yaw = 0.0
        self.sweep_target_odom_yaw = 0.0
        self.sweep_turn_deadline = 0.0
        self.commit_origin_xy = (0.0, 0.0)
        self.commit_vel = (0.0, 0.0)
        self.commit_deadline = 0.0
        self.phys_clear = {"fwd": 0.0, "left": 0.0, "right": 0.0}
        self.wall_scan_count = 0
        self.scanned_viewpoints = []
        self.tried_frontiers = []
        self.explore_wait_until = 0.0
        self.no_frontier_streak = 0
        self.bumper_hit = False

        # Publishers
        self.meta_pub = self.create_publisher(String, "/ramu/map_meta", 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.slam_reset_cli = self.create_client(SlamReset, "/slam_toolbox/reset") if SlamReset is not None else None

        # Subscriptions (TRANSIENT_LOCAL QoS matches slam_toolbox /map!)
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, "/map", self.on_slam_map, map_qos)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(LaserScan, "/virtual_lidar/live_scan", self.on_wall_scan, 5)
        self.create_subscription(LaserScan, "/sensors/scan", self.on_phys_scan, 5)
        self.create_subscription(Bool, "/sensors/bumper", self.on_bumper, 10)
        self.create_subscription(PoseStamped, "/dock/aruco_pose", self.on_aruco, 10)
        self.create_subscription(String, "/ramu/ai_detections", self.on_ai_dets, 5)
        self.create_subscription(String, "/ramu/nav_cmd", self.on_nav_cmd, 10)
        self.create_subscription(Path, "/plan", self.on_nav2_plan, 5)

        self.create_timer(0.05, self.control_loop)     # 20 Hz TF lookup + panoramic sweep control
        self.create_timer(0.40, self.render_live_map)  # 2.5 Hz crisp LiDAR-style map PNG
        self.create_timer(1.20, self.explore_tick)     # Clustered NBV frontier dispatcher
        self.get_logger().info("Ramu Official slam_toolbox Renderer + 360° Panoramic Nav2 Bridge READY!")

    def on_slam_map(self, msg: OccupancyGrid):
        self.slam_map = msg

    def on_wall_scan(self, msg: LaserScan):
        self.latest_wall_scan = msg
        self.wall_scan_count += 1

    def on_phys_scan(self, msg: LaserScan):
        # [0]=SR(-90), [2]=FR(-30), [3]=US(0), [4]=FL(+30), [6]=SL(+90)
        if len(msg.ranges) >= 7:
            def safe_r(v):
                return 2.0 if (not math.isfinite(v) or v <= 0.05) else float(v)
            self.phys_clear["right"] = safe_r(msg.ranges[0])
            self.phys_clear["fwd"] = min(safe_r(msg.ranges[2]), safe_r(msg.ranges[3]), safe_r(msg.ranges[4]))
            self.phys_clear["left"] = safe_r(msg.ranges[6])

    def on_odom(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.odom_yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.rwz = msg.twist.twist.angular.z
        self.have_odom = True
        if not self.have_slam_tf:
            self.rx, self.ry, self.ryaw = self.odom_x, self.odom_y, self.odom_yaw

    def on_bumper(self, msg: Bool):
        self.bumper_hit = bool(msg.data)
        if self.bumper_hit and (self.sweep_active or self.exploring):
            self.cmd_pub.publish(Twist())

    def on_aruco(self, msg: PoseStamped):
        if not self.have_odom:
            return
        dist_fwd = msg.pose.position.z + 0.05
        lat_left = -msg.pose.position.x
        wx = self.rx + dist_fwd * math.cos(self.ryaw) - lat_left * math.sin(self.ryaw)
        wy = self.ry + dist_fwd * math.sin(self.ryaw) + lat_left * math.cos(self.ryaw)
        self.dock_world = (round(wx, 3), round(wy, 3))

    def on_ai_dets(self, msg: String):
        if not self.have_odom or abs(self.rwz) > 0.35:
            return
        try:
            dets = json.loads(msg.data)
        except Exception:
            return
        now = time.time()
        hfov_rad = math.radians(56.0)
        seen = set()
        for det in dets:
            lbl = det.get("label", "")
            dist_m = det.get("dist_m")
            box = det.get("box")
            if not lbl or dist_m is None or not box or not (0.28 <= dist_m <= 3.5):
                continue
            cx_norm = 0.5 * (float(box[0]) + float(box[2]))
            ang = (0.5 - cx_norm) * hfov_rad
            r = float(dist_m) + 0.04
            wx = self.rx + r * math.cos(self.ryaw + ang)
            wy = self.ry + r * math.sin(self.ryaw + ang)
            matched = -1
            for i, t in enumerate(self.semantic_tags):
                if t["label"] == lbl and math.hypot(t["x"] - wx, t["y"] - wy) < 0.65:
                    t["x"] = 0.7 * t["x"] + 0.3 * wx
                    t["y"] = 0.7 * t["y"] + 0.3 * wy
                    t["ts"] = now
                    t["miss"] = 0
                    matched = i
                    break
            if matched >= 0:
                seen.add(matched)
            else:
                self.semantic_tags.append({"label": lbl, "x": wx, "y": wy, "ts": now, "miss": 0})
                seen.add(len(self.semantic_tags) - 1)

        DYNAMIC = {"person", "dog", "cat", "bottle", "cup", "cell phone"}
        kept = []
        for i, t in enumerate(self.semantic_tags):
            if i in seen:
                kept.append(t)
                continue
            age = now - t["ts"]
            if t["label"] in DYNAMIC:
                if age < 8.0:
                    kept.append(t)
                continue
            dx, dy = t["x"] - self.rx, t["y"] - self.ry
            d = math.hypot(dx, dy)
            rel_ang = abs(wrap_angle(math.atan2(dy, dx) - self.ryaw))
            if 0.35 < d < 2.2 and rel_ang < math.radians(22.0):
                t["miss"] = t.get("miss", 0) + 1
            if t.get("miss", 0) < 5 and age < 240.0:
                kept.append(t)
        self.semantic_tags = kept[-20:]

    def on_nav2_plan(self, msg: Path):
        self.nav2_plan_pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def start_panoramic_sweep(self, stops: int = 8):
        """Event-driven zero-blur 360-deg Virtual-LiDAR sweep (waits for 2 fresh scans at every 45° stop!)."""
        self.sweep_active = True
        self.sweep_total_stops = stops
        self.sweep_step_idx = 0
        self.sweep_start_odom_yaw = self.odom_yaw
        self.sweep_phase = "SETTLE"
        self.sweep_settle_until = time.time() + 0.30
        self.nav_state = f"360_SCAN_1/{stops}"
        self.cmd_pub.publish(Twist())
        self.get_logger().info(
            f"Starting event-driven {stops}-stop 360° Virtual-LiDAR sweep at ({self.rx:.2f}, {self.ry:.2f})!"
        )

    def control_loop(self):
        # 1) Lookup true SLAM-corrected pose (map -> base_footprint) from slam_toolbox
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time(), timeout=Duration(seconds=0.02))
            self.rx = tf.transform.translation.x
            self.ry = tf.transform.translation.y
            self.ryaw = yaw_from_quat(tf.transform.rotation)
            self.have_slam_tf = True
        except Exception:
            if self.have_odom:
                self.rx, self.ry, self.ryaw = self.odom_x, self.odom_y, self.odom_yaw

        # 2) Drive event-driven 8-stop zero-blur 360-deg panoramic sweep state machine
        if not self.sweep_active:
            return
        now = time.time()
        if self.sweep_phase == "SETTLE":
            self.cmd_pub.publish(Twist())
            if now >= self.sweep_settle_until and abs(self.rwz) < 0.08:
                # Require 2 brand-new stationary Virtual-LiDAR frames before turning to next angle!
                self.sweep_capture_target = self.wall_scan_count + 2
                self.sweep_capture_deadline = now + 2.5
                self.sweep_phase = "CAPTURE"
        elif self.sweep_phase == "CAPTURE":
            self.cmd_pub.publish(Twist())
            if self.wall_scan_count >= self.sweep_capture_target or now >= self.sweep_capture_deadline:
                self.sweep_step_idx += 1
                if self.sweep_step_idx >= self.sweep_total_stops:
                    # Atomic 11 cm holonomic commit-step toward widest open direction (>55 cm clear)
                    # so slam_toolbox (minimum_travel_distance=0.08) locks all 359/360 rays in 1 node!
                    best_dir = max(("fwd", "left", "right"), key=lambda k: self.phys_clear.get(k, 0.0))
                    if self.phys_clear.get(best_dir, 0.0) >= 0.55:
                        self.commit_origin_xy = (self.odom_x, self.odom_y)
                        self.commit_vel = (0.14, 0.0) if best_dir == "fwd" else ((0.0, 0.14) if best_dir == "left" else (0.0, -0.14))
                        self.commit_deadline = now + 1.4
                        self.sweep_phase = "COMMIT"
                        self.nav_state = "360_COMMIT"
                        self.get_logger().info(f"Committing full 360° scan with safe 11 cm {best_dir} glide!")
                        return
                    self.sweep_active = False
                    self.scanned_viewpoints.append((self.rx, self.ry))
                    self.nav_state = "AUTO_EXPLORING" if self.exploring else "SCAN_COMPLETE"
                    self.get_logger().info("360° Virtual-LiDAR panoramic sweep COMPLETE!")
                    return
                step_rad = (2.0 * math.pi) / float(self.sweep_total_stops)
                self.sweep_target_odom_yaw = wrap_angle(self.sweep_start_odom_yaw + self.sweep_step_idx * step_rad)
                self.sweep_phase = "TURN"
                self.sweep_turn_deadline = now + 3.2
                self.nav_state = f"360_SCAN_{self.sweep_step_idx + 1}/{self.sweep_total_stops}"
        elif self.sweep_phase == "COMMIT":
            moved = math.hypot(self.odom_x - self.commit_origin_xy[0], self.odom_y - self.commit_origin_xy[1])
            if moved >= 0.11 or now >= self.commit_deadline or self.bumper_hit:
                self.cmd_pub.publish(Twist())
                self.sweep_active = False
                self.scanned_viewpoints.append((self.rx, self.ry))
                # Wait 2.5 s after commit so slam_toolbox finishes publishing the updated 360° /map!
                self.explore_wait_until = now + 2.5
                self.no_frontier_streak = 0
                self.nav_state = "AUTO_EXPLORING" if self.exploring else "SCAN_COMPLETE"
                self.get_logger().info(f"360° Virtual-LiDAR sweep COMMITTED (moved {moved*100:.1f} cm)!")
            else:
                cmd = Twist()
                cmd.linear.x, cmd.linear.y = self.commit_vel
                self.cmd_pub.publish(cmd)
        elif self.sweep_phase == "TURN":
            err = wrap_angle(self.sweep_target_odom_yaw - self.odom_yaw)
            if abs(err) < 0.07 or now > self.sweep_turn_deadline:
                self.cmd_pub.publish(Twist())
                self.sweep_phase = "SETTLE"
                self.sweep_settle_until = now + 0.30  # Let wheels & gyro settle completely still!
            else:
                cmd = Twist()
                cmd.angular.z = max(-0.55, min(0.55, 1.3 * err))
                if abs(cmd.angular.z) < 0.28:
                    cmd.angular.z = math.copysign(0.28, err)
                self.cmd_pub.publish(cmd)

    def on_nav_cmd(self, msg: String):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        cmd = d.get("cmd", "")
        if cmd == "clear":
            self.dock_world = None
            self.semantic_tags = []
            self.scanned_viewpoints = []
            self.tried_frontiers = []
            self.exploring = False
            self.sweep_active = False
            self.slam_map = None
            self.cancel_nav2("CLEARED")
            if self.slam_reset_cli is not None and self.slam_reset_cli.service_is_ready():
                try:
                    self.slam_reset_cli.call_async(SlamReset.Request())
                except Exception:
                    pass
        elif cmd == "save":
            self.save_map_files()
        elif cmd == "stop":
            self.exploring = False
            self.sweep_active = False
            self.cancel_nav2("STOPPED")
        elif cmd == "scan360":
            self.exploring = False
            self.cancel_nav2("360_SCAN")
            self.start_panoramic_sweep(stops=8)
        elif cmd == "explore":
            self.cancel_nav2("AUTO_EXPLORING")
            self.exploring = True
            self.scanned_viewpoints = []
            self.tried_frontiers = []
            self.no_frontier_streak = 0
            # If slam_toolbox already has a rich local map (>600 free cells), dispatch first frontier immediately!
            free_cnt = 0
            if self.slam_map is not None:
                arr = np.asarray(self.slam_map.data, dtype=np.int16)
                free_cnt = int(np.count_nonzero((arr >= 0) & (arr < 25)))
            if free_cnt >= 600:
                self.scanned_viewpoints.append((self.rx, self.ry))
                self.explore_wait_until = time.time() + 0.3
                self.get_logger().info(f"Auto-Explore resuming on existing map ({free_cnt} free cells) -> picking next frontier!")
            else:
                self.start_panoramic_sweep(stops=8)
        elif cmd == "goal":
            self.exploring = False
            self.sweep_active = False
            self.send_nav2_goal(float(d.get("x", 0.0)), float(d.get("y", 0.0)))

    def find_next_frontier(self):
        """BFS-Reachable Clustered Information-Gain (NBV) frontier selector on official slam_toolbox /map."""
        if self.slam_map is None:
            return None
        info = self.slam_map.info
        w, h, res = info.width, info.height, info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        grid = np.asarray(self.slam_map.data, dtype=np.int16).reshape((h, w))

        free = (grid >= 0) & (grid < 25)
        unk = (grid == -1)
        occ = (grid >= 65).astype(np.uint8)

        # Inflate walls by 5 cells (25 cm, Ramu radius=25 cm) for reachability BFS!
        k_pass = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
        passable = (free & (cv2.dilate(occ, k_pass) == 0)).astype(np.uint8)

        # Compute connected component reachable from Ramu's current pose so we NEVER pick a goal
        # behind a closed wall that causes Nav2 to spin & abort!
        rgx = max(0, min(w - 1, int(math.floor((self.rx - ox) / res))))
        rgy = max(0, min(h - 1, int(math.floor((self.ry - oy) / res))))
        # Clear tiny 20 cm disk around Ramu's current center so BFS always seeds cleanly
        cv2.circle(passable, (rgx, rgy), 4, 1, -1)
        _, reach_lbls = cv2.connectedComponents(passable, connectivity=8)
        robot_comp = int(reach_lbls[rgy, rgx])
        reachable = (reach_lbls == robot_comp) if robot_comp > 0 else (passable > 0)

        # Inflate walls by 5 cells (25 cm, Ramu radius=25 cm) for safe doorway targets
        k_safe = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
        unsafe = cv2.dilate(occ, k_safe)
        k3 = np.ones((3, 3), np.uint8)
        frontier = (reachable & (cv2.dilate(unk.astype(np.uint8), k3) > 0) & (unsafe == 0)).astype(np.uint8)

        num_lbls, labels, stats, centroids = cv2.connectedComponentsWithStats(frontier, connectivity=8)
        best_pt = None
        best_score = -1e9
        for lbl in range(1, num_lbls):
            area = int(stats[lbl, cv2.CC_STAT_AREA])
            if area < 3:
                continue
            cx_g, cy_g = centroids[lbl]
            wx = ox + (cx_g + 0.5) * res
            wy = oy + (cy_g + 0.5) * res
            if abs(wx) > 5.5 or abs(wy) > 5.5:
                continue
            d = math.hypot(wx - self.rx, wy - self.ry)
            if d < 0.45:
                continue
            if any(math.hypot(wx - tx, wy - ty) < 0.75 for tx, ty in self.tried_frontiers):
                continue
            if any(math.hypot(wx - vx, wy - vy) < 0.85 for vx, vy in self.scanned_viewpoints):
                continue
            ys, xs = np.where(labels == lbl)
            dists = (xs - cx_g) ** 2 + (ys - cy_g) ** 2
            idx = int(np.argmin(dists))
            wx = ox + (float(xs[idx]) + 0.5) * res
            wy = oy + (float(ys[idx]) + 0.5) * res
            score = min(area, 60) / (d + 0.6)
            if score > best_score:
                best_score = score
                best_pt = (wx, wy)
        if best_pt is not None:
            self.get_logger().info(f"Picked BFS-reachable frontier -> ({best_pt[0]:.2f}, {best_pt[1]:.2f})")
            return best_pt

        # Reachable Corner-Peek Fallback: step to the farthest reachable safe floor cell
        # (>=25 cm from walls, >=0.75 m from prior viewpoints) so the next 360° sweep unlocks the next room!
        safe_reach = reachable & (unsafe == 0)
        ys, xs = np.where(safe_reach)
        best_d = 0.0
        for gx, gy in zip(xs[::2], ys[::2]):
            wx = ox + (float(gx) + 0.5) * res
            wy = oy + (float(gy) + 0.5) * res
            d = math.hypot(wx - self.rx, wy - self.ry)
            if d < 0.55:
                continue
            if any(math.hypot(wx - tx, wy - ty) < 0.70 for tx, ty in self.tried_frontiers):
                continue
            if any(math.hypot(wx - vx, wy - vy) < 0.75 for vx, vy in self.scanned_viewpoints):
                continue
            if d > best_d:
                best_d = d
                best_pt = (wx, wy)
        if best_pt is not None:
            self.get_logger().info(f"Picked Corner-Peek viewpoint -> ({best_pt[0]:.2f}, {best_pt[1]:.2f}) d={best_d:.2f}m")
        return best_pt

    def explore_tick(self):
        if not self.exploring or not self.have_odom or self.sweep_active:
            return
        if time.time() < self.explore_wait_until:
            return
        if self.active_goal_handle is not None:
            return
        pt = self.find_next_frontier()
        if pt is None:
            self.no_frontier_streak += 1
            if self.no_frontier_streak < 3:
                return
            self.exploring = False
            self.save_map_files()
            self.get_logger().info("Panoramic Auto-Explore COMPLETE! Crisp map saved -> returning home!")
            self.send_nav2_goal(0.0, 0.0)
            self.nav_state = "EXPLORE_DONE"
            return
        self.no_frontier_streak = 0
        self.tried_frontiers.append(pt)
        self.send_nav2_goal(pt[0], pt[1])
        self.nav_state = "AUTO_EXPLORING"

    def cancel_nav2(self, reason="STOPPED"):
        if self.active_goal_handle is not None:
            try:
                self.active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.active_goal_handle = None
        self.goal_xy = None
        self.nav2_plan_pts = []
        self.nav_state = reason
        self.cmd_pub.publish(Twist())

    def send_nav2_goal(self, gx: float, gy: float):
        if not self.nav2_client.wait_for_server(timeout_sec=1.5):
            self.nav_state = "NAV2_STARTING"
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        ang = math.atan2(gy - self.ry, gx - self.rx)
        goal.pose.pose.orientation.z = math.sin(0.5 * ang)
        goal.pose.pose.orientation.w = math.cos(0.5 * ang)

        self.goal_xy = (gx, gy)
        self.nav_state = "NAV2_PLANNING"
        self.get_logger().info(f"Sending Nav2 MPPI goal -> ({gx:.2f}, {gy:.2f})")
        fut = self.nav2_client.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, fut):
        gh = fut.result()
        if not gh or not gh.accepted:
            self.nav_state = "NAV2_REJECTED"
            return
        self.active_goal_handle = gh
        self.nav_state = "NAV2_MPPI_ACTIVE"
        gh.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, fut):
        try:
            status = fut.result().status
            if status == 4:
                self.nav_state = "GOAL_REACHED"
                # After reaching an Auto-Explore frontier, pause for a fresh 360° Virtual-LiDAR sweep!
                if self.exploring:
                    self.active_goal_handle = None
                    self.start_panoramic_sweep(stops=8)
                    return
            elif status == 5:
                self.nav_state = "STOPPED"
            else:
                self.nav_state = "NAV2_ABORTED"
        except Exception:
            self.nav_state = "IDLE"
        self.active_goal_handle = None

    def save_map_files(self):
        if self.slam_map is None:
            return
        info = self.slam_map.info
        w, h, res = info.width, info.height, info.resolution
        grid = np.asarray(self.slam_map.data, dtype=np.int16).reshape((h, w))
        pgm = np.full((h, w), 205, dtype=np.uint8)
        pgm[(grid >= 0) & (grid < 25)] = 254
        pgm[grid >= 65] = 0
        cv2.imwrite(os.path.join(MAP_DIR, "home_map.pgm"), np.flipud(pgm))
        with open(os.path.join(MAP_DIR, "home_map.yaml"), "w") as f:
            f.write(
                f"image: home_map.pgm\nmode: trinary\nresolution: {res}\n"
                f"origin: [{info.origin.position.x}, {info.origin.position.y}, 0.0]\n"
                f"negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
            )
        self.get_logger().info(f"Saved crisp slam_toolbox map ({w}x{h}) to ~/ramu_ws/maps/home_map.pgm!")

    def render_live_map(self):
        # 480x480 crisp LiDAR-style map covering [-4..+4 m] in X & Y (exact match to Command Center clickMap!)
        out_res = (2.0 * VIEW_HALF_M) / 160.0  # 0.05 m/cell
        canvas = np.full((160, 160, 3), (38, 25, 18), dtype=np.uint8)  # Deep slate unknown

        if self.slam_map is not None:
            info = self.slam_map.info
            mw, mh, mres = info.width, info.height, info.resolution
            ox, oy = info.origin.position.x, info.origin.position.y
            grid = np.asarray(self.slam_map.data, dtype=np.int16).reshape((mh, mw))

            # Clean isolated 1-pixel specks on display layer while preserving every true wall line!
            raw_occ = (grid >= 65).astype(np.uint8)
            n_l, lbls, stats, _ = cv2.connectedComponentsWithStats(raw_occ, connectivity=8)
            clean_occ = np.zeros_like(raw_occ)
            for l in range(1, n_l):
                if stats[l, cv2.CC_STAT_AREA] >= 2:
                    clean_occ[lbls == l] = 1

            # Project slam_toolbox dynamic-origin grid onto fixed [-4..+4 m] 160x160 viewport
            xs = np.linspace(-VIEW_HALF_M + out_res * 0.5, VIEW_HALF_M - out_res * 0.5, 160)
            ys = np.linspace(-VIEW_HALF_M + out_res * 0.5, VIEW_HALF_M - out_res * 0.5, 160)
            ix = np.floor((xs - ox) / mres).astype(np.int32)
            iy = np.floor((ys - oy) / mres).astype(np.int32)
            vx = (ix >= 0) & (ix < mw)
            vy = (iy >= 0) & (iy < mh)
            gx, gy = np.meshgrid(np.clip(ix, 0, mw - 1), np.clip(iy, 0, mh - 1))
            valid = np.outer(vy, vx)

            sampled = grid[gy, gx]
            sampled_occ = clean_occ[gy, gx]
            canvas[valid & (sampled >= 0) & (sampled < 25)] = (248, 244, 238)  # Crisp bright floor
            canvas[valid & (sampled_occ > 0)] = (45, 55, 245)                  # Razor-sharp LiDAR walls!

        canvas = np.flipud(canvas)
        vis = cv2.resize(canvas, (480, 480), interpolation=cv2.INTER_NEAREST)

        # Subtle 1m engineering grid across -5..+5 m
        for m in range(-4, 5):
            px = int((m + VIEW_HALF_M) / (2.0 * VIEW_HALF_M) * 480)
            cv2.line(vis, (px, 0), (px, 480), (48, 60, 78), 1)
            cv2.line(vis, (0, px), (480, px), (48, 60, 78), 1)

        def w2px(wx, wy):
            return (
                int((wx + VIEW_HALF_M) / (2.0 * VIEW_HALF_M) * 480),
                int((VIEW_HALF_M - wy) / (2.0 * VIEW_HALF_M) * 480),
            )

        # Draw live glowing cyan Virtual-LiDAR scan hits so user sees real-time laser wall tracking!
        if self.latest_wall_scan is not None and self.have_odom:
            sc = self.latest_wall_scan
            ang = sc.angle_min
            for i, r in enumerate(sc.ranges):
                if i % 2 == 0 and math.isfinite(r) and sc.range_min <= r <= sc.range_max:
                    hx = self.rx + r * math.cos(self.ryaw + ang)
                    hy = self.ry + r * math.sin(self.ryaw + ang)
                    hu, hv = w2px(hx, hy)
                    if 0 <= hu < 480 and 0 <= hv < 480:
                        cv2.circle(vis, (hu, hv), 2, (255, 235, 60), -1)
                ang += sc.angle_increment

        # Official Nav2 /plan path
        if len(self.nav2_plan_pts) >= 2:
            for i in range(0, len(self.nav2_plan_pts) - 1, 2):
                p1 = w2px(*self.nav2_plan_pts[i])
                p2 = w2px(*self.nav2_plan_pts[min(i + 2, len(self.nav2_plan_pts) - 1)])
                cv2.line(vis, p1, p2, (250, 200, 40), 2)

        if self.goal_xy is not None:
            cv2.circle(vis, w2px(*self.goal_xy), 7, (34, 197, 94), 2)

        if self.dock_world is not None:
            du, dv = w2px(*self.dock_world)
            cv2.rectangle(vis, (du - 6, dv - 6), (du + 6, dv + 6), (0, 215, 255), -1)
            cv2.putText(vis, "DOCK", (du + 8, dv + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 215, 255), 1)

        for t in list(self.semantic_tags):
            tu, tv = w2px(t["x"], t["y"])
            if 8 <= tu <= 472 and 14 <= tv <= 472:
                lbl = t["label"].upper()
                col = (240, 120, 255) if lbl in ("PERSON", "DOG", "CAT") else (
                    (0, 155, 255) if lbl in ("CHAIR", "DINING TABLE", "COUCH", "BED") else (120, 230, 100)
                )
                cv2.circle(vis, (tu, tv), 5, col, -1)
                cv2.putText(vis, lbl, (tu + 7, tv + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, col, 1, cv2.LINE_AA)

        if self.have_odom:
            ru, rv = w2px(self.rx, self.ry)
            cv2.circle(vis, (ru, rv), int(ROBOT_RADIUS_M / (2.0 * VIEW_HALF_M) * 480), (16, 185, 129), 2)
            hu, hv = w2px(self.rx + 0.34 * math.cos(self.ryaw), self.ry + 0.34 * math.sin(self.ryaw))
            cv2.arrowedLine(vis, (ru, rv), (hu, hv), (52, 211, 153), 2, tipLength=0.35)

        tmp_png = LIVE_PNG + ".tmp.png"
        cv2.imwrite(tmp_png, vis)
        os.replace(tmp_png, LIVE_PNG)

        meta = String()
        meta.data = json.dumps({
            "nav_state": self.nav_state,
            "goal": self.goal_xy,
            "dock": self.dock_world,
            "path_pts": len(self.nav2_plan_pts),
            "slam_tf": self.have_slam_tf,
        })
        self.meta_pub.publish(meta)


def main():
    rclpy.init()
    node = RamuSlamNavBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
