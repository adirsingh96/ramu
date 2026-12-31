#!/usr/bin/env python3
"""
Ramu Stage-1 — Upgrade A: Official slam_toolbox Architectural Wall Renderer + Rear-Safe Nav2 Bridge
===================================================================================================
- Consumes pose-graph-optimized /map & map -> base_footprint TF directly from OFFICIAL ROS 2 Humble
  slam_toolbox (Ceres scan matching + loop closure on 720-ray 0.5° keyframe panoramas).
- Architectural Manhattan Wall Regularizer:
    * Despeckles isolated <3-cell floor noise dots (prevents pinched doorways!)
    * Detects apartment dominant wall angle (theta_dom & theta_dom+90°) via HoughLinesP
    * Bridges conservative <=15 cm micro-gaps (strictly preserving >=60 cm doorways) and snaps
      straight architectural walls into continuous 1-cell crisp red lines while preserving organic
      furniture contours!
- Renders Ramu's exact 8-point 54x48 cm rotated polygon footprint (highlighting the rear tail guard)
  + live 720-ray cyan Virtual-LiDAR hits + Nav2 MPPI /plan + semantic tags + Wall Dock ArUco.
- Coordinates PANO_ONLY / RESET_RING keyframe mode with ramu_ai_vision_node so ONLY complete
  8-stop 360° panoramas commit into slam_toolbox during Auto-Explore and 360° Scan!
"""

import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int32, String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

try:
    from slam_toolbox.srv import Reset as SlamReset
except Exception:
    SlamReset = None

# Exact Ramu Stage-1 8-point polygon matching ramu_nav2_mppi_params.yaml (54x48 cm)
ROBOT_FOOTPRINT_PTS = [
    (0.27, 0.16), (0.16, 0.24), (-0.06, 0.24), (-0.27, 0.19),
    (-0.27, -0.19), (-0.06, -0.24), (0.16, -0.24), (0.27, -0.16),
]
MAP_DIR = os.path.expanduser("~/ramu_ws/maps")
LIVE_PNG = "/tmp/ramu_live_map.png"
VIEW_HALF_M = 7.0  # 14m x 14m Command Center click viewport (-7..+7 m) -> whole 13.35 m apartment fits!
VIEW_CELLS = int(round((2.0 * VIEW_HALF_M) / 0.05))  # 280 cells -> exact 0.05 m/cell 1:1 with slam_toolbox

# Frontier selection (audited on the live Run #7 map, 2026-12-29)
FRONTIER_SAFE_K = 13        # 30 cm sweep-stop wall clearance (was 17 = 40 cm -> sealed corridors)
FRONTIER_MAX_ABS_M = 15.0   # was 5.5 m -> silently dropped frontiers deeper than 5.5 m (Run #6 map = 13.35 m long)
GAIN_RADIUS_CELLS = 20      # 1.0 m information-gain window
GAIN_NORM_CELLS = 400.0     # ~1 m^2 of unknown doubles a frontier's score
FRONTIER_MIN_GAIN = 180.0   # >= 0.45 m^2 of real unseen room -> skips tiny box/chair shadows!
SWEEP_ON_PROGRESS_M = 1.85  # Skip redundant sweeps inside already-mapped room (was 1.25 m)!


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


def regularize_walls(grid: np.ndarray) -> tuple:
    """
    Connect collinear wall segments FIRST (even dotted far walls at 4.5-5.5 m!) into continuous
    1-cell architectural Manhattan lines (maxLineGap=3 cells = 15 cm -> NEVER bridges doorways!),
    and remove isolated 1-2 px floor clutter specks. Returns (clean_occ, continuous_occ).
    """
    raw_occ = (grid >= 65).astype(np.uint8)
    h, w = raw_occ.shape
    if raw_occ.size == 0 or h < 3 or w < 3:
        return raw_occ, raw_occ

    # 1) Bridge only 1-cell diagonal/orthogonal breaks along real walls BEFORE connected-component filtering
    #    so far 4.5-5.5 m walls don't get broken into 1-px dots and discarded!
    k3 = np.ones((3, 3), np.uint8)
    bridged = cv2.morphologyEx(raw_occ, cv2.MORPH_CLOSE, k3)
    n_l, lbls, stats, _ = cv2.connectedComponentsWithStats(bridged, connectivity=8)
    clean_occ = np.zeros_like(raw_occ)
    for l in range(1, n_l):
        # Keep any connected wall/obstacle structure with >= 3 raw occupied hits
        if int(np.count_nonzero(raw_occ[lbls == l])) >= 3:
            clean_occ[lbls == l] = raw_occ[lbls == l]

    # 2) Detect collinear wall segments on raw_occ (min 20 cm long, bridge max 15 cm micro-gaps)
    lines = cv2.HoughLinesP(
        (raw_occ * 255).astype(np.uint8),
        rho=1,
        theta=np.pi / 180.0,
        threshold=4,
        minLineLength=4,
        maxLineGap=3,
    )
    if lines is None or len(lines) < 2:
        # Even on single-wall startup view, close 1-cell breaks along the detected wall contour
        cont_single = np.zeros_like(raw_occ)
        for l in range(1, n_l):
            if int(np.count_nonzero(raw_occ[lbls == l])) >= 3:
                cont_single[lbls == l] = 1
        return clean_occ, cont_single

    # 3) Build length-weighted orientation histogram modulo 90 deg to find apartment wall axis
    hist = np.zeros(90, dtype=np.float32)
    segs = []
    for seg in lines[:, 0, :]:
        x1, y1, x2, y2 = int(seg[0]), int(seg[1]), int(seg[2]), int(seg[3])
        dx, dy = float(x2 - x1), float(y2 - y1)
        length = math.hypot(dx, dy)
        if length < 4.0:
            continue
        ang180 = math.degrees(math.atan2(dy, dx)) % 180.0
        b90 = int(round(ang180 % 90.0)) % 90
        hist[b90] += length
        segs.append((x1, y1, x2, y2, length, ang180))

    if not segs or float(hist.max()) <= 0.0:
        return clean_occ, clean_occ

    smooth_hist = np.zeros(90, dtype=np.float32)
    for b in range(90):
        smooth_hist[b] = (
            0.10 * hist[(b - 2) % 90]
            + 0.20 * hist[(b - 1) % 90]
            + 0.40 * hist[b]
            + 0.20 * hist[(b + 1) % 90]
            + 0.10 * hist[(b + 2) % 90]
        )
    dom_deg = float(np.argmax(smooth_hist))
    perp_deg = (dom_deg + 90.0) % 180.0

    def ang_diff_180(a, b):
        d = abs(a - b) % 180.0
        return min(d, 180.0 - d)

    # Draw crisp 1-cell continuous lines: snap within +-14 deg of Manhattan axes, keep clean straight
    # diagonal walls continuous as well (still capped strictly at maxLineGap=3 cells = 15 cm!)
    wall_lines = np.zeros_like(raw_occ)
    for x1, y1, x2, y2, length, ang180 in segs:
        d1 = ang_diff_180(ang180, dom_deg)
        d2 = ang_diff_180(ang180, perp_deg)
        if min(d1, d2) <= 14.0:
            snap_deg = dom_deg if d1 <= d2 else perp_deg
            snap_rad = math.radians(snap_deg)
            mx, my = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
            half_l = 0.5 * length
            ux, uy = math.cos(snap_rad), math.sin(snap_rad)
            p1 = (max(0, min(w - 1, int(round(mx - half_l * ux)))), max(0, min(h - 1, int(round(my - half_l * uy)))))
            p2 = (max(0, min(w - 1, int(round(mx + half_l * ux)))), max(0, min(h - 1, int(round(my + half_l * uy)))))
            cv2.line(wall_lines, p1, p2, 1, 1)
        elif length >= 5.0:
            cv2.line(wall_lines, (x1, y1), (x2, y2), 1, 1)

    # Keep non-line organic furniture contours >2 cells away from continuous walls
    near_wall = cv2.dilate(wall_lines, np.ones((5, 5), dtype=np.uint8))
    organic_occ = clean_occ & (near_wall == 0)
    continuous_occ = np.clip(wall_lines | organic_occ, 0, 1).astype(np.uint8)
    return clean_occ, continuous_occ


def strip_interior_ghosts(occ: np.ndarray, unk: np.ndarray, max_area: int = 30, min_interior_frac: float = 0.70) -> np.ndarray:
    """Remove isolated AI-depth ghost slivers mostly surrounded by open white floor (>15 cm from unknown)."""
    if occ.size == 0:
        return occ
    near_unk = cv2.dilate(unk.astype(np.uint8), np.ones((7, 7), dtype=np.uint8)) > 0
    n_l, lbls, stats, _ = cv2.connectedComponentsWithStats(occ.astype(np.uint8), connectivity=8)
    out = occ.astype(np.uint8).copy()
    for i in range(1, n_l):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area <= max_area:
            m = (lbls == i)
            in_frac = float(np.count_nonzero(m & (~near_unk))) / float(max(1, area))
            if in_frac >= min_interior_frac:
                out[m] = 0
    return out


class RamuSlamNavBridge(Node):
    def __init__(self):
        super().__init__("ramu_mapper_nav")
        os.makedirs(MAP_DIR, exist_ok=True)

        # SLAM pose (exact SE(2) map -> odom updated on every slam_toolbox /pose keyframe, broadcast @ 20 Hz!)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.mo_x = 0.0
        self.mo_y = 0.0
        self.mo_yaw = 0.0
        self.rx = self.ry = self.ryaw = self.rwz = 0.0
        self.odom_x = self.odom_y = self.odom_yaw = 0.0
        self.have_odom = False
        self.have_slam_tf = True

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
        self.goal_start_ts = 0.0
        self.goal_prog_xy = (0.0, 0.0)
        self.goal_prog_ts = 0.0
        self.nav2_plan_pts = []

        # 8-Stop 360-deg Event-Driven Zero-Blur Panoramic Sweep + NBV Frontier Auto-Explorer
        self.exploring = False
        self.sweep_active = False
        self.sweep_step_idx = 0
        self.sweep_total_stops = 8
        self.sweep_dir = 1
        self.sweep_phase = "IDLE"     # "SETTLE", "CAPTURE", "TURN", or "COMMIT"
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
        self.stitch_seq = 0
        self.explore_start_ts = 0.0
        self.scanned_viewpoints = []
        self.visited_trail = []
        self.tried_frontiers = []
        self.frontier_fails = []
        self.stall_zones = []
        self.goal_abort_counts = {}
        self.goal_abort_poses = {}
        self.deferred_frontiers = []
        self.hub_retreat_count = 0
        self.goal_gain = 0.0
        self.explore_wait_until = 0.0
        self.no_frontier_streak = 0
        self.bumper_hit = False
        # 3-way sensor-guarded holonomic escape (glides 32 cm toward widest open fwd/left/right ToF!)
        self.pullout_active = False
        self.pullout_dir = "fwd"
        self.pullout_vel = (0.14, 0.0)
        self.pullout_origin_xy = (0.0, 0.0)
        self.pullout_deadline = 0.0
        self.last_pullout_ts = 0.0
        self.last_escape_dir = None
        self.last_escape_xy = None
        self.turn180_active = False
        self.turn180_target_yaw = 0.0
        self.turn180_deadline = 0.0

        # Publishers
        self.meta_pub = self.create_publisher(String, "/ramu/map_meta", 10)
        self.mode_pub = self.create_publisher(String, "/ramu/sweep_mode", 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.slam_reset_cli = self.create_client(SlamReset, "/slam_toolbox/reset") if SlamReset is not None else None

        # Subscriptions (TRANSIENT_LOCAL QoS matches slam_toolbox /map!)
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.clean_map_pub = self.create_publisher(OccupancyGrid, "/map_clean", map_qos)
        self.create_subscription(OccupancyGrid, "/map", self.on_slam_map, map_qos)
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self.on_slam_pose, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(LaserScan, "/virtual_lidar/live_scan", self.on_wall_scan, 5)
        self.create_subscription(Int32, "/virtual_lidar/stitch_seq", self.on_stitch_seq, 10)
        self.create_subscription(LaserScan, "/sensors/scan", self.on_phys_scan, 5)
        self.create_subscription(Bool, "/sensors/bumper", self.on_bumper, 10)
        self.create_subscription(Bool, "/ramu/wheel_slip", self.on_wheel_slip, 10)
        self.create_subscription(PoseStamped, "/dock/aruco_pose", self.on_aruco, 10)
        self.create_subscription(String, "/ramu/ai_detections", self.on_ai_dets, 5)
        self.create_subscription(String, "/ramu/nav_cmd", self.on_nav_cmd, 10)
        self.create_subscription(Path, "/plan", self.on_nav2_plan, 5)

        self.create_timer(0.05, self.control_loop)     # 20 Hz TF lookup + panoramic sweep control
        self.create_timer(0.45, self.render_live_map)  # ~2.2 Hz crisp architectural map PNG
        self.create_timer(1.20, self.explore_tick)     # Clustered NBV frontier dispatcher
        self.get_logger().info("Ramu Upgrade-A Architectural Wall Renderer + Rear-Safe Nav2 Bridge READY!")

    def _pub_sweep_mode(self, mode: str):
        m = String()
        m.data = mode
        self.mode_pub.publish(m)

    def _carve_visited_trail(self, occ_u8: np.ndarray, free_u8: np.ndarray, ox: float, oy: float, res: float, h: int, w: int):
        """Pillar 1: Physically guarantee every driven corridor/doorway (25 cm radius) stays OPEN in /map_clean & BFS!"""
        pts = list(self.visited_trail)
        if self.have_odom:
            pts.append((self.rx, self.ry))
        if not pts:
            return
        r_cells = max(3, int(round(0.25 / max(res, 1e-4))))
        prev_px = None
        prev_w = None
        for wx, wy in pts:
            gx = int(math.floor((wx - ox) / res))
            gy = int(math.floor((wy - oy) / res))
            if 0 <= gx < w and 0 <= gy < h:
                cv2.circle(free_u8, (gx, gy), r_cells, 1, -1)
                cv2.circle(occ_u8, (gx, gy), r_cells, 0, -1)
                if prev_px is not None and math.hypot(wx - prev_w[0], wy - prev_w[1]) < 0.55:
                    cv2.line(free_u8, prev_px, (gx, gy), 1, thickness=r_cells * 2)
                    cv2.line(occ_u8, prev_px, (gx, gy), 0, thickness=r_cells * 2)
                prev_px = (gx, gy)
                prev_w = (wx, wy)
            else:
                prev_px = None
                prev_w = None

    def on_slam_map(self, msg: OccupancyGrid):
        self.slam_map = msg
        w, h = msg.info.width, msg.info.height
        if w < 3 or h < 3:
            self.clean_map_pub.publish(msg)
            return
        ox, oy, res = msg.info.origin.position.x, msg.info.origin.position.y, msg.info.resolution
        grid = np.asarray(msg.data, dtype=np.int16).reshape((h, w))
        raw_free = ((grid >= 0) & (grid < 25)).astype(np.uint8)
        unk = (grid == -1).astype(np.uint8)
        clean_occ, _ = regularize_walls(grid)
        occ_clean = strip_interior_ghosts(clean_occ, unk, max_area=30)
        solid_free = cv2.morphologyEx(raw_free, cv2.MORPH_CLOSE, np.ones((3, 3), dtype=np.uint8))
        self._carve_visited_trail(occ_clean, solid_free, ox, oy, res, h, w)
        out_grid = np.full((h, w), -1, dtype=np.int8)
        out_grid[solid_free > 0] = 0
        out_grid[occ_clean > 0] = 100
        cmsg = OccupancyGrid()
        cmsg.header = msg.header
        cmsg.info = msg.info
        cmsg.data = out_grid.ravel().tolist()
        self.clean_map_pub.publish(cmsg)

    def on_slam_pose(self, msg: PoseWithCovarianceStamped):
        """Update exact SE(2) map -> odom transform whenever slam_toolbox optimizes a 1080-ray keyframe."""
        mx = float(msg.pose.pose.position.x)
        my = float(msg.pose.pose.position.y)
        myaw = yaw_from_quat(msg.pose.pose.orientation)
        ox, oy, oyaw = self.odom_x, self.odom_y, self.odom_yaw
        try:
            tf = self.tf_buffer.lookup_transform("odom", "base_footprint", msg.header.stamp, timeout=Duration(seconds=0.05))
            ox = tf.transform.translation.x
            oy = tf.transform.translation.y
            oyaw = yaw_from_quat(tf.transform.rotation)
        except Exception:
            pass
        dyaw = wrap_angle(myaw - oyaw)
        c, s = math.cos(dyaw), math.sin(dyaw)
        self.mo_x = mx - (c * ox - s * oy)
        self.mo_y = my - (s * ox + c * oy)
        self.mo_yaw = dyaw
        self.have_slam_tf = True
        self.get_logger().info(
            f"SLAM keyframe /pose locked -> map=({mx:.2f},{my:.2f},{math.degrees(myaw):.1f}°) "
            f"map->odom=({self.mo_x:+.2f},{self.mo_y:+.2f},{math.degrees(self.mo_yaw):+.1f}°)"
        )

    def on_wall_scan(self, msg: LaserScan):
        self.latest_wall_scan = msg
        self.wall_scan_count += 1

    def on_stitch_seq(self, msg: Int32):
        self.stitch_seq = int(msg.data)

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
            now = time.time()
            if (
                self.exploring
                and not self.pullout_active
                and not self.turn180_active
                and (now - self.last_pullout_ts) >= 4.0
            ):
                self.no_frontier_streak = 0
                if self.goal_xy is not None and math.hypot(self.rx - self.goal_xy[0], self.ry - self.goal_xy[1]) < 1.80:
                    self._record_failed_goal(self.goal_xy[0], self.goal_xy[1])
                self.stall_zones.append((self.rx, self.ry, now + 120.0))
                # Never throw away a nearly-complete sweep (>=600 rays or >=65% done) on a late corner bump!
                if self.sweep_active and self.sweep_step_idx >= max(3, self.sweep_total_stops - 4):
                    self._pub_sweep_mode("COMMIT_PANO")
                    self.scanned_viewpoints.append((self.rx, self.ry))
                    self.get_logger().info(
                        f"BUMPER_HIT late in sweep ({self.sweep_step_idx}/{self.sweep_total_stops}) -> COMMIT_PANO saved before backoff!"
                    )
                self.sweep_active = False
                self.cancel_nav2("BUMPER_ESCAPE")
                # Short 12 cm straight backoff un-presses the bumper cleanly off the wall, then chains into a 180° turn!
                self.pullout_active = True
                self.pullout_dir = "back"
                self.pullout_vel = (-0.12, 0.0)
                self.pullout_origin_xy = (self.odom_x, self.odom_y)
                self.pullout_deadline = now + 1.2
                self.last_pullout_ts = now
                self.last_escape_dir = "back"
                self.last_escape_xy = (self.rx, self.ry)
                self.nav_state = "BUMPER_BACKOFF"
                self.get_logger().info("BUMPER_HIT -> 12 cm backoff + 180° turn away from wall!")

    def on_wheel_slip(self, msg: Bool):
        """Instant visual wheel-slip reflex: stop pushing snag & holonomically step sideways into open floor!"""
        if not msg.data or not (self.exploring or self.sweep_active or self.active_goal_handle is not None):
            return
        now = time.time()
        if (now - self.last_pullout_ts) < 5.0:
            return
        self.get_logger().warn("Visual WHEEL_SLIP triggered -> stopping Nav2 & stepping sideways away from snag!")
        self.cmd_pub.publish(Twist())
        self.sweep_active = False
        self.cancel_nav2("WHEEL_SLIP_ESCAPE")
        # Prefer pure sideways escape (left/right >= 0.55 m) so we NEVER push deeper into a front snag!
        side_dir = max(("left", "right"), key=lambda k: self.phys_clear.get(k, 0.0))
        side_clr = self.phys_clear.get(side_dir, 0.0)
        if side_clr >= 0.55:
            self.pullout_active = True
            self.pullout_dir = side_dir
            self.pullout_vel = (0.0, 0.16) if side_dir == "left" else (0.0, -0.16)
            self.pullout_origin_xy = (self.odom_x, self.odom_y)
            self.pullout_deadline = now + 2.2
            self.last_pullout_ts = now
            self.nav_state = f"SLIP_ESCAPE_{side_dir.upper()}"
        else:
            self.pullout_active = True
            self.pullout_dir = "back"
            self.pullout_vel = (-0.14, 0.0)
            self.pullout_origin_xy = (self.odom_x, self.odom_y)
            self.pullout_deadline = now + 1.4
            self.last_pullout_ts = now
            self.nav_state = "SLIP_BACKOFF_TURN180"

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
        hfov_rad = math.radians(32.8)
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

    def _recommended_sweep_stops(self) -> int:
        try:
            if os.path.exists("/tmp/ramu_debug_stats.json"):
                with open("/tmp/ramu_debug_stats.json", "r") as f:
                    hfov = float(json.load(f).get("hfov_deg", 32.8))
                if hfov >= 90.0:
                    return 4   # 0.5x Ultrawide Landscape (~10 s/room!)
                if hfov >= 54.0:
                    return 8   # 1x Landscape 68.5° (45° step, ~28 s/room, ZERO pie-slice wedges!)
        except Exception:
            pass
        return 12              # 1x Portrait 32.8° (gap-free fallback)

    def start_panoramic_sweep(self, stops: int = None):
        """Event-driven zero-blur 1080-ray 360-deg Virtual-LiDAR sweep (adaptive stop count from live HFOV)."""
        if stops is None:
            stops = self._recommended_sweep_stops()
        self._pub_sweep_mode("RESET_RING")
        self.sweep_active = True
        self.sweep_total_stops = stops
        self.sweep_step_idx = 0
        self.sweep_start_odom_yaw = self.odom_yaw
        self.sweep_dir = -1  # CW verified 0.35% error (+1.28 deg/rev) with GYRO_Z_SCALE=1.0165f
        self.sweep_phase = "SETTLE"
        self.sweep_settle_until = time.time() + 0.35
        self.nav_state = f"360_SCAN_1/{stops}"
        self.cmd_pub.publish(Twist())
        self.get_logger().info(
            f"Starting high-res {stops}-stop 1080-ray 360° sweep ({'CCW' if self.sweep_dir > 0 else 'CW'}) at ({self.rx:.2f}, {self.ry:.2f})!"
        )

    def control_loop(self):
        # 1) Broadcast fresh 20 Hz map -> odom TF (0.00 s lag for Nav2 MPPI between 1080-ray room keyframes!)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = "map"
        tf_msg.child_frame_id = "odom"
        tf_msg.transform.translation.x = self.mo_x
        tf_msg.transform.translation.y = self.mo_y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.z = math.sin(0.5 * self.mo_yaw)
        tf_msg.transform.rotation.w = math.cos(0.5 * self.mo_yaw)
        self.tf_broadcaster.sendTransform(tf_msg)

        if self.have_odom:
            c, s = math.cos(self.mo_yaw), math.sin(self.mo_yaw)
            self.rx = self.mo_x + (c * self.odom_x - s * self.odom_y)
            self.ry = self.mo_y + (s * self.odom_x + c * self.odom_y)
            self.ryaw = wrap_angle(self.mo_yaw + self.odom_yaw)
        if self.have_odom and not self.bumper_hit:
            if not self.visited_trail or math.hypot(self.rx - self.visited_trail[-1][0], self.ry - self.visited_trail[-1][1]) >= 0.10:
                self.visited_trail.append((self.rx, self.ry))
                if len(self.visited_trail) > 2500:
                    self.visited_trail = self.visited_trail[-2500:]

        # 2a) 180° doorway-turn escape (breaks left<->right oscillation in tight pockets!)
        if self.turn180_active:
            now = time.time()
            err = wrap_angle(self.turn180_target_yaw - self.odom_yaw)
            if abs(err) < 0.10 or now >= self.turn180_deadline or self.bumper_hit:
                self.cmd_pub.publish(Twist())
                self.turn180_active = False
                min_vp = min(
                    (math.hypot(self.rx - vx, self.ry - vy) for vx, vy in self.scanned_viewpoints),
                    default=99.0,
                )
                min_clear = min(
                    self.phys_clear.get("fwd", 0.0),
                    self.phys_clear.get("left", 0.0),
                    self.phys_clear.get("right", 0.0),
                )
                if self.exploring and not self.bumper_hit and min_vp >= SWEEP_ON_PROGRESS_M and min_clear >= 0.45:
                    self.get_logger().info(
                        f"180° escape complete & {min_vp:.2f} m from prior sweeps (clear={min_clear:.2f}m) -> Sweep-on-Progress 360°!"
                    )
                    self.start_panoramic_sweep()
                else:
                    self.explore_wait_until = now + 0.5
                    self.nav_state = "AUTO_EXPLORING" if self.exploring else "IDLE"
                    self.get_logger().info(
                        f"180° doorway-turn escape COMPLETE (clear={min_clear:.2f}m -> drive out before sweeping)!"
                    )
            else:
                cmd = Twist()
                wz = max(-0.55, min(0.55, 1.3 * err))
                if abs(wz) < 0.30:
                    wz = math.copysign(0.30, err)
                cmd.angular.z = wz
                self.cmd_pub.publish(cmd)
            return

        # 2) 3-way sensor-guarded holonomic escape OR 12 cm bumper-release backoff -> 180° turn
        if self.pullout_active:
            now = time.time()
            moved = math.hypot(self.odom_x - self.pullout_origin_xy[0], self.odom_y - self.pullout_origin_xy[1])
            if self.pullout_dir == "back":
                if moved >= 0.12 or now >= self.pullout_deadline:
                    self.cmd_pub.publish(Twist())
                    self.pullout_active = False
                    self.turn180_active = True
                    self.turn180_target_yaw = wrap_angle(self.odom_yaw + math.pi)
                    self.turn180_deadline = now + 6.5
                    self.last_escape_dir = "turn180"
                    self.last_escape_xy = (self.rx, self.ry)
                    self.nav_state = "BUMPER_TURN180"
                    self.get_logger().info("Bumper backoff complete -> turning 180° into open floor!")
                else:
                    cmd = Twist()
                    cmd.linear.x, cmd.linear.y = self.pullout_vel
                    self.cmd_pub.publish(cmd)
                return
            dir_clear = self.phys_clear.get(self.pullout_dir, 0.0)
            bmp_stop = self.bumper_hit and (self.pullout_dir == "fwd")
            if moved >= 0.32 or now >= self.pullout_deadline or bmp_stop or dir_clear < 0.35:
                self.cmd_pub.publish(Twist())
                self.pullout_active = False
                self.get_logger().info(
                    f"Holonomic {self.pullout_dir} escape COMPLETE (moved {moved*100:.1f} cm into open floor)!"
                )
                # Sweep-on-Progress: if we drove >=1.25 m into a new unmapped area before aborting,
                # capture a 1080-ray 360° panorama RIGHT HERE instead of throwing away the drive!
                min_vp = min(
                    (math.hypot(self.rx - vx, self.ry - vy) for vx, vy in self.scanned_viewpoints),
                    default=99.0,
                )
                if self.exploring and not self.bumper_hit and min_vp >= SWEEP_ON_PROGRESS_M:
                    self.get_logger().info(
                        f"Sweep-on-Progress: {min_vp:.2f} m from prior sweeps -> scanning 360° here!"
                    )
                    self.start_panoramic_sweep()
                else:
                    self.explore_wait_until = now + 0.6
                    self.nav_state = "AUTO_EXPLORING" if self.exploring else "IDLE"
            else:
                cmd = Twist()
                cmd.linear.x, cmd.linear.y = self.pullout_vel
                self.cmd_pub.publish(cmd)
            return

        # 3) Drive event-driven 8-stop zero-blur 360-deg panoramic sweep state machine
        if not self.sweep_active:
            return
        now = time.time()
        if self.sweep_phase == "SETTLE":
            self.cmd_pub.publish(Twist())
            if now >= self.sweep_settle_until and abs(self.rwz) < 0.08:
                # Require 1 brand-new stitched stationary Virtual-LiDAR frame before turning!
                self.sweep_capture_target = self.stitch_seq + 1
                self.sweep_capture_deadline = now + 2.5
                self.sweep_phase = "CAPTURE"
        elif self.sweep_phase == "CAPTURE":
            self.cmd_pub.publish(Twist())
            if self.stitch_seq >= self.sweep_capture_target or now >= self.sweep_capture_deadline:
                self.sweep_step_idx += 1
                if self.sweep_step_idx >= self.sweep_total_stops:
                    # On Sweep #1 (same spot as boot scan), glide 11 cm into open floor first so slam_toolbox
                    # sees travel >= 0.08 m, THEN fire COMMIT_PANO! On Sweeps #2+, robot already drove >0.7 m
                    # since prior panorama, so fire COMMIT_PANO directly with zero extra motion!
                    if len(self.scanned_viewpoints) == 0:
                        best_dir = "fwd" if self.phys_clear.get("fwd", 0.0) >= 0.75 else max(("fwd", "left", "right"), key=lambda k: self.phys_clear.get(k, 0.0))
                        if self.phys_clear.get(best_dir, 0.0) >= 0.65:
                            self.commit_origin_xy = (self.odom_x, self.odom_y)
                            self.commit_vel = (0.14, 0.0) if best_dir == "fwd" else ((0.0, 0.14) if best_dir == "left" else (0.0, -0.14))
                            self.commit_deadline = now + 1.5
                            self.sweep_phase = "COMMIT"
                            self.nav_state = "360_COMMIT"
                            self.get_logger().info(f"Sweep #1 complete -> safe 11 cm {best_dir} glide before COMMIT_PANO!")
                            return
                    self._pub_sweep_mode("COMMIT_PANO")
                    self.sweep_active = False
                    self.scanned_viewpoints.append((self.rx, self.ry))
                    self.explore_wait_until = now + 2.5
                    self.no_frontier_streak = 0
                    if not self.exploring:
                        self._pub_sweep_mode("STATIONARY")
                    self.nav_state = "AUTO_EXPLORING" if self.exploring else "SCAN_COMPLETE"
                    self.get_logger().info("1080-ray 360° panorama COMMIT_PANO sent directly to slam_toolbox!")
                    return
                step_rad = self.sweep_dir * (2.0 * math.pi) / float(self.sweep_total_stops)
                self.sweep_target_odom_yaw = wrap_angle(self.sweep_start_odom_yaw + self.sweep_step_idx * step_rad)
                self.sweep_phase = "TURN"
                self.sweep_turn_deadline = now + 3.2
                self.nav_state = f"360_SCAN_{self.sweep_step_idx + 1}/{self.sweep_total_stops}"
        elif self.sweep_phase == "COMMIT":
            moved = math.hypot(self.odom_x - self.commit_origin_xy[0], self.odom_y - self.commit_origin_xy[1])
            if moved >= 0.11 or now >= self.commit_deadline or self.bumper_hit:
                self.cmd_pub.publish(Twist())
                self._pub_sweep_mode("COMMIT_PANO")
                self.sweep_active = False
                self.scanned_viewpoints.append((self.rx, self.ry))
                self.explore_wait_until = now + 2.5
                self.no_frontier_streak = 0
                if not self.exploring:
                    self._pub_sweep_mode("STATIONARY")
                self.nav_state = "AUTO_EXPLORING" if self.exploring else "SCAN_COMPLETE"
                self.get_logger().info(f"1080-ray 360° panorama COMMIT_PANO sent (moved {moved*100:.1f} cm)!")
            else:
                cmd = Twist()
                cmd.linear.x, cmd.linear.y = self.commit_vel
                self.cmd_pub.publish(cmd)
        elif self.sweep_phase == "TURN":
            err = wrap_angle(self.sweep_target_odom_yaw - self.odom_yaw)
            if abs(err) < 0.07 or now > self.sweep_turn_deadline:
                self.cmd_pub.publish(Twist())
                self.sweep_phase = "SETTLE"
                self.sweep_settle_until = now + 0.22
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
            self.visited_trail = [(self.rx, self.ry)] if self.have_odom else []
            self.tried_frontiers = []
            self.frontier_fails = []
            self.stall_zones = []
            self.goal_abort_counts = {}
            self.goal_abort_poses = {}
            self.deferred_frontiers = []
            self.hub_retreat_count = 0
            self.goal_gain = 0.0
            self.exploring = False
            self.sweep_active = False
            self.pullout_active = False
            self.turn180_active = False
            self.last_escape_dir = None
            self.last_escape_xy = None
            self.slam_map = None
            self.mo_x = self.mo_y = self.mo_yaw = 0.0
            self._pub_sweep_mode("STATIONARY")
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
            self.pullout_active = False
            self.turn180_active = False
            self.last_escape_dir = None
            self.last_escape_xy = None
            self._pub_sweep_mode("STATIONARY")
            self.cancel_nav2("STOPPED")
        elif cmd == "scan360":
            self.exploring = False
            self.cancel_nav2("360_SCAN")
            self.start_panoramic_sweep()
        elif cmd == "explore":
            if self.exploring and (time.time() - self.explore_start_ts) < 5.0:
                return
            self.explore_start_ts = time.time()
            self.cancel_nav2("AUTO_EXPLORING")
            self.exploring = True
            self.scanned_viewpoints = []
            self.visited_trail = [(self.rx, self.ry)] if self.have_odom else []
            self.tried_frontiers = []
            self.frontier_fails = []
            self.stall_zones = []
            self.goal_abort_counts = {}
            self.goal_abort_poses = {}
            self.deferred_frontiers = []
            self.hub_retreat_count = 0
            self.goal_gain = 0.0
            self.no_frontier_streak = 0
            self.turn180_active = False
            self.last_escape_dir = None
            self.last_escape_xy = None
            self._pub_sweep_mode("PANO_ONLY")
            # Always start Auto-Explore with a full 1080-ray 360° panoramic sweep so all 4 walls
            # & doorways around Ramu are mapped before Nav2 picks its first frontier!
            self.start_panoramic_sweep()
        elif cmd == "goal":
            self.exploring = False
            self.sweep_active = False
            self._pub_sweep_mode("STATIONARY")
            self.send_nav2_goal(float(d.get("x", 0.0)), float(d.get("y", 0.0)))

    def find_next_frontier(self):
        """BFS-Reachable Clustered Information-Gain (NBV) frontier selector using despeckled walls."""
        if self.slam_map is None:
            return None
        info = self.slam_map.info
        w, h, res = info.width, info.height, info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        grid = np.asarray(self.slam_map.data, dtype=np.int16).reshape((h, w))

        free_u8 = cv2.morphologyEx(((grid >= 0) & (grid < 25)).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), dtype=np.uint8))
        unk = (grid == -1)
        # Use despeckled + ghost-stripped walls + Pillar-1 carved driven trail so NO doorway seals behind Ramu!
        clean_occ, _ = regularize_walls(grid)
        clean_occ = strip_interior_ghosts(clean_occ, unk, max_area=30)
        self._carve_visited_trail(clean_occ, free_u8, ox, oy, res, h, w)
        free = (free_u8 > 0)

        # Inflate walls by 4 cells (20 cm radius) for reachability BFS so 70-80 cm doorways stay connected!
        # Keep FRONTIER_SAFE_K = 13 (30 cm) for actual sweep-stop wall clearance.
        k_pass = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        passable = (free & (cv2.dilate(clean_occ, k_pass) == 0)).astype(np.uint8)

        rgx = max(0, min(w - 1, int(math.floor((self.rx - ox) / res))))
        rgy = max(0, min(h - 1, int(math.floor((self.ry - oy) / res))))
        num_p, reach_lbls, p_stats, _ = cv2.connectedComponentsWithStats(passable, connectivity=8)
        big_passable = np.zeros_like(passable)
        for cid in range(1, num_p):
            if int(p_stats[cid, cv2.CC_STAT_AREA]) >= 80:
                big_passable[reach_lbls == cid] = 1
        robot_comp = int(reach_lbls[rgy, rgx])
        if robot_comp == 0 or int(p_stats[robot_comp, cv2.CC_STAT_AREA]) < 80:
            cand_mask = big_passable if int(np.count_nonzero(big_passable)) > 0 else passable
            ys, xs = np.where(cand_mask > 0)
            if len(xs) > 0:
                dists_sq = (xs - rgx) ** 2 + (ys - rgy) ** 2
                idx = int(np.argmin(dists_sq))
                if dists_sq[idx] <= 24 ** 2:
                    robot_comp = int(reach_lbls[int(ys[idx]), int(xs[idx])])
        primary_reach = (reach_lbls == robot_comp) if robot_comp > 0 else (passable > 0)
        all_reach = (big_passable > 0) if int(np.count_nonzero(big_passable)) > 0 else (passable > 0)

        # Require 30 cm clearance (6 cells) at sweep stops.
        k_safe = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (FRONTIER_SAFE_K, FRONTIER_SAFE_K))
        unsafe = cv2.dilate(clean_occ, k_safe)
        k3 = np.ones((3, 3), np.uint8)
        unk_edge = (cv2.dilate(unk.astype(np.uint8), k3) > 0) & (unsafe == 0)

        # Information gain: unknown cells within ~1 m of each frontier point.
        gain_map = cv2.boxFilter(unk.astype(np.float32), -1, (2 * GAIN_RADIUS_CELLS + 1, 2 * GAIN_RADIUS_CELLS + 1),
                                 normalize=False, borderType=cv2.BORDER_CONSTANT)

        now_ts = time.time()
        self.deferred_frontiers = [(x, y, t) for (x, y, t) in self.deferred_frontiers if t > now_ts]
        self.stall_zones = [(x, y, t) for (x, y, t) in self.stall_zones if t > now_ts]
        vlm_best_deg = None
        vlm_open_degs = []
        vlm_avoid_degs = []
        vlm_reason = ""
        try:
            if os.path.exists("/tmp/ramu_vlm_advice.json"):
                with open("/tmp/ramu_vlm_advice.json", "r") as f:
                    adv = json.load(f)
                if (now_ts - float(adv.get("ts", 0.0))) < 120.0:
                    vlm_best_deg = adv.get("best_yaw_deg")
                    vlm_open_degs = adv.get("open_yaws_deg") or []
                    vlm_avoid_degs = adv.get("avoid_yaws_deg") or []
                    vlm_reason = adv.get("reason", "")
        except Exception:
            pass

        # Pillar 2: Search primary island first, then cross-island fallback so NO open corridor is ever dropped!
        for reach_tag, reach_mask in (("primary", primary_reach), ("cross_island", all_reach)):
            frontier = (reach_mask & unk_edge).astype(np.uint8)
            num_lbls, labels, stats, centroids = cv2.connectedComponentsWithStats(frontier, connectivity=8)
            for allow_deferred in (False, True):
                if allow_deferred:
                    if not self.deferred_frontiers:
                        break
                    self.get_logger().info("Re-opening deferred high-gain frontiers!")
                    self.deferred_frontiers = []
                best_pt = None
                best_score = -1e9
                best_gain = 0.0
                for lbl in range(1, num_lbls):
                    area = int(stats[lbl, cv2.CC_STAT_AREA])
                    if area < 3:
                        continue
                    cx_g, cy_g = centroids[lbl]
                    wx = ox + (cx_g + 0.5) * res
                    wy = oy + (cy_g + 0.5) * res
                    if abs(wx) > FRONTIER_MAX_ABS_M or abs(wy) > FRONTIER_MAX_ABS_M:
                        continue
                    d = math.hypot(wx - self.rx, wy - self.ry)
                    if d < 0.45:
                        continue
                    if any(math.hypot(wx - tx, wy - ty) < 0.85 for tx, ty in self.tried_frontiers):
                        continue
                    if not allow_deferred and any(math.hypot(wx - dx, wy - dy) < 0.85 for dx, dy, _ in self.deferred_frontiers):
                        continue
                    ys, xs = np.where(labels == lbl)
                    dists = (xs - cx_g) ** 2 + (ys - cy_g) ** 2
                    idx = int(np.argmin(dists))
                    wx = ox + (float(xs[idx]) + 0.5) * res
                    wy = oy + (float(ys[idx]) + 0.5) * res
                    gain = float(gain_map[int(ys[idx]), int(xs[idx])])
                    if gain < FRONTIER_MIN_GAIN:
                        continue
                    # Doorways (>=450 gain) stay active down to 1.10 m from prior sweeps; small pockets skip within 1.65 m
                    vp_skip_m = 1.10 if gain >= 450.0 else 1.65
                    if any(math.hypot(wx - vx, wy - vy) < vp_skip_m for vx, vy in self.scanned_viewpoints):
                        continue
                    # Doorway-First scoring: big unseen room openings massively outrank nearby clutter shadows!
                    score = ((gain / 300.0) ** 1.6) * min(area, 40) / (d + 1.5)
                    if any(math.hypot(wx - sx, wy - sy) < 0.65 for sx, sy, _ in self.stall_zones):
                        score *= 0.25
                    if vlm_best_deg is not None or vlm_open_degs or vlm_avoid_degs:
                        fdeg = math.degrees(math.atan2(wy - self.ry, wx - self.rx)) % 360.0
                        if vlm_best_deg is not None:
                            diff_b = min(abs(fdeg - vlm_best_deg), 360.0 - abs(fdeg - vlm_best_deg))
                            if diff_b <= 35.0:
                                score *= 3.2
                        elif any(min(abs(fdeg - od), 360.0 - abs(fdeg - od)) <= 35.0 for od in vlm_open_degs):
                            score *= 2.6
                        for ad in vlm_avoid_degs:
                            diff_a = min(abs(fdeg - ad), 360.0 - abs(fdeg - ad))
                            if diff_a <= 25.0:
                                score *= 0.15
                                break
                    if score > best_score:
                        best_score = score
                        best_pt = (wx, wy)
                        best_gain = gain
                if best_pt is not None:
                    self.goal_gain = best_gain
                    tag = f" [VLM: {vlm_reason}]" if vlm_reason else ""
                    island_tag = " [CROSS-ISLAND]" if reach_tag == "cross_island" else ""
                    self.get_logger().info(
                        f"Picked doorway-first frontier{island_tag} -> ({best_pt[0]:.2f}, {best_pt[1]:.2f}) "
                        f"gain={best_gain:.0f} unk cells score={best_score:.1f}{tag}"
                    )
                    return best_pt

        # No real unmapped frontier left (>= 40 unknown cells) -> finish cleanly (ZERO already-mapped room ping-pong!)
        return None

    def _record_failed_goal(self, gx: float, gy: float):
        if self.goal_gain >= 350.0 and not any(math.hypot(gx - fx, gy - fy) < 1.0 for fx, fy in self.frontier_fails):
            self.frontier_fails.append((gx, gy))
            self.get_logger().info(
                f"High-gain doorway ({gx:.2f}, {gy:.2f}, gain={self.goal_gain:.0f}) -> 1 retry allowed before blacklist!"
            )
        else:
            self.tried_frontiers.append((gx, gy))

    def explore_tick(self):
        if not self.exploring or not self.have_odom or self.sweep_active or self.pullout_active or self.turn180_active:
            return
        if time.time() < self.explore_wait_until:
            return
        if self.active_goal_handle is not None:
            now = time.time()
            if math.hypot(self.rx - self.goal_prog_xy[0], self.ry - self.goal_prog_xy[1]) >= 0.25:
                self.goal_prog_xy = (self.rx, self.ry)
                self.goal_prog_ts = now
            stall_s = now - self.goal_prog_ts
            total_s = now - self.goal_start_ts
            if stall_s >= 25.0 or total_s >= 140.0:
                g = self.goal_xy
                tag = f"STALL_{stall_s:.0f}S" if stall_s >= 25.0 else f"TIMEOUT_{total_s:.0f}S"
                self.get_logger().warn(f"Goal watchdog {tag} on {g} -> cancelling & moving on!")
                self.cancel_nav2("GOAL_STALLED")
                if g is not None:
                    gkey = (round(g[0] * 2.0), round(g[1] * 2.0))
                    prev_poses = self.goal_abort_poses.get(gkey, [])
                    is_distinct_spot = all(math.hypot(self.rx - px, self.ry - py) >= 0.90 for px, py in prev_poses)
                    if is_distinct_spot or self.goal_gain < 300.0:
                        prev_poses.append((self.rx, self.ry))
                        self.goal_abort_poses[gkey] = prev_poses
                        cnt = self.goal_abort_counts.get(gkey, 0) + 1
                        self.goal_abort_counts[gkey] = cnt
                    else:
                        cnt = self.goal_abort_counts.get(gkey, 1)
                    max_aborts = 4 if self.goal_gain >= 300.0 else 2
                    if self.goal_gain >= 300.0 and cnt < max_aborts:
                        if not any(math.hypot(g[0] - dx, g[1] - dy) < 0.85 for dx, dy, _ in self.deferred_frontiers):
                            self.deferred_frontiers.append((g[0], g[1], time.time() + 60.0))
                            self.get_logger().info(
                                f"High-gain doorway ({g[0]:.2f}, {g[1]:.2f}, gain={self.goal_gain:.0f}) stalled ({cnt}/{max_aborts}) -> deferred 60s!"
                            )
                    else:
                        self.tried_frontiers.append(g)
                min_vp = min(
                    (math.hypot(self.rx - vx, self.ry - vy) for vx, vy in self.scanned_viewpoints),
                    default=99.0,
                )
                if not self.bumper_hit and min_vp >= SWEEP_ON_PROGRESS_M:
                    self.start_panoramic_sweep()
                else:
                    self.explore_wait_until = now + 0.8
            return
        pt = self.find_next_frontier()
        if pt is None:
            self.no_frontier_streak += 1
            if self.no_frontier_streak < 3:
                return
            self.exploring = False
            self._pub_sweep_mode("STATIONARY")
            self.save_map_files()
            self.get_logger().info("Panoramic Auto-Explore COMPLETE! Continuous wall map saved -> returning home!")
            self.send_nav2_goal(0.0, 0.0)
            self.nav_state = "EXPLORE_DONE"
            return
        self.no_frontier_streak = 0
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
        self.goal_start_ts = 0.0
        self.goal_prog_xy = (0.0, 0.0)
        self.goal_prog_ts = 0.0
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
        now = time.time()
        self.goal_start_ts = now
        self.goal_prog_xy = (self.rx, self.ry)
        self.goal_prog_ts = now
        self.nav_state = "NAV2_PLANNING"
        self.get_logger().info(f"Sending Rear-Safe Nav2 MPPI goal -> ({gx:.2f}, {gy:.2f})")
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
            cur_goal = self.goal_xy
            status = fut.result().status
            if status == 4:
                self.nav_state = "GOAL_REACHED"
                if cur_goal is not None:
                    self.tried_frontiers.append(cur_goal)
                self.last_escape_dir = None
                self.last_escape_xy = None
                if self.exploring:
                    self.active_goal_handle = None
                    min_vp = min(
                        (math.hypot(self.rx - vx, self.ry - vy) for vx, vy in self.scanned_viewpoints),
                        default=99.0,
                    )
                    if min_vp >= 0.85:
                        self.start_panoramic_sweep()
                    else:
                        self.explore_wait_until = time.time() + 0.5
                        self.nav_state = "AUTO_EXPLORING"
                    return
            elif status == 5:
                self.nav_state = "STOPPED"
            else:
                self.nav_state = "NAV2_ABORTED"
                dist_to_goal = math.hypot(self.rx - cur_goal[0], self.ry - cur_goal[1]) if cur_goal is not None else 0.0
                # Only blacklist a frontier if Nav2 failed actually NEAR it (<1.35 m) so distant rooms
                # like the kitchen are NEVER blacklisted when boxed in a bedroom corner!
                if cur_goal is not None and dist_to_goal < 1.35:
                    self._record_failed_goal(cur_goal[0], cur_goal[1])
                if cur_goal is not None:
                    gkey = (round(cur_goal[0] * 2.0), round(cur_goal[1] * 2.0))
                    prev_poses = self.goal_abort_poses.get(gkey, [])
                    is_distinct_spot = all(math.hypot(self.rx - px, self.ry - py) >= 0.90 for px, py in prev_poses)
                    if is_distinct_spot or self.goal_gain < 300.0:
                        prev_poses.append((self.rx, self.ry))
                        self.goal_abort_poses[gkey] = prev_poses
                        cnt = self.goal_abort_counts.get(gkey, 0) + 1
                        self.goal_abort_counts[gkey] = cnt
                    else:
                        # Same tight pocket -> defer instead of permanently killing a real room doorway!
                        cnt = self.goal_abort_counts.get(gkey, 1)
                        if not any(math.hypot(cur_goal[0] - dx, cur_goal[1] - dy) < 0.85 for dx, dy, _ in self.deferred_frontiers):
                            self.deferred_frontiers.append((cur_goal[0], cur_goal[1], time.time() + 60.0))
                            self.get_logger().info(
                                f"Doorway ({cur_goal[0]:.2f}, {cur_goal[1]:.2f}, gain={self.goal_gain:.0f}) aborted from same spot -> deferred 60s!"
                            )
                    if dist_to_goal >= 1.80:
                        if cnt == 2:
                            self.deferred_frontiers.append((cur_goal[0], cur_goal[1], time.time() + 75.0))
                            self.get_logger().info(
                                f"Remote frontier ({cur_goal[0]:.2f}, {cur_goal[1]:.2f}) aborted 2x from pocket -> deferred 75s!"
                            )
                        max_aborts = 5 if self.goal_gain >= 300.0 else 3
                        if is_distinct_spot and cnt >= max_aborts:
                            self.tried_frontiers.append(cur_goal)
                            self.get_logger().info(
                                f"Frontier ({cur_goal[0]:.2f}, {cur_goal[1]:.2f}) aborted {cnt}x (distinct spots) -> blacklisted!"
                            )
                    else:
                        max_aborts = 4 if self.goal_gain >= 300.0 else 2
                        if (is_distinct_spot or self.goal_gain < 300.0) and cnt >= max_aborts:
                            self.tried_frontiers.append(cur_goal)
                            self.get_logger().info(
                                f"Frontier ({cur_goal[0]:.2f}, {cur_goal[1]:.2f}) aborted {cnt}x -> blacklisted!"
                            )
                now = time.time()
                if (
                    self.exploring
                    and not self.bumper_hit
                    and len(self.deferred_frontiers) >= 1
                    and self.hub_retreat_count < 5
                    and self.nav_state != "HUB_RETREAT"
                ):
                    fx, fy, _ = self.deferred_frontiers[-1]
                    hub_cands = [
                        (hx, hy) for (hx, hy) in self.scanned_viewpoints
                        if math.hypot(self.rx - hx, self.ry - hy) >= 1.25
                    ]
                    hub_pt = min(hub_cands, key=lambda h: math.hypot(h[0] - fx, h[1] - fy)) if hub_cands else None
                    if hub_pt is not None:
                        self.hub_retreat_count += 1
                        self.active_goal_handle = None
                        self.get_logger().info(
                            f"Dead-end pocket blocked frontier ({fx:.2f},{fy:.2f}) -> Topological Hub-Backtrack to junction ({hub_pt[0]:.2f}, {hub_pt[1]:.2f})!"
                        )
                        self.send_nav2_goal(hub_pt[0], hub_pt[1])
                        self.nav_state = "HUB_RETREAT"
                        return
                same_pocket = (
                    self.last_escape_xy is not None
                    and math.hypot(self.rx - self.last_escape_xy[0], self.ry - self.last_escape_xy[1]) < 0.65
                )
                # Break left<->right oscillation in tight pockets with a 180° turn to face open doorway!
                if (
                    self.exploring
                    and not self.bumper_hit
                    and same_pocket
                    and self.last_escape_dir in ("left", "right")
                    and (now - self.last_pullout_ts) >= 5.0
                ):
                    self.active_goal_handle = None
                    self.turn180_active = True
                    self.turn180_target_yaw = wrap_angle(self.odom_yaw + math.pi)
                    self.turn180_deadline = now + 6.5
                    self.last_pullout_ts = now
                    self.last_escape_dir = "turn180"
                    self.last_escape_xy = (self.rx, self.ry)
                    self.nav_state = "ESCAPE_TURN180"
                    self.get_logger().info("Nav2 aborted in same pocket -> 180° turn to face open doorway!")
                    return
                # 3-way sensor-guarded holonomic escape: exclude opposite lateral dir if still in same pocket
                cand_dirs = ["fwd", "left", "right"]
                if same_pocket and self.last_escape_dir == "right":
                    cand_dirs.remove("left")
                elif same_pocket and self.last_escape_dir == "left":
                    cand_dirs.remove("right")
                best_dir = max(cand_dirs, key=lambda k: self.phys_clear.get(k, 0.0))
                best_clr = self.phys_clear.get(best_dir, 0.0)
                if (
                    self.exploring
                    and not self.bumper_hit
                    and best_clr >= 0.65
                    and (now - self.last_pullout_ts) >= 6.0
                ):
                    self.active_goal_handle = None
                    self.pullout_active = True
                    self.pullout_dir = best_dir
                    self.pullout_vel = (0.15, 0.0) if best_dir == "fwd" else ((0.0, 0.15) if best_dir == "left" else (0.0, -0.15))
                    self.pullout_origin_xy = (self.odom_x, self.odom_y)
                    self.pullout_deadline = now + 2.6
                    self.last_pullout_ts = now
                    self.last_escape_dir = best_dir
                    self.last_escape_xy = (self.rx, self.ry)
                    self.nav_state = f"ESCAPE_{best_dir.upper()}"
                    self.get_logger().info(
                        f"Nav2 aborted in pocket -> sensor-guarded 32 cm {best_dir} holonomic escape ({best_clr:.2f}m clear)!"
                    )
                    return
                # If no escape ran but we drove >=1.25 m into a new area, still sweep 360° here!
                min_vp = min(
                    (math.hypot(self.rx - vx, self.ry - vy) for vx, vy in self.scanned_viewpoints),
                    default=99.0,
                )
                if self.exploring and not self.bumper_hit and min_vp >= SWEEP_ON_PROGRESS_M:
                    self.active_goal_handle = None
                    self.get_logger().info(
                        f"Sweep-on-Progress (direct): {min_vp:.2f} m from prior sweeps -> scanning 360° here!"
                    )
                    self.start_panoramic_sweep()
                    return
        except Exception:
            self.nav_state = "IDLE"
        self.active_goal_handle = None

    def save_map_files(self):
        if self.slam_map is None:
            return
        info = self.slam_map.info
        w, h, res = info.width, info.height, info.resolution
        grid = np.asarray(self.slam_map.data, dtype=np.int16).reshape((h, w))

        # Save raw slam_toolbox map for traceability
        pgm_raw = np.full((h, w), 205, dtype=np.uint8)
        pgm_raw[(grid >= 0) & (grid < 25)] = 254
        pgm_raw[grid >= 65] = 0
        cv2.imwrite(os.path.join(MAP_DIR, "home_map_raw.pgm"), np.flipud(pgm_raw))

        # Save continuous Manhattan regularized architectural wall map as home_map.pgm
        _, cont_occ = regularize_walls(grid)
        cont_occ = strip_interior_ghosts(cont_occ, (grid == -1), max_area=30)
        pgm = np.full((h, w), 205, dtype=np.uint8)
        pgm[(grid >= 0) & (grid < 25)] = 254
        pgm[cont_occ > 0] = 0
        cv2.imwrite(os.path.join(MAP_DIR, "home_map.pgm"), np.flipud(pgm))
        with open(os.path.join(MAP_DIR, "home_map.yaml"), "w") as f:
            f.write(
                f"image: home_map.pgm\nmode: trinary\nresolution: {res}\n"
                f"origin: [{info.origin.position.x}, {info.origin.position.y}, 0.0]\n"
                f"negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
            )
        self.get_logger().info(f"Saved continuous-wall map ({w}x{h}) to ~/ramu_ws/maps/home_map.pgm!")

    def render_live_map(self):
        # 480x480 crisp LiDAR-style map covering [-5..+5 m] in X & Y
        out_res = (2.0 * VIEW_HALF_M) / float(VIEW_CELLS)  # 0.05 m/cell exact 1:1 match to slam_toolbox!
        canvas = np.full((VIEW_CELLS, VIEW_CELLS, 3), (38, 25, 18), dtype=np.uint8)  # Deep slate unknown

        if self.slam_map is not None and self.slam_map.info.width >= 3 and self.slam_map.info.height >= 3:
            info = self.slam_map.info
            mw, mh, mres = info.width, info.height, info.resolution
            ox, oy = info.origin.position.x, info.origin.position.y
            grid = np.asarray(self.slam_map.data, dtype=np.int16).reshape((mh, mw))

            # Architectural continuous Manhattan walls + subtle 25 cm safety halo + solid moire-free floor
            _, cont_occ = regularize_walls(grid)
            cont_occ = strip_interior_ghosts(cont_occ, (grid == -1), max_area=30)
            raw_free = ((grid >= 0) & (grid < 25)).astype(np.uint8)
            solid_free = cv2.morphologyEx(raw_free, cv2.MORPH_CLOSE, np.ones((3, 3), dtype=np.uint8))
            halo = cv2.dilate(cont_occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))

            xs = np.linspace(-VIEW_HALF_M + out_res * 0.5, VIEW_HALF_M - out_res * 0.5, VIEW_CELLS)
            ys = np.linspace(-VIEW_HALF_M + out_res * 0.5, VIEW_HALF_M - out_res * 0.5, VIEW_CELLS)
            ix = np.floor((xs - ox) / mres).astype(np.int32)
            iy = np.floor((ys - oy) / mres).astype(np.int32)
            vx = (ix >= 0) & (ix < mw)
            vy = (iy >= 0) & (iy < mh)
            gx, gy = np.meshgrid(np.clip(ix, 0, mw - 1), np.clip(iy, 0, mh - 1))
            valid = np.outer(vy, vx)

            sampled_free = solid_free[gy, gx]
            sampled_occ = cont_occ[gy, gx]
            sampled_halo = halo[gy, gx]
            free_mask = valid & (sampled_free > 0)
            canvas[free_mask] = (248, 244, 238)                                  # Bright solid white floor
            canvas[free_mask & (sampled_halo > 0)] = (232, 224, 246)             # Subtle safety buffer tint
            canvas[valid & (sampled_occ > 0)] = (45, 55, 245)                    # Continuous razor-sharp red walls!

        canvas = np.flipud(canvas)
        vis = cv2.resize(canvas, (480, 480), interpolation=cv2.INTER_NEAREST)

        # Subtle 1m engineering grid across -5..+5 m
        for m in range(-int(VIEW_HALF_M) + 1, int(VIEW_HALF_M)):
            px = int((m + VIEW_HALF_M) / (2.0 * VIEW_HALF_M) * 480)
            cv2.line(vis, (px, 0), (px, 480), (48, 60, 78), 1)
            cv2.line(vis, (0, px), (480, px), (48, 60, 78), 1)

        def w2px(wx, wy):
            return (
                int((wx + VIEW_HALF_M) / (2.0 * VIEW_HALF_M) * 480),
                int((VIEW_HALF_M - wy) / (2.0 * VIEW_HALF_M) * 480),
            )

        # Draw live glowing cyan Virtual-LiDAR scan hits (subsampled every 4th of 1080 rays for crisp readability)
        if self.latest_wall_scan is not None and self.have_odom:
            sc = self.latest_wall_scan
            ang = sc.angle_min
            for i, r in enumerate(sc.ranges):
                if i % 4 == 0 and math.isfinite(r) and sc.range_min <= r <= sc.range_max:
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

        # Draw Ramu's EXACT 8-point 54x48 cm rotated polygon footprint + bold amber rear tail guard!
        if self.have_odom:
            ca, sa = math.cos(self.ryaw), math.sin(self.ryaw)
            poly_px = []
            for lx, ly in ROBOT_FOOTPRINT_PTS:
                wx = self.rx + lx * ca - ly * sa
                wy = self.ry + lx * sa + ly * ca
                poly_px.append(w2px(wx, wy))
            pts_np = np.array(poly_px, dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(vis, [pts_np], True, (16, 185, 129), 2, cv2.LINE_AA)
            # Highlight exact rear bumper/charge-pad tail edge (vertices 3 -> 4) in bright amber!
            cv2.line(vis, poly_px[3], poly_px[4], (0, 165, 255), 3, cv2.LINE_AA)
            ru, rv = w2px(self.rx, self.ry)
            hu, hv = w2px(self.rx + 0.34 * ca, self.ry + 0.34 * sa)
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
