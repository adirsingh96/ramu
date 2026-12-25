#!/usr/bin/env python3
"""
Ramu Stage-1 — Fused 2D Semantic Map Publisher + Official ROS 2 Nav2 Action Bridge
===================================================================================
- Publishes:
    /map            (nav_msgs/OccupancyGrid — 5 cm resolution, 12m x 12m fused map for Nav2)
    TF: map -> odom
    /ramu/map_meta  (std_msgs/String — Nav2 state, goal, dock, semantic tags)
    /tmp/ramu_live_map.png (live 480x480 Command Center map with Nav2 /plan & AI tags!)
- Delegates ALL path planning, obstacle avoidance, and recovery to OFFICIAL ROS 2 Nav2:
    ActionClient: /navigate_to_pose (nav2_msgs/action/NavigateToPose -> MPPI Omni Controller!)
"""

import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

RES = 0.05
GRID_W = 240         # 12.0 m (-6.0 .. +6.0 m)
GRID_H = 240
ORIGIN_X = -6.0
ORIGIN_Y = -6.0
ROBOT_RADIUS_M = 0.25
MAP_DIR = os.path.expanduser("~/ramu_ws/maps")
LIVE_PNG = "/tmp/ramu_live_map.png"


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


def bresenham(x0, y0, x1, y1):
    pts = []
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        pts.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return pts


class RamuNav2Bridge(Node):
    def __init__(self):
        super().__init__("ramu_mapper_nav")
        os.makedirs(MAP_DIR, exist_ok=True)

        self.log_odds = np.zeros((GRID_H, GRID_W), dtype=np.float32)
        self.rx = self.ry = self.ryaw = self.rwz = 0.0
        self.have_odom = False
        self.dock_world = None
        self.semantic_tags = []

        # Official Nav2 ActionClient + live /plan display + Frontier Auto-Explorer
        self.nav2_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.active_goal_handle = None
        self.nav_state = "NAV2_READY"
        self.goal_xy = None
        self.nav2_plan_pts = []
        self.exploring = False
        self.explore_spin_until = 0.0
        self.tried_frontiers = []
        self.last_explore_tick = 0.0

        # Publishers
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", 10)
        self.meta_pub = self.create_publisher(String, "/ramu/map_meta", 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.tf_br = TransformBroadcaster(self)

        # Subscriptions
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(LaserScan, "/sensors/scan", self.on_scan, 10)
        self.create_subscription(LaserScan, "/camera/scan", self.on_cam_scan, 10)
        self.create_subscription(Bool, "/sensors/bumper", self.on_bumper, 10)
        self.create_subscription(PoseStamped, "/dock/aruco_pose", self.on_aruco, 10)
        self.create_subscription(String, "/ramu/ai_detections", self.on_ai_dets, 5)
        self.create_subscription(String, "/ramu/nav_cmd", self.on_nav_cmd, 10)
        self.create_subscription(Path, "/plan", self.on_nav2_plan, 5)

        self.create_timer(0.05, self.publish_tf)     # 20 Hz map -> odom TF + explore spin
        self.create_timer(0.45, self.publish_map)    # ~2.2 Hz /map + live Command Center PNG
        self.create_timer(1.50, self.explore_tick)   # Frontier Auto-Explorer feeding official Nav2 MPPI!
        self.get_logger().info("Ramu Semantic Mapper + Official Nav2 (MPPI Omni) + Auto-Explorer READY!")

    def world_to_grid(self, x, y):
        return int(math.floor((x - ORIGIN_X) / RES)), int(math.floor((y - ORIGIN_Y) / RES))

    def in_bounds(self, gx, gy):
        return 0 <= gx < GRID_W and 0 <= gy < GRID_H

    def publish_tf(self):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = "map"
        tf.child_frame_id = "odom"
        tf.transform.rotation.w = 1.0
        self.tf_br.sendTransform(tf)
        # Initial 360-deg opening scan when Auto-Explore starts
        if self.exploring and time.time() < self.explore_spin_until:
            cmd = Twist()
            cmd.angular.z = 0.70
            self.cmd_pub.publish(cmd)

    def on_odom(self, msg: Odometry):
        self.rx = msg.pose.pose.position.x
        self.ry = msg.pose.pose.position.y
        self.ryaw = yaw_from_quat(msg.pose.pose.orientation)
        self.rwz = msg.twist.twist.angular.z
        self.have_odom = True
        gx, gy = self.world_to_grid(self.rx, self.ry)
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                if dx * dx + dy * dy <= 16 and self.in_bounds(gx + dx, gy + dy):
                    self.log_odds[gy + dy, gx + dx] = max(-4.0, self.log_odds[gy + dy, gx + dx] - 0.50)

    def on_bumper(self, msg: Bool):
        if msg.data and self.have_odom:
            for da in (-0.22, 0.0, 0.22):
                ox = self.rx + 0.27 * math.cos(self.ryaw + da)
                oy = self.ry + 0.27 * math.sin(self.ryaw + da)
                gx, gy = self.world_to_grid(ox, oy)
                if self.in_bounds(gx, gy):
                    self.log_odds[gy, gx] = min(6.0, self.log_odds[gy, gx] + 3.0)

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
            if not lbl or dist_m is None or not box or not (0.28 <= dist_m <= 3.0):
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
            if t.get("miss", 0) < 5 and age < 180.0:
                kept.append(t)
        self.semantic_tags = kept[-20:]

    def on_scan(self, msg: LaserScan):
        if not self.have_odom:
            return
        gx0, gy0 = self.world_to_grid(self.rx, self.ry)
        if not self.in_bounds(gx0, gy0):
            return
        ang = msg.angle_min
        for r in msg.ranges:
            hit = math.isfinite(r) and (msg.range_min < r < msg.range_max - 0.15)
            ray_len = r if hit else 1.50
            if math.isfinite(r) or abs(abs(math.degrees(ang)) - 60.0) > 5.0:
                wx = self.rx + ray_len * math.cos(self.ryaw + ang)
                wy = self.ry + ray_len * math.sin(self.ryaw + ang)
                gx1, gy1 = self.world_to_grid(wx, wy)
                pts = bresenham(gx0, gy0, gx1, gy1)
                for px, py in pts[:(len(pts) - 1 if hit else len(pts))]:
                    if self.in_bounds(px, py):
                        self.log_odds[py, px] = max(-4.0, self.log_odds[py, px] - 0.18)
                if hit and self.in_bounds(gx1, gy1):
                    self.log_odds[gy1, gx1] = min(6.0, self.log_odds[gy1, gx1] + 0.85)
            ang += msg.angle_increment

    def on_cam_scan(self, msg: LaserScan):
        if not self.have_odom or abs(self.rwz) > 0.30:
            return
        gx0, gy0 = self.world_to_grid(self.rx, self.ry)
        if not self.in_bounds(gx0, gy0):
            return
        ang = msg.angle_min
        for r in msg.ranges:
            hit = math.isfinite(r) and (msg.range_min < r < msg.range_max - 0.10)
            ray_len = r if hit else 1.80
            wx = self.rx + ray_len * math.cos(self.ryaw + ang)
            wy = self.ry + ray_len * math.sin(self.ryaw + ang)
            gx1, gy1 = self.world_to_grid(wx, wy)
            pts = bresenham(gx0, gy0, gx1, gy1)
            for px, py in pts[:(len(pts) - 1 if hit else len(pts))]:
                if self.in_bounds(px, py):
                    self.log_odds[py, px] = max(-3.0, self.log_odds[py, px] - 0.12)
            if hit and self.in_bounds(gx1, gy1):
                self.log_odds[gy1, gx1] = min(3.0, self.log_odds[gy1, gx1] + 0.20)
            ang += msg.angle_increment

    def on_nav2_plan(self, msg: Path):
        self.nav2_plan_pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_nav_cmd(self, msg: String):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        cmd = d.get("cmd", "")
        if cmd == "clear":
            self.log_odds.fill(0.0)
            self.dock_world = None
            self.semantic_tags = []
            self.cancel_nav2("CLEARED")
        elif cmd == "save":
            self.save_map_files()
        elif cmd == "stop":
            self.exploring = False
            self.cancel_nav2("STOPPED")
        elif cmd == "explore":
            self.cancel_nav2("EXPLORING_SPIN")
            self.exploring = True
            self.tried_frontiers = []
            self.explore_spin_until = time.time() + 4.5  # gentle opening scan first
            self.get_logger().info("Auto-Explore started: 360-deg scan -> Frontier Nav2 MPPI sweep!")
        elif cmd == "goal":
            self.exploring = False
            self.send_nav2_goal(float(d.get("x", 0.0)), float(d.get("y", 0.0)))

    def find_next_frontier(self):
        """Find nearest safe unexplored frontier (free cell bordering unknown, >=35 cm clear of obstacles)."""
        free = (self.log_odds < -0.3).astype(np.uint8)
        unk = (np.abs(self.log_odds) < 0.05).astype(np.uint8)
        clean_occ = self.build_clean_obstacles()
        # Inflate obstacles by 7 cells (35 cm) so frontier goals are strictly in safe open space
        k_occ = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
        unsafe = cv2.dilate(clean_occ, k_occ)
        k3 = np.ones((3, 3), np.uint8)
        frontier = (free > 0) & (cv2.dilate(unk, k3) > 0) & (unsafe == 0)
        ys, xs = np.where(frontier)
        if len(xs) == 0:
            return None

        best_pt = None
        best_dist = 1e9
        # Sample every 3rd frontier cell for ultra-fast lookup
        for gx, gy in zip(xs[::3], ys[::3]):
            wx = ORIGIN_X + (gx + 0.5) * RES
            wy = ORIGIN_Y + (gy + 0.5) * RES
            # Keep inside the 7.4m x 7.4m active map box
            if abs(wx) > 3.6 or abs(wy) > 3.6:
                continue
            d = math.hypot(wx - self.rx, wy - self.ry)
            if d < 0.55:
                continue
            if any(math.hypot(wx - tx, wy - ty) < 0.70 for tx, ty in self.tried_frontiers):
                continue
            if d < best_dist:
                best_dist = d
                best_pt = (wx, wy)
        return best_pt

    def explore_tick(self):
        if not self.exploring or not self.have_odom:
            return
        if time.time() < self.explore_spin_until:
            return
        if self.active_goal_handle is not None:
            return  # Nav2 MPPI is actively driving to current frontier!
        pt = self.find_next_frontier()
        if pt is None:
            self.exploring = False
            self.save_map_files()
            self.get_logger().info("Auto-Explore COMPLETE! Map saved -> returning to (0, 0)!")
            self.send_nav2_goal(0.0, 0.0)
            self.nav_state = "EXPLORE_RETURNING"
            return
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
            self.get_logger().warn("Nav2 NavigateToPose server not ready yet!")
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        # Face direction of travel at goal
        ang = math.atan2(gy - self.ry, gx - self.rx)
        goal.pose.pose.orientation.z = math.sin(0.5 * ang)
        goal.pose.pose.orientation.w = math.cos(0.5 * ang)

        self.goal_xy = (gx, gy)
        self.nav_state = "NAV2_PLANNING"
        self.get_logger().info(f"Sending official Nav2 MPPI goal -> ({gx:.2f}, {gy:.2f})")
        fut = self.nav2_client.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, fut):
        gh = fut.result()
        if not gh or not gh.accepted:
            self.nav_state = "NAV2_REJECTED"
            return
        self.active_goal_handle = gh
        self.nav_state = "NAV2_MPPI_ACTIVE"
        res_fut = gh.get_result_async()
        res_fut.add_done_callback(self._on_goal_result)

    def _on_goal_result(self, fut):
        try:
            status = fut.result().status
            # 4 = SUCCEEDED, 5 = CANCELED, 6 = ABORTED
            if status == 4:
                self.nav_state = "GOAL_REACHED"
            elif status == 5:
                self.nav_state = "STOPPED"
            else:
                self.nav_state = "NAV2_ABORTED"
        except Exception:
            self.nav_state = "IDLE"
        self.active_goal_handle = None

    def build_clean_obstacles(self):
        raw_occ = (self.log_odds > 0.9).astype(np.uint8)
        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(raw_occ, connectivity=8)
        clean = np.zeros_like(raw_occ)
        for lbl in range(1, num_labels):
            if stats[lbl, cv2.CC_STAT_AREA] >= 3:
                clean[labels == lbl] = 1
        return clean

    def save_map_files(self):
        pgm = np.full((GRID_H, GRID_W), 205, dtype=np.uint8)
        pgm[self.log_odds < -0.3] = 254
        pgm[self.log_odds > 0.9] = 0
        cv2.imwrite(os.path.join(MAP_DIR, "home_map.pgm"), np.flipud(pgm))
        with open(os.path.join(MAP_DIR, "home_map.yaml"), "w") as f:
            f.write(
                f"image: home_map.pgm\nmode: trinary\nresolution: {RES}\n"
                f"origin: [{ORIGIN_X}, {ORIGIN_Y}, 0.0]\nnegate: 0\n"
                f"occupied_thresh: 0.65\nfree_thresh: 0.25\n"
            )
        self.get_logger().info("Saved ROS 2 Nav2 home_map.pgm + home_map.yaml!")

    def publish_map(self):
        clean_occ = self.build_clean_obstacles()
        occ = np.full((GRID_H, GRID_W), -1, dtype=np.int8)
        occ[self.log_odds < -0.3] = 0
        occ[clean_occ > 0] = 100

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.info.resolution = RES
        msg.info.width = GRID_W
        msg.info.height = GRID_H
        msg.info.origin.position.x = ORIGIN_X
        msg.info.origin.position.y = ORIGIN_Y
        msg.info.origin.orientation.w = 1.0
        msg.data = occ.flatten().tolist()
        self.map_pub.publish(msg)

        # Render 480x480 live map PNG (8m x 8m crop: -4..+4 m)
        c0, c1 = 40, 200
        sub_lo = self.log_odds[c0:c1, c0:c1]
        sub_occ = clean_occ[c0:c1, c0:c1]
        img = np.full((160, 160, 3), (50, 32, 22), dtype=np.uint8)
        img[sub_lo < -0.3] = (248, 242, 235)
        img[sub_occ > 0] = (90, 90, 245)
        img = np.flipud(img)
        vis = cv2.resize(img, (480, 480), interpolation=cv2.INTER_NEAREST)

        for m in range(-3, 4):
            px = int((m + 4.0) / 8.0 * 480)
            cv2.line(vis, (px, 0), (px, 480), (45, 58, 78), 1)
            cv2.line(vis, (0, px), (480, px), (45, 58, 78), 1)

        def w2px(wx, wy):
            return int((wx + 4.0) / 8.0 * 480), int((4.0 - wy) / 8.0 * 480)

        # Draw official Nav2 /plan trajectory in bright cyan-blue!
        if len(self.nav2_plan_pts) >= 2:
            for i in range(0, len(self.nav2_plan_pts) - 1, 2):
                cv2.line(vis, w2px(*self.nav2_plan_pts[i]), w2px(*self.nav2_plan_pts[min(i + 2, len(self.nav2_plan_pts) - 1)]), (250, 200, 40), 2)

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
                col = (240, 120, 255) if lbl in ("PERSON", "DOG", "CAT") else ((0, 155, 255) if lbl in ("CHAIR", "DINING TABLE", "COUCH", "BED") else (120, 230, 100))
                cv2.circle(vis, (tu, tv), 5, col, -1)
                cv2.putText(vis, lbl, (tu + 7, tv + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, col, 1, cv2.LINE_AA)

        if self.have_odom:
            ru, rv = w2px(self.rx, self.ry)
            cv2.circle(vis, (ru, rv), int(ROBOT_RADIUS_M / 8.0 * 480), (16, 185, 129), 2)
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
        })
        self.meta_pub.publish(meta)


def main():
    rclpy.init()
    node = RamuNav2Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
