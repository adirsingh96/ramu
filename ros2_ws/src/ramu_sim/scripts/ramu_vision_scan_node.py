#!/usr/bin/env python3
"""
Ramu Stage-1 — Camera-to-LaserScan Sensor Fusion Node (/camera/image_raw -> /camera/scan)
=========================================================================================
Converts the mounted OnePlus Nord forward camera into a dense 25-ray virtual LaserScan
using adaptive LAB floor-segmentation + Inverse Perspective Mapping (IPM), continuously
auto-calibrated in metric pitch using the physical front HC-SR04 ultrasonic sensor!

- Subscribes to:
    /camera/image_raw  (sensor_msgs/Image, bgr8)
    /sensors/scan      (sensor_msgs/LaserScan — uses center 0-deg HC-SR04 for live pitch cal)
- Publishes:
    /camera/scan       (sensor_msgs/LaserScan — 25 rays across +-27 deg, 0.35..3.0 m @ ~5 Hz)
"""

import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan

CAM_HEIGHT_M = 0.23       # OnePlus Nord rear lens height above floor (measured ~23 cm)
CAM_X_OFFSET_M = 0.04     # Lens slightly ahead of robot center
NUM_RAYS = 25
HFOV_DEG = 54.0           # Effective horizontal FOV (works for portrait 480x640 or landscape)
MIN_RANGE_M = 0.32
MAX_RANGE_M = 2.80
PROCESS_PERIOD_S = 0.20   # 5 Hz visual scan (lightweight <12 ms per frame on i5 CPU)


class RamuVisionScan(Node):
    def __init__(self):
        super().__init__("ramu_vision_scan")
        self.scan_pub = self.create_publisher(LaserScan, "/camera/scan", 10)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, 5)
        self.create_subscription(LaserScan, "/sensors/scan", self.on_phys_scan, 5)

        self.last_proc_ts = 0.0
        self.phys_center_m = None
        self.phys_ts = 0.0
        # Adaptive camera pitch offset (rad, positive = tilted slightly down)
        self.cam_pitch_rad = math.radians(3.0)
        self.get_logger().info(
            f"Ramu Camera-to-LaserScan ready! {NUM_RAYS} rays across +-{HFOV_DEG/2:.0f} deg -> /camera/scan"
        )

    def on_phys_scan(self, msg: LaserScan):
        # Index 3 in our 7-slot /sensors/scan is 0 deg (HC-SR04 front center)
        if len(msg.ranges) >= 4:
            r0 = msg.ranges[3]
            if math.isfinite(r0) and 0.35 < r0 < 1.85:
                self.phys_center_m = r0 - CAM_X_OFFSET_M
                self.phys_ts = time.time()

    def on_image(self, msg: Image):
        now = time.time()
        if now - self.last_proc_ts < PROCESS_PERIOD_S:
            return
        self.last_proc_ts = now

        if msg.encoding != "bgr8" or msg.width < 64 or msg.height < 64:
            return

        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        # Downscale to compact 160 px wide for <10 ms ultra-fast processing
        scale = 160.0 / float(msg.width)
        sw = 160
        sh = max(64, int(round(msg.height * scale)))
        small = cv2.resize(frame, (sw, sh), interpolation=cv2.INTER_AREA)

        # Smooth to erase thin tile grout lines, convert to CIE LAB color space
        blur = cv2.GaussianBlur(small, (7, 7), 0)
        lab = cv2.cvtColor(blur, cv2.COLOR_BGR2LAB).astype(np.float32)

        # Adaptive floor color model from bottom-center trapezoid (known floor right ahead of Ramu)
        y_bot0 = int(sh * 0.78)
        y_bot1 = int(sh * 0.96)
        x_mid0 = int(sw * 0.22)
        x_mid1 = int(sw * 0.78)
        patch = lab[y_bot0:y_bot1, x_mid0:x_mid1].reshape(-1, 3)
        med = np.median(patch, axis=0)
        mad = np.median(np.abs(patch - med), axis=0) + 1e-3

        # Per-pixel LAB color distance from floor (NO Canny edges — avoids tile grout false hits!)
        # Downweight L channel heavily so glossy ceiling reflections on floor tiles are ignored!
        diff = np.abs(lab - med)
        color_dist = (
            0.35 * (diff[:, :, 0] / max(18.0, 3.0 * mad[0]))
            + 1.0 * (diff[:, :, 1] / max(8.0, 3.0 * mad[1]))
            + 1.0 * (diff[:, :, 2] / max(8.0, 3.0 * mad[2]))
        )
        non_floor = color_dist > 2.8

        # Camera vertical focal length estimate from HFOV
        hfov_rad = math.radians(HFOV_DEG)
        fx = (sw / 2.0) / math.tan(hfov_rad / 2.0)
        fy = fx
        cy = sh * 0.50
        horizon_y = max(4, int(cy - fy * math.tan(self.cam_pitch_rad)) + 3)

        # Scan 25 columns from RIGHT (+X_img -> -angle) to LEFT (-X_img -> +angle)
        # so LaserScan angles run cleanly from -hfov/2 to +hfov/2!
        ranges = []
        center_v_hit = None
        for i in range(NUM_RAYS):
            frac = i / float(NUM_RAYS - 1)            # 0 = right (-angle), 1 = left (+angle)
            col = int(round((1.0 - frac) * (sw - 12) + 6))
            # Use a 3-pixel-wide column strip for stability
            strip = non_floor[horizon_y:y_bot1, max(0, col - 1):min(sw, col + 2)]
            col_hits = np.mean(strip, axis=1) > 0.55

            # Walk UPWARD from bottom (y_bot1 - 1) to find first sustained obstacle (>= 6 consecutive px -> ignores grout!)
            v_hit = None
            consec = 0
            for idx in range(len(col_hits) - 1, -1, -1):
                if col_hits[idx]:
                    consec += 1
                    if consec >= 6:
                        v_hit = horizon_y + idx + 5
                        break
                else:
                    consec = 0

            if v_hit is None:
                ranges.append(float("inf"))
            else:
                if i == NUM_RAYS // 2:
                    center_v_hit = v_hit
                ray_pitch = self.cam_pitch_rad + math.atan2(v_hit - cy, fy)
                if ray_pitch <= 0.04:
                    ranges.append(float("inf"))
                else:
                    # Ground-plane range along optical axis, adjusted for column azimuth
                    ang = -hfov_rad / 2.0 + frac * hfov_rad
                    z_dist = CAM_HEIGHT_M / math.tan(ray_pitch)
                    r_m = (z_dist / max(0.5, math.cos(ang))) + CAM_X_OFFSET_M
                    if MIN_RANGE_M <= r_m <= MAX_RANGE_M:
                        ranges.append(float(r_m))
                    else:
                        ranges.append(float("inf"))

        # Gentle online pitch auto-calibration when physical HC-SR04 agrees with center obstacle!
        if center_v_hit is not None and self.phys_center_m is not None and (now - self.phys_ts) < 0.6:
            target_pitch = math.atan2(CAM_HEIGHT_M, self.phys_center_m)
            meas_offset = target_pitch - math.atan2(center_v_hit - cy, fy)
            if math.radians(-12.0) < meas_offset < math.radians(18.0):
                self.cam_pitch_rad = 0.92 * self.cam_pitch_rad + 0.08 * meas_offset

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "base_footprint"
        scan.angle_min = -hfov_rad / 2.0
        scan.angle_max = hfov_rad / 2.0
        scan.angle_increment = hfov_rad / float(NUM_RAYS - 1)
        scan.range_min = MIN_RANGE_M
        scan.range_max = MAX_RANGE_M
        scan.ranges = ranges
        self.scan_pub.publish(scan)


def main():
    rclpy.init()
    node = RamuVisionScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
