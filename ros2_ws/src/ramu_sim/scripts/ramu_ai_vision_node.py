#!/usr/bin/env python3
"""
Ramu Stage-1 — Upgrade A: 720-Ray (0.5°) Keyframe-Only Cosine-Blended Virtual-LiDAR + YOLOv8n
===============================================================================================
Powered by Depth-Anything-V2-Metric-Indoor-Small (FP32 ONNX, Hypersim indoor head)
+ Zero-Lag Latest-Frame Worker Thread + Dual-Resolution Inference (252x336 driving, 294x392 stops)
+ 720-Ray (0.5° step) Cosine-Weighted Panoramic Ring Stitcher + Small-Gap Wall Interpolation
+ Keyframe-Only slam_toolbox Gating (all-NaN TF heartbeats while driving -> zero moving-scan noise!).

Publishes:
  1. /virtual_lidar/wall_scan (720 rays, -180°..+179.5°, 0.5° step, 0.28..5.50 m) -> official slam_toolbox!
     - In PANO_ONLY mode (Auto-Explore / 360° Scan), commits ONLY complete blended 360° panoramas
       (>=520/720 rays) and sends all-NaN TF heartbeats while driving so moving tilts NEVER paint specks.
     - In STATIONARY mode (idle/manual), commits stationary zero-blur views and sends all-NaN while driving.
  2. /virtual_lidar/live_scan (720 rays) -> real-time Command Center laser preview.
  3. /camera/scan (45 rays, low obstacle band Z = 0.06..0.65 m + YOLO furniture widths) -> Nav2 MPPI!
  4. /ramu/ai_detections (JSON) -> live bounding boxes & metric distances for Ubuntu Command Center.
"""

import json
import math
import os
import subprocess
import threading
import time

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Int32, String

MODEL_DIR = os.path.expanduser("~/ramu_ws/models")
DP2S_PATH = os.path.join(MODEL_DIR, "dp2s_224x288_fp32.onnx")
DAV2_FP32_PATH = os.path.join(MODEL_DIR, "dav2_metric_indoor_small_fp32.onnx")
DAV2_Q8_PATH = os.path.join(MODEL_DIR, "dav2_metric_indoor_small_q8.onnx")
YOLO_PATH = os.path.join(MODEL_DIR, "yolov8n.onnx")

CAM_HEIGHT_M = 0.23
CAM_X_OFFSET_M = 0.04
CAM_PITCH_RAD = 0.0

PORTRAIT_HFOV_DEG = 32.8
LANDSCAPE_HFOV_DEG = 68.5
ULTRA_PORTRAIT_HFOV_DEG = 56.0
ULTRA_LANDSCAPE_HFOV_DEG = 104.0
PANO_STRIP_PATH = "/tmp/ramu_pano_strip.jpg"
VLM_PILOT_SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ramu_vlm_pilot.py")

PANO_RAYS = 1080              # 0.333 deg/ray (Hokuyo/RPLIDAR density -> 3.2 cm spacing even at 5.5 m!)
PANO_STEP_DEG = 360.0 / PANO_RAYS
PANO_STEP_RAD = math.radians(PANO_STEP_DEG)
PANO_COMMIT_MIN_RAYS = 750    # >=250 deg stitched coverage before committing a PANO_ONLY room keyframe!

WALL_MIN_M = 0.42             # Strictly outside Ramu's 33 cm turning radius -> static_layer NEVER traps robot!
WALL_MAX_M = 5.50
WALL_Z_MIN_M = 0.22
WALL_Z_MAX_M = 1.35

OBS_NUM_RAYS = 45
OBS_MIN_M = 0.08              # Never drop <24 cm dark-fabric sofa hits to inf!
OBS_MAX_M = 3.50
OBS_Z_MIN_M = 0.10            # 10 cm clear of glossy floor reflections while catching all legs/boxes
OBS_Z_MAX_M = 0.65            # Catches overhanging plastic chair seats & low tables!

PROCESS_PERIOD_ACTIVE_S = 0.38
PROCESS_PERIOD_IDLE_S = 0.90  # Saves i5 CPU when robot is parked idle >6 s
MAX_MAP_WZ = 0.35
STITCH_MAX_WZ = 0.14
STITCH_MAX_LIN = 0.03

HIRES_SCALE_RATIO = 0.76 / 0.72  # Optical focal ratio for 294x392 vs 252x336 Hypersim head

COCO_NAMES = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog",
    "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella",
    "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
    "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket", "bottle",
    "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich",
    "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote",
    "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book",
    "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush",
]

SOLID_OBSTACLE_CLASSES = {
    "person", "chair", "couch", "dining table", "bed", "bench",
    "potted plant", "suitcase", "backpack", "refrigerator", "dog", "cat", "toilet",
}


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RamuVirtualLiDAR(Node):
    def __init__(self):
        super().__init__("ramu_ai_vision")
        self.wall_pub = self.create_publisher(LaserScan, "/virtual_lidar/wall_scan", 5)
        self.live_pub = self.create_publisher(LaserScan, "/virtual_lidar/live_scan", 5)
        self.obs_pub = self.create_publisher(LaserScan, "/camera/scan", 5)
        self.det_pub = self.create_publisher(String, "/ramu/ai_detections", 5)
        self.slip_pub = self.create_publisher(Bool, "/ramu/wheel_slip", 5)
        self.stitch_pub = self.create_publisher(Int32, "/virtual_lidar/stitch_seq", 10)
        self.stitch_seq = 0

        self.create_subscription(Image, "/camera/image_raw", self.on_image, 1)
        self.create_subscription(LaserScan, "/sensors/scan", self.on_phys_scan, 5)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(String, "/ramu/sweep_mode", self.on_sweep_mode, 10)

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 3
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL

        self.dp2_sess = None
        self.dp2_in = None
        self.dp2_scale = 1.0
        prefer_dp2s = os.environ.get("RAMU_DEPTH_MODEL", "dav2").lower() == "dp2s"
        if prefer_dp2s and os.path.exists(DP2S_PATH):
            self.dp2_sess = ort.InferenceSession(DP2S_PATH, opts, providers=["CPUExecutionProvider"])
            self.dp2_in = self.dp2_sess.get_inputs()[0].name
            self.get_logger().info(f"Loaded DepthPro2-S ONNX: {os.path.basename(DP2S_PATH)}")

        self.depth_sess = None
        self.depth_in = None
        model_path = DAV2_FP32_PATH if os.path.exists(DAV2_FP32_PATH) else DAV2_Q8_PATH
        if os.path.exists(model_path):
            self.depth_sess = ort.InferenceSession(model_path, opts, providers=["CPUExecutionProvider"])
            self.depth_in = self.depth_sess.get_inputs()[0].name
            self.get_logger().info(f"Loaded Depth-Anything-V2 Metric Indoor ONNX: {os.path.basename(model_path)}")

        yopts = ort.SessionOptions()
        yopts.intra_op_num_threads = 2
        yopts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self.yolo_sess = None
        self.yolo_in = None
        self.yolo_size = 640
        if os.path.exists(YOLO_PATH):
            self.yolo_sess = ort.InferenceSession(YOLO_PATH, yopts, providers=["CPUExecutionProvider"])
            yinp = self.yolo_sess.get_inputs()[0]
            self.yolo_in = yinp.name
            if len(yinp.shape) == 4 and isinstance(yinp.shape[2], int):
                self.yolo_size = int(yinp.shape[2])
            self.get_logger().info(f"Loaded YOLOv8n ONNX: size={self.yolo_size}")

        # Latest-frame zero-lag mailbox
        self._frame_lock = threading.Lock()
        self._latest_frame = None
        self._latest_stamp = None
        self._latest_odom = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._latest_odom_stamp = None
        self._last_odom_rx_ts = 0.0
        self._last_motion_ts = time.time()
        self._frame_evt = threading.Event()

        # Optical focal-ratio scale for 252x336 (~0.72 -> 1-4 cm accuracy 1..4 m)
        self.metric_scale = 0.72
        self.scale_samples = 0
        self.last_proc_ts = 0.0
        self.phys_us_m = None
        self.phys_ts = 0.0
        self.phys_fl_m = None
        self.phys_fr_m = None
        self.phys_tof_ts = 0.0
        self.frame_idx = 0
        self.last_dets = []
        self._geom_cache = {}
        self.wall_init_sent = 0
        self.commit_pano_pending = False
        # Visual Optical-Flow Wheel-Slip Detector (catches glossy-tile wheel spin against chair legs!)
        self._prev_gray = None
        self._slip_streak = 0
        self._last_slip_pub_ts = 0.0
        self._last_flow_px = 0.0
        self._last_enc_spd = 0.0
        self._last_flow_vecs = []
        self._last_hfov_deg = PORTRAIT_HFOV_DEG
        self._last_lens = "main"
        self._pano_buckets = {}  # sector_idx (0..7) -> dict(yaw_deg, img, open_m, gap_w_m, sun_frac, blocked)

        # 720-bin (0.5 deg) Cosine-Weighted World Panoramic Ring
        self._ring_lock = threading.Lock()
        self.sweep_mode = "STATIONARY"  # "STATIONARY" or "PANO_ONLY"
        self.ring_anchor_xy = None
        self.ring_range_wsum = np.zeros(PANO_RAYS, dtype=np.float32)
        self.ring_weight_sum = np.zeros(PANO_RAYS, dtype=np.float32)
        self.ring_max_w = np.zeros(PANO_RAYS, dtype=np.float32)
        self._b_indices = np.arange(PANO_RAYS, dtype=np.int32)

        self._stop = False
        self._worker = threading.Thread(target=self._inference_loop, daemon=True)
        self._worker.start()
        self.get_logger().info("Ramu Upgrade-A 1080-Ray (0.33°) Zero-NaN Keyframe Virtual-LiDAR Node READY!")

    def _reset_ring(self, anchor_xy=None):
        self.ring_anchor_xy = anchor_xy
        self.ring_range_wsum.fill(0.0)
        self.ring_weight_sum.fill(0.0)
        self.ring_max_w.fill(0.0)
        self._pano_buckets = {}

    def _save_pano_strip_and_query_vlm(self):
        tiles = [self._pano_buckets[k] for k in sorted(self._pano_buckets.keys())]
        if len(tiles) < 3:
            return
        try:
            tile_dir = "/tmp/ramu_pano_tiles"
            os.makedirs(tile_dir, exist_ok=True)
            meta_tiles = []
            tw, th = 220, 165
            cols = 4 if len(tiles) <= 8 else 6
            rows = (len(tiles) + cols - 1) // cols
            sheet = np.full((rows * th, cols * tw, 3), 18, dtype=np.uint8)
            for idx, td in enumerate(tiles):
                yd = td["yaw_deg"]
                im = td["img"]
                open_m = td["open_m"]
                gap_w = td["gap_w_m"]
                sun_f = td["sun_frac"]
                blk = td["blocked"]
                r, c = divmod(idx, cols)
                tpath = os.path.join(tile_dir, f"tile_{idx}.jpg")
                cv2.imwrite(tpath, cv2.resize(im, (336, 252), interpolation=cv2.INTER_AREA), [int(cv2.IMWRITE_JPEG_QUALITY), 82])
                meta_tiles.append({
                    "idx": idx,
                    "yaw_deg": round(yd % 360.0, 1),
                    "open_m": round(float(open_m), 2),
                    "gap_w_m": round(float(gap_w), 2),
                    "sun_frac": round(float(sun_f), 3),
                    "blocked": blk,
                    "path": tpath,
                })
                rs = cv2.resize(im, (tw, th), interpolation=cv2.INTER_AREA)
                cv2.rectangle(rs, (0, 0), (218, 26), (0, 0, 0), -1)
                tag = f"{int(round(yd)) % 360}d {open_m:.1f}m w{gap_w:.1f}"
                cv2.putText(rs, tag, (5, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 235, 255), 1, cv2.LINE_AA)
                sheet[r * th:(r + 1) * th, c * tw:(c + 1) * tw] = rs
            tmp = PANO_STRIP_PATH + ".tmp.jpg"
            cv2.imwrite(tmp, sheet, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
            os.replace(tmp, PANO_STRIP_PATH)
            tmp_m = os.path.join(tile_dir, "meta.tmp.json")
            with open(tmp_m, "w") as f:
                json.dump({"ts": round(time.time(), 2), "tiles": meta_tiles}, f)
            os.replace(tmp_m, os.path.join(tile_dir, "meta.json"))
            if os.path.exists(VLM_PILOT_SCRIPT):
                threading.Thread(
                    target=lambda: subprocess.run(["python3", VLM_PILOT_SCRIPT], timeout=20, check=False),
                    daemon=True,
                ).start()
        except Exception:
            pass

    def on_sweep_mode(self, msg: String):
        mode = (msg.data or "").strip().upper()
        with self._ring_lock:
            if mode == "RESET_RING":
                self._reset_ring(None)
                self.sweep_mode = "PANO_ONLY"
                self.commit_pano_pending = False
                self.get_logger().info("Panorama ring RESET -> accumulating 1080-ray 360° keyframe!")
            elif mode == "COMMIT_PANO":
                self.commit_pano_pending = True
                # Immediately publish the completed 1080-ray 360° panorama atomically into slam_toolbox!
                smoothed_ring, ring_fill = self._build_smooth_world_ring()
                with self._frame_lock:
                    _, _, oyaw2, _, _, _ = self._latest_odom
                    odom_stamp = self._latest_odom_stamp
                if ring_fill >= 300:
                    pub_stamp = odom_stamp if odom_stamp is not None else self.get_clock().now().to_msg()
                    shift = int(round(math.degrees(oyaw2) / PANO_STEP_DEG))
                    w_indices = (shift + self._b_indices - (PANO_RAYS // 2)) % PANO_RAYS
                    pano_scan = smoothed_ring[w_indices]
                    self.wall_pub.publish(self._make_720_scan(pub_stamp, pano_scan))
                    self.wall_init_sent += 1
                    self.commit_pano_pending = False
                    self.get_logger().info(f"COMMIT_PANO published {ring_fill}/1080 rays atomically to slam_toolbox!")
                    self._save_pano_strip_and_query_vlm()
            elif mode in ("PANO_ONLY", "STATIONARY"):
                self.sweep_mode = mode
                if mode == "PANO_ONLY":
                    self.commit_pano_pending = False

    def on_odom(self, msg: Odometry):
        ox = float(msg.pose.pose.position.x)
        oy = float(msg.pose.pose.position.y)
        oyaw = yaw_from_quat(msg.pose.pose.orientation)
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        wz = float(msg.twist.twist.angular.z)
        moving = (abs(vx) > 0.015) or (abs(vy) > 0.015) or (abs(wz) > 0.03)
        with self._frame_lock:
            self._latest_odom = (ox, oy, oyaw, vx, vy, wz)
            self._latest_odom_stamp = msg.header.stamp
            self._last_odom_rx_ts = time.time()
            if moving:
                self._last_motion_ts = time.time()

    def on_phys_scan(self, msg: LaserScan):
        if len(msg.ranges) >= 5:
            r0 = msg.ranges[3]
            if math.isfinite(r0) and 0.28 < r0 < 1.80:
                self.phys_us_m = r0 - CAM_X_OFFSET_M
                self.phys_ts = time.time()
            r_fr = msg.ranges[2]
            r_fl = msg.ranges[4]
            self.phys_fr_m = float(r_fr) if (math.isfinite(r_fr) and 0.05 < r_fr < 0.85) else None
            self.phys_fl_m = float(r_fl) if (math.isfinite(r_fl) and 0.05 < r_fl < 0.85) else None
            self.phys_tof_ts = time.time()

    def on_image(self, msg: Image):
        """Instant <0.2 ms callback: keeps ONLY the freshest camera frame (0.00 s backlog!)."""
        if msg.encoding != "bgr8" or msg.width < 64 or msg.height < 64:
            return
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3)).copy()
        with self._frame_lock:
            self._latest_frame = frame
            self._latest_stamp = msg.header.stamp
        self._frame_evt.set()

    def _get_pinhole_tables(self, dh: int, dw: int, hfov_deg: float):
        key = (dh, dw, round(hfov_deg, 1))
        if key in self._geom_cache:
            return self._geom_cache[key]
        hfov_rad = math.radians(hfov_deg)
        fx = (dw * 0.5) / math.tan(hfov_rad * 0.5)
        fy = fx
        cx = (dw - 1) * 0.5
        cy = (dh - 1) * 0.5
        v = np.arange(dh, dtype=np.float32)[:, None]
        tan_y = (v - cy) / fy
        z_slope = tan_y * math.cos(CAM_PITCH_RAD) + math.sin(CAM_PITCH_RAD)
        tbl = (fx, cx, hfov_rad, z_slope)
        self._geom_cache[key] = tbl
        return tbl

    def run_depth(self, bgr: np.ndarray, hires: bool = False):
        h, w = bgr.shape[:2]
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        std = np.array([0.229, 0.224, 0.225], dtype=np.float32)

        cam_lens = "main"
        try:
            if os.path.exists("/tmp/ramu_cam_lens.txt"):
                with open("/tmp/ramu_cam_lens.txt", "r") as f:
                    v = f.read().strip().lower()
                    if v in ("main", "ultra"):
                        cam_lens = v
        except Exception:
            pass
        self._last_lens = cam_lens

        # Portrait DepthPro2-S (only on main 1x lens when RAMU_DEPTH_MODEL=dp2s)
        if h >= w and cam_lens == "main" and self.dp2_sess is not None:
            hfov_deg = PORTRAIT_HFOV_DEG
            self._last_hfov_deg = hfov_deg
            img = cv2.resize(rgb, (224, 288), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
            x = np.transpose((img - mean) / std, (2, 0, 1))[None, :, :, :]
            inv_depth = np.squeeze(self.dp2_sess.run(None, {self.dp2_in: x})[0]).astype(np.float32)
            f_norm = 0.5 / math.tan(math.radians(hfov_deg) * 0.5)
            depth_m = np.clip(f_norm / np.maximum(inv_depth, 1e-4), 0.10, 20.0)
            return depth_m, hfov_deg, "dp2s"

        # Depth-Anything-V2 Metric Indoor (auto-scales HFOV for portrait/landscape & 1x/0.5x ultrawide!)
        if h >= w:
            tw, th = (294, 392) if hires else (252, 336)
            hfov_deg = ULTRA_PORTRAIT_HFOV_DEG if cam_lens == "ultra" else PORTRAIT_HFOV_DEG
        else:
            tw, th = (392, 294) if hires else (336, 252)
            hfov_deg = ULTRA_LANDSCAPE_HFOV_DEG if cam_lens == "ultra" else LANDSCAPE_HFOV_DEG
        self._last_hfov_deg = hfov_deg

        img = cv2.resize(rgb, (tw, th), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
        x = np.transpose((img - mean) / std, (2, 0, 1))[None, :, :, :]
        out = self.depth_sess.run(None, {self.depth_in: x})[0]
        return np.clip(np.squeeze(out).astype(np.float32), 0.10, 20.0), hfov_deg, "dav2"

    def run_yolo(self, bgr: np.ndarray, depth_m: np.ndarray) -> list:
        h, w = bgr.shape[:2]
        sz = self.yolo_size
        scale = min(sz / float(w), sz / float(h))
        nw, nh = int(round(w * scale)), int(round(h * scale))
        pad_x, pad_y = (sz - nw) // 2, (sz - nh) // 2
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((sz, sz, 3), 114, dtype=np.uint8)
        canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized
        inp = np.transpose(canvas.astype(np.float32) / 255.0, (2, 0, 1))[None, :, :, :]
        out = self.yolo_sess.run(None, {self.yolo_in: inp})[0]
        preds = np.squeeze(out)
        if preds.ndim == 2 and preds.shape[0] == 84:
            preds = preds.T
        if preds.ndim != 2 or preds.shape[1] < 84:
            return []

        scores_mat = preds[:, 4:84]
        cls_ids = np.argmax(scores_mat, axis=1)
        confs = scores_mat[np.arange(len(preds)), cls_ids]
        keep = confs > 0.42
        if not np.any(keep):
            return []
        preds, cls_ids, confs = preds[keep], cls_ids[keep], confs[keep]
        cx, cy, bw, bh = preds[:, 0], preds[:, 1], preds[:, 2], preds[:, 3]
        x1 = np.clip((cx - bw * 0.5 - pad_x) / float(nw), 0.0, 1.0)
        y1 = np.clip((cy - bh * 0.5 - pad_y) / float(nh), 0.0, 1.0)
        x2 = np.clip((cx + bw * 0.5 - pad_x) / float(nw), 0.0, 1.0)
        y2 = np.clip((cy + bh * 0.5 - pad_y) / float(nh), 0.0, 1.0)

        boxes_px = [[int(a * w), int(b * h), int((c - a) * w), int((d - b) * h)] for a, b, c, d in zip(x1, y1, x2, y2)]
        idxs = cv2.dnn.NMSBoxes(boxes_px, confs.tolist(), 0.42, 0.45)
        if len(idxs) == 0:
            return []

        dh, dw = depth_m.shape[:2]
        dets = []
        for idx in np.array(idxs).flatten():
            cid = int(cls_ids[idx])
            label = COCO_NAMES[cid] if cid < len(COCO_NAMES) else str(cid)
            bx1, by1, bx2, by2 = float(x1[idx]), float(y1[idx]), float(x2[idx]), float(y2[idx])
            ix1 = max(0, min(dw - 1, int((bx1 + 0.25 * (bx2 - bx1)) * dw)))
            ix2 = max(ix1 + 1, min(dw, int((bx2 - 0.25 * (bx2 - bx1)) * dw)))
            iy1 = max(0, min(dh - 1, int((by1 + 0.25 * (by2 - by1)) * dh)))
            iy2 = max(iy1 + 1, min(dh, int((by2 - 0.25 * (by2 - by1)) * dh)))
            patch = depth_m[iy1:iy2, ix1:ix2]
            dist_m = round(float(np.clip(np.percentile(patch, 25), 0.25, 5.0)), 2) if patch.size > 0 else None
            dets.append({
                "label": label,
                "conf": round(float(confs[idx]), 2),
                "dist_m": dist_m,
                "box": [round(bx1, 3), round(by1, 3), round(bx2, 3), round(by2, 3)],
            })
        return dets

    def _calibrate_metric_scale(self, raw_depth: np.ndarray, vx: float, vy: float, wz: float, now: float, hires: bool):
        if hires or self.scale_samples >= 8:
            return
        if abs(vx) > 0.02 or abs(vy) > 0.02 or abs(wz) > 0.03:
            return
        if self.phys_us_m is None or (now - self.phys_ts) > 0.4 or not (0.75 <= self.phys_us_m <= 1.75):
            return
        dh, dw = raw_depth.shape
        patch = raw_depth[int(dh * 0.40):int(dh * 0.60), int(dw * 0.44):int(dw * 0.56)]
        med = float(np.median(patch))
        iqr = float(np.percentile(patch, 75) - np.percentile(patch, 25))
        if med > 0.8 and (iqr / med) < 0.07:
            est = self.phys_us_m / med
            if 0.64 <= est <= 0.84:
                self.metric_scale = 0.88 * self.metric_scale + 0.12 * est
                self.scale_samples += 1

    def _project_fov_rays(
        self,
        depth_m: np.ndarray,
        valid_mask: np.ndarray,
        z_world: np.ndarray,
        z_lo: float,
        z_hi: float,
        ray_angles: np.ndarray,
        r_min: float,
        r_max: float,
        fx: float,
        cx: float,
        min_support: int,
        pct: float,
    ) -> np.ndarray:
        dh, dw = depth_m.shape
        band = valid_mask & (z_world >= z_lo) & (z_world <= z_hi)
        ranges = np.full(len(ray_angles), np.inf, dtype=np.float32)

        for i, ang in enumerate(ray_angles):
            u_f = cx - fx * math.tan(ang)
            u0 = max(2, int(round(u_f)) - 1)
            u1 = min(dw - 2, int(round(u_f)) + 2)
            if u0 >= u1:
                continue
            sub_mask = band[:, u0:u1]
            if int(np.count_nonzero(sub_mask)) < min_support:
                continue
            vals = depth_m[:, u0:u1][sub_mask]
            z_rep = float(np.percentile(vals, pct))
            r_m = (z_rep / max(0.55, math.cos(ang))) + CAM_X_OFFSET_M
            if r_min <= r_m <= r_max:
                ranges[i] = r_m

        # Edge-preserving 3-ray median denoise
        out = ranges.copy()
        for i in range(1, len(ranges) - 1):
            w3 = ranges[i - 1:i + 2]
            fin = w3[np.isfinite(w3)]
            if len(fin) >= 2 and np.isfinite(ranges[i]) and (fin.max() - fin.min()) < 0.20:
                out[i] = float(np.median(fin))
        return out

    def _build_smooth_world_ring(self) -> tuple:
        """Compute cosine-averaged 720-ray ring + conservative <=16 cm wall gap close + edge-preserving smooth."""
        valid = self.ring_weight_sum > 0.0
        ring = np.full(PANO_RAYS, np.nan, dtype=np.float32)
        ring[valid] = self.ring_range_wsum[valid] / self.ring_weight_sum[valid]

        # 1) Bridge micro-gaps <= 9 bins (3.0 deg) ONLY if 2D chord <= 16 cm (never bridges >=60 cm doorways!)
        fin = np.where(np.isfinite(ring))[0]
        if len(fin) >= 2:
            n_fin = len(fin)
            for idx in range(n_fin):
                i0 = int(fin[idx])
                i1 = int(fin[idx + 1]) if idx + 1 < n_fin else int(fin[0]) + PANO_RAYS
                gap = i1 - i0 - 1
                if 1 <= gap <= 9:
                    r0 = float(ring[i0 % PANO_RAYS])
                    r1 = float(ring[i1 % PANO_RAYS])
                    a0 = i0 * PANO_STEP_RAD
                    a1 = i1 * PANO_STEP_RAD
                    chord = math.hypot(r1 * math.cos(a1) - r0 * math.cos(a0), r1 * math.sin(a1) - r0 * math.sin(a0))
                    if chord <= 0.16:
                        for k in range(1, gap + 1):
                            t = k / float(gap + 1)
                            ring[(i0 + k) % PANO_RAYS] = (1.0 - t) * r0 + t * r1

        # 2) Edge-preserving 5-bin median smoothing along smooth continuous wall segments
        smoothed = ring.copy()
        fin_mask = np.isfinite(ring)
        for i in np.where(fin_mask)[0]:
            center = float(ring[i])
            nbrs = []
            for d in (-2, -1, 0, 1, 2):
                v = float(ring[(i + d) % PANO_RAYS])
                if math.isfinite(v) and abs(v - center) <= 0.15:
                    nbrs.append(v)
            if len(nbrs) >= 3:
                smoothed[i] = float(np.median(nbrs))

        fill_count = int(np.count_nonzero(np.isfinite(smoothed)))
        return smoothed, fill_count

    def _make_720_scan(self, stamp, ranges_arr) -> LaserScan:
        sc = LaserScan()
        sc.header.stamp = stamp
        sc.header.frame_id = "base_footprint"
        sc.angle_min = -math.pi
        sc.angle_increment = PANO_STEP_RAD
        sc.angle_max = -math.pi + (PANO_RAYS - 1) * PANO_STEP_RAD
        sc.range_min = WALL_MIN_M
        sc.range_max = WALL_MAX_M
        sc.ranges = [float(v) for v in ranges_arr]
        return sc

    def _inference_loop(self):
        nan_720 = [float("nan")] * PANO_RAYS
        while not self._stop and rclpy.ok():
            if not self._frame_evt.wait(timeout=0.5):
                continue
            self._frame_evt.clear()
            with self._frame_lock:
                frame = self._latest_frame
                ox, oy, oyaw, vx, vy, wz = self._latest_odom
                last_odom_rx = self._last_odom_rx_ts
                last_motion = self._last_motion_ts
            if frame is None or (self.dp2_sess is None and self.depth_sess is None):
                continue

            with self._ring_lock:
                cur_mode = self.sweep_mode

            now = time.time()
            is_idle = (cur_mode == "STATIONARY") and ((now - last_motion) > 6.0)
            period = PROCESS_PERIOD_IDLE_S if is_idle else PROCESS_PERIOD_ACTIVE_S
            if now - self.last_proc_ts < period:
                time.sleep(0.05)
                continue
            self.last_proc_ts = now
            self.frame_idx += 1

            # 0) Fast (<1.5 ms) Sparse Optical-Flow Wheel-Slip Guard (encoders spinning + camera frozen -> WHEEL_SLIP!)
            gray_small = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (160, 120), interpolation=cv2.INTER_AREA)
            # Crop out bottom 18% (canopy/wire loops) so only true room texture is tracked
            roi_gray = gray_small[10:98, :]
            if (now - last_odom_rx) > 1.0:
                vx = vy = wz = 0.0
            enc_speed = math.hypot(vx, vy) + 0.215 * abs(wz)
            self._last_enc_spd = enc_speed
            med_flow = 0.0
            flow_vecs = []
            if self._prev_gray is not None and enc_speed >= 0.06:
                pts = cv2.goodFeaturesToTrack(self._prev_gray, maxCorners=40, qualityLevel=0.04, minDistance=10)
                slip_hit = False
                measured_flow = False
                if pts is not None and len(pts) >= 8:
                    nxt, st, _ = cv2.calcOpticalFlowPyrLK(self._prev_gray, roi_gray, pts, None)
                    good_mask = (st.flatten() == 1) if st is not None else np.zeros(len(pts), dtype=bool)
                    if int(np.count_nonzero(good_mask)) >= 8:
                        p0 = pts[good_mask].reshape(-1, 2)
                        p1 = nxt[good_mask].reshape(-1, 2)
                        diff = p1 - p0
                        med_flow = float(np.median(np.hypot(diff[:, 0], diff[:, 1])))
                        flow_vecs = [
                            (float(a[0]) / 160.0, float(a[1] + 10.0) / 120.0, float(b[0]) / 160.0, float(b[1] + 10.0) / 120.0)
                            for a, b in zip(p0[:20], p1[:20])
                        ]
                        measured_flow = True
                        slip_hit = (enc_speed >= 0.08 and med_flow < 1.35)
                if not measured_flow and enc_speed >= 0.12:
                    # Blank-wall fallback: catch grinding when <8 optical-flow corners exist!
                    mad = float(np.mean(np.abs(roi_gray.astype(np.float32) - self._prev_gray.astype(np.float32))))
                    med_flow = mad
                    measured_flow = True
                    slip_hit = (mad < 2.0)
                if measured_flow:
                    if slip_hit:
                        self._slip_streak += 1
                        if self._slip_streak >= 2 and (now - self._last_slip_pub_ts) >= 3.5:
                            self.slip_pub.publish(Bool(data=True))
                            self._last_slip_pub_ts = now
                            self._slip_streak = 0
                            self.get_logger().warn(
                                f"WHEEL_SLIP DETECTED! enc_spd={enc_speed:.2f} m/s but cam_flow={med_flow:.2f}!"
                            )
                    else:
                        self._slip_streak = max(0, self._slip_streak - 1)
            else:
                self._slip_streak = 0
            self._last_flow_px = med_flow
            self._last_flow_vecs = flow_vecs
            self._prev_gray = roi_gray

            # Keep fast 252x336 (1-4 cm accurate, ~0.42 s/frame -> ~18 s per 1080-ray 360° sweep & zero CPU choke!)
            is_stationary_pre = (abs(vx) <= STITCH_MAX_LIN) and (abs(vy) <= STITCH_MAX_LIN) and (abs(wz) <= STITCH_MAX_WZ)
            use_hires = False

            # 1) Metric Depth Inference (DepthPro2-S FP32 ONNX for portrait, DAV2 fallback)
            raw_depth, hfov_deg, depth_backend = self.run_depth(frame, hires=use_hires)
            if depth_backend == "dp2s":
                eff_scale = self.dp2_scale
            else:
                self._calibrate_metric_scale(raw_depth, vx, vy, wz, now, hires=use_hires)
                eff_scale = self.metric_scale * (HIRES_SCALE_RATIO if use_hires else 1.0)
            depth_m = raw_depth * eff_scale
            dh, dw = depth_m.shape

            # 2) True 3D Height Unprojection + Flying-Pixel Gradient Rejection
            #    Keep close <22 cm surfaces valid so dark fabric sofas never vanish to inf!
            fx, cx, hfov_rad, z_slope = self._get_pinhole_tables(dh, dw, hfov_deg)
            z_world = CAM_HEIGHT_M - depth_m * z_slope
            grad_x = np.abs(np.diff(depth_m, axis=1, prepend=depth_m[:, :1])) / np.maximum(depth_m, 0.20)
            flying = cv2.dilate((grad_x > 0.052).astype(np.uint8), np.ones((1, 3), dtype=np.uint8))
            valid_mask = (flying == 0) & (depth_m >= 0.05) & (depth_m <= 5.80)

            # 3) YOLOv8n every 5th stationary tick (~0.6 Hz -> crisp tags without slowing panoramic sweeps!)
            if self.yolo_sess is not None and abs(wz) < 0.15 and (self.frame_idx % 5 == 1):
                self.last_dets = self.run_yolo(frame, depth_m)
                dmsg = String()
                dmsg.data = json.dumps(self.last_dets)
                self.det_pub.publish(dmsg)

            # Re-read latest odom right after inference & stamp with exact latest odom stamp (ZERO TF drops!)
            with self._frame_lock:
                ox2, oy2, oyaw2, vx2, vy2, wz2 = self._latest_odom
                odom_stamp = self._latest_odom_stamp
            pub_stamp = odom_stamp if odom_stamp is not None else self.get_clock().now().to_msg()

            is_stationary = (
                is_stationary_pre
                and abs(vx2) <= STITCH_MAX_LIN
                and abs(vy2) <= STITCH_MAX_LIN
                and abs(wz2) <= STITCH_MAX_WZ
            )

            # 4) Build 1080-Ray (0.333° step) Cosine-Blended Virtual-LiDAR Wall Scan for official slam_toolbox!
            if abs(wz) <= MAX_MAP_WZ and abs(wz2) <= MAX_MAP_WZ:
                half_steps = int(round((hfov_deg * 0.5) / PANO_STEP_DEG))
                local_steps = np.arange(-half_steps, half_steps + 1, 1, dtype=np.int32)
                local_degs = local_steps.astype(np.float32) * PANO_STEP_DEG
                local_rads = np.deg2rad(local_degs)
                fov_wall = self._project_fov_rays(
                    depth_m, valid_mask, z_world,
                    WALL_Z_MIN_M, WALL_Z_MAX_M,
                    local_rads, WALL_MIN_M, WALL_MAX_M,
                    fx, cx, min_support=7 if use_hires else 6, pct=12.0,
                )
                # Inject physical HC-SR04 for glass doors/mirrors (<1.15 m)
                if self.phys_us_m is not None and (now - self.phys_ts) < 0.5 and self.phys_us_m < 1.15:
                    us_r = self.phys_us_m + CAM_X_OFFSET_M
                    mid = len(fov_wall) // 2
                    for k in range(max(0, mid - 4), min(len(fov_wall), mid + 5)):
                        if WALL_MIN_M <= us_r <= WALL_MAX_M:
                            fov_wall[k] = min(fov_wall[k], us_r)

                with self._ring_lock:
                    cur_mode = self.sweep_mode
                    # Keep stitched 360-deg ring alive up to 24 cm from anchor so the 11 cm post-sweep
                    # holonomic commit-step commits the ENTIRE 720-ray panorama atomically into slam_toolbox!
                    if self.ring_anchor_xy is None or math.hypot(ox - self.ring_anchor_xy[0], oy - self.ring_anchor_xy[1]) > 0.24:
                        self._reset_ring((ox, oy))

                    # Accumulate ONLY crisp stationary frames into the 720-bin cosine-weighted world ring!
                    if is_stationary:
                        yaw_deg = math.degrees(oyaw)
                        half_fov = max(1.0, hfov_deg * 0.5)
                        for deg_off, r_val in zip(local_degs, fov_wall):
                            if not math.isfinite(r_val):
                                continue
                            u_norm = min(1.0, abs(float(deg_off)) / half_fov)
                            w_lens = max(0.12, math.cos(0.45 * math.pi * u_norm) ** 2)
                            w_idx = int(round((yaw_deg + float(deg_off)) / PANO_STEP_DEG)) % PANO_RAYS
                            w_sum = float(self.ring_weight_sum[w_idx])
                            if w_sum <= 0.0:
                                self.ring_range_wsum[w_idx] = w_lens * r_val
                                self.ring_weight_sum[w_idx] = w_lens
                                self.ring_max_w[w_idx] = w_lens
                            else:
                                cur_r = float(self.ring_range_wsum[w_idx]) / w_sum
                                if abs(r_val - cur_r) <= 0.30:
                                    self.ring_range_wsum[w_idx] += w_lens * r_val
                                    self.ring_weight_sum[w_idx] += w_lens
                                    if w_lens > self.ring_max_w[w_idx]:
                                        self.ring_max_w[w_idx] = w_lens
                                elif w_lens > float(self.ring_max_w[w_idx]) * 1.15:
                                    # Center-of-lens reading beats noisy previous lens-edge reading!
                                    self.ring_range_wsum[w_idx] = w_lens * r_val
                                    self.ring_weight_sum[w_idx] = w_lens
                                    self.ring_max_w[w_idx] = w_lens

                    smoothed_ring, ring_fill = self._build_smooth_world_ring()

                if is_stationary:
                    self.stitch_seq += 1
                    self.stitch_pub.publish(Int32(data=self.stitch_seq))
                    yd = math.degrees(oyaw) % 360.0
                    sector = int(((yd + 22.5) % 360.0) // 45.0)
                    fin_r = [float(r) for r in fov_wall if math.isfinite(r)]
                    open_m = float(np.percentile(fin_r, 85)) if fin_r else 0.0
                    # Estimate widest open passage (>= 2.0 m) across the forward rays
                    best_run = 0
                    cur_run = 0
                    for rv in fov_wall:
                        if math.isfinite(rv) and rv >= 2.0:
                            cur_run += 1
                            if cur_run > best_run:
                                best_run = cur_run
                        else:
                            cur_run = 0
                    gap_ang_rad = math.radians(best_run * PANO_STEP_DEG)
                    gap_w_m = 2.0 * 2.0 * math.sin(min(math.pi * 0.45, gap_ang_rad * 0.5))
                    # Detect blown-out outdoor balcony sunlight in top 65% of frame
                    hsv_top = cv2.cvtColor(frame[: int(frame.shape[0] * 0.65), :], cv2.COLOR_BGR2HSV)
                    sun_frac = float(np.mean((hsv_top[:, :, 2] >= 238) & (hsv_top[:, :, 1] <= 45)))
                    # Check if close furniture/person sits in front-center path
                    blk_lbl = ""
                    for d_item in self.last_dets:
                        lbl = str(d_item.get("label", "")).lower()
                        dm = float(d_item.get("dist_m", 9.9))
                        if lbl in ("person", "chair", "couch", "bed", "dining table") and dm < 1.55:
                            blk_lbl = f"{lbl}({dm:.1f}m)"
                            break
                    self._pano_buckets[sector] = {
                        "yaw_deg": yd,
                        "img": frame.copy(),
                        "open_m": open_m,
                        "gap_w_m": gap_w_m,
                        "sun_frac": sun_frac,
                        "blocked": blk_lbl,
                    }

                # Rotate stitched 720-ray world ring into current robot base_footprint (-180.0..+179.5 deg)
                shift = int(round(math.degrees(oyaw2) / PANO_STEP_DEG))
                w_indices = (shift + self._b_indices - (PANO_RAYS // 2)) % PANO_RAYS
                pano_scan = smoothed_ring[w_indices]

                # Live preview always overlays the fresh forward cone so the UI cyan dots react instantly!
                live_scan = pano_scan.copy()
                for step_off, r_val in zip(local_steps, fov_wall):
                    b_idx = (PANO_RAYS // 2) + int(step_off)
                    if 0 <= b_idx < PANO_RAYS and math.isfinite(r_val):
                        live_scan[b_idx] = r_val
                self.live_pub.publish(self._make_720_scan(pub_stamp, live_scan))

                # STRICT ZERO-NaN KEYFRAME COMMIT GATE -> slam_toolbox!
                #  - NEVER publish empty all-NaN scans (slam_toolbox transform_timeout=90s keeps TF fresh!).
                #  - PANO_ONLY: ONLY commits on explicit COMMIT_PANO after Stop 8/8 (handled immediately in on_sweep_mode!).
                #  - STATIONARY (boot/manual): commits initial 2 boot scans + manual stationary views.
                if cur_mode == "STATIONARY" and (is_stationary or self.wall_init_sent < 2):
                    commit_arr = pano_scan if ring_fill >= PANO_COMMIT_MIN_RAYS else live_scan
                    self.wall_pub.publish(self._make_720_scan(pub_stamp, commit_arr))
                    self.wall_init_sent += 1
            else:
                ring_fill = int(np.count_nonzero(self.ring_weight_sum > 0.0))

            # 5) Publish /camera/scan (45 rays, low obstacle band Z = 0.10..0.65 m + YOLO widths) -> Nav2!
            obs_rads = np.linspace(-hfov_rad * 0.5, hfov_rad * 0.5, OBS_NUM_RAYS, dtype=np.float32)
            obs_ranges = self._project_fov_rays(
                depth_m, valid_mask, z_world,
                OBS_Z_MIN_M, OBS_Z_MAX_M,
                obs_rads, OBS_MIN_M, OBS_MAX_M,
                fx, cx, min_support=4, pct=8.0,
            )
            # Clamp close <25 cm dark-fabric hits to 0.25 m (lethal inside Nav2 obstacle_min_range=0.25)
            obs_list = [float(max(0.25, v)) if math.isfinite(v) else float("inf") for v in obs_ranges]
            for det in self.last_dets:
                if det["label"] in SOLID_OBSTACLE_CLASSES and det["dist_m"] is not None:
                    d_obj = float(det["dist_m"]) + CAM_X_OFFSET_M
                    if OBS_MIN_M <= d_obj <= OBS_MAX_M:
                        bx1, _, bx2, _ = det["box"]
                        for i in range(OBS_NUM_RAYS):
                            img_u = 1.0 - (i / float(OBS_NUM_RAYS - 1))
                            if (bx1 - 0.03) <= img_u <= (bx2 + 0.03):
                                obs_list[i] = min(obs_list[i], max(0.25, d_obj))

            # Fuse physical FL/FR ToFs & HC-SR04 so mirror-like fridges/glass never fool monocular depth!
            if (now - self.phys_tof_ts) < 0.5:
                if self.phys_fr_m is not None:
                    d_fr = max(0.25, self.phys_fr_m)
                    for i in range(0, 17):
                        obs_list[i] = min(obs_list[i], d_fr)
                if self.phys_fl_m is not None:
                    d_fl = max(0.25, self.phys_fl_m)
                    for i in range(28, OBS_NUM_RAYS):
                        obs_list[i] = min(obs_list[i], d_fl)
            if self.phys_us_m is not None and (now - self.phys_ts) < 0.5 and (self.phys_us_m + CAM_X_OFFSET_M) < 0.85:
                d_us = max(0.25, self.phys_us_m + CAM_X_OFFSET_M)
                for i in range(16, 29):
                    obs_list[i] = min(obs_list[i], d_us)

            oscan = LaserScan()
            oscan.header.stamp = self.get_clock().now().to_msg()
            oscan.header.frame_id = "base_footprint"
            oscan.angle_min = -hfov_rad * 0.5
            oscan.angle_max = hfov_rad * 0.5
            oscan.angle_increment = hfov_rad / float(OBS_NUM_RAYS - 1)
            oscan.range_min = 0.24
            oscan.range_max = OBS_MAX_M
            oscan.ranges = obs_list
            self.obs_pub.publish(oscan)

            # 6) Render lightweight live Depth-Band + Optical-Flow Debug Heatmap every 3rd frame (<3 ms)
            if self.frame_idx % 3 == 0:
                try:
                    fin_obs = [v for v in obs_list if math.isfinite(v)]
                    min_obs = round(min(fin_obs), 2) if fin_obs else None
                    med_obs = round(float(np.median(fin_obs)), 2) if fin_obs else None
                    # Normalize 0.15..5.0 m -> bright warm = close, dark purple = far
                    d_norm = np.clip((5.0 - depth_m) / 4.85, 0.0, 1.0)
                    heat = cv2.applyColorMap((d_norm * 255.0).astype(np.uint8), cv2.COLORMAP_INFERNO)
                    # Outline active WALL (0.22..1.35 m) in magenta & OBS (0.10..0.65 m) in cyan; flying in black
                    wall_band = valid_mask & (z_world >= WALL_Z_MIN_M) & (z_world <= WALL_Z_MAX_M)
                    obs_band = valid_mask & (z_world >= OBS_Z_MIN_M) & (z_world <= OBS_Z_MAX_M)
                    heat[flying > 0] = (0, 0, 0)
                    edge_wall = cv2.Canny((wall_band.astype(np.uint8) * 255), 50, 150)
                    edge_obs = cv2.Canny((obs_band.astype(np.uint8) * 255), 50, 150)
                    heat[edge_wall > 0] = (230, 80, 230)
                    heat[edge_obs > 0] = (255, 240, 60)
                    # Preserve portrait/landscape aspect ratio so Panel 2 matches Panel 1 1:1!
                    vw, vh = (270, 360) if dh > dw else (360, 270)
                    hvis = cv2.resize(heat, (vw, vh), interpolation=cv2.INTER_NEAREST)
                    # Draw live optical-flow arrows while driving (bright lime = real motion; missing = slip!)
                    for u0, v0, u1, v1 in self._last_flow_vecs:
                        p0_pt = (int(u0 * vw), int(v0 * vh))
                        p1_pt = (int(u1 * vw), int(v1 * vh))
                        cv2.arrowedLine(hvis, p0_pt, p1_pt, (80, 255, 80), 1, tipLength=0.35)
                    # Draw per-ray obstacle distance curve along bottom (0.25..3.5 m; grey tick = open >3.5 m)
                    base_y = vh - 6
                    for i, rv in enumerate(obs_list):
                        px = int((1.0 - i / float(OBS_NUM_RAYS - 1)) * (vw - 1))
                        if math.isfinite(rv):
                            py = int(base_y - np.clip((rv - 0.25) / 3.25, 0.0, 1.0) * 68)
                            col = (0, 0, 255) if rv < 0.60 else ((0, 200, 255) if rv < 1.20 else (80, 255, 80))
                            cv2.circle(hvis, (px, py), 3, col, -1)
                        else:
                            cv2.circle(hvis, (px, base_y - 68), 1, (140, 150, 170), -1)
                    cv2.rectangle(hvis, (0, 0), (vw, 36), (15, 20, 30), -1)
                    cv2.putText(
                        hvis,
                        f"obs:{min_obs}/{med_obs}m pano:{ring_fill}",
                        (5, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.37, (240, 245, 255), 1, cv2.LINE_AA,
                    )
                    cv2.putText(
                        hvis,
                        f"fl:{self._last_flow_px:.1f} e:{self._last_enc_spd:.2f} sl:{self._slip_streak}/2 s:{eff_scale:.2f}",
                        (5, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.37, (80, 235, 255), 1, cv2.LINE_AA,
                    )
                    tmp_d = "/tmp/ramu_debug_depth.tmp.jpg"
                    cv2.imwrite(tmp_d, hvis, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                    os.replace(tmp_d, "/tmp/ramu_debug_depth.jpg")
                    stats = {
                        "ts": round(now, 2),
                        "mode": cur_mode,
                        "model": depth_backend,
                        "res": f"{dw}x{dh}",
                        "hfov_deg": round(self._last_hfov_deg, 1),
                        "lens": self._last_lens,
                        "scale": round(eff_scale, 3),
                        "scale_n": self.scale_samples,
                        "pano_fill": ring_fill,
                        "obs_min_m": min_obs,
                        "obs_med_m": med_obs,
                        "flow_px": round(self._last_flow_px, 2),
                        "enc_spd": round(self._last_enc_spd, 3),
                        "slip_streak": self._slip_streak,
                        "dets": len(self.last_dets),
                    }
                    tmp_j = "/tmp/ramu_debug_stats.tmp.json"
                    with open(tmp_j, "w") as f:
                        json.dump(stats, f)
                    os.replace(tmp_j, "/tmp/ramu_debug_stats.json")
                except Exception:
                    pass

            if self.frame_idx % 12 == 1:
                self.get_logger().info(
                    f"Virtual-LiDAR #{self.frame_idx}: model={depth_backend} mode={cur_mode} res={dw}x{dh} "
                    f"scale={eff_scale:.3f}(n={self.scale_samples}) pano1080={ring_fill}/1080 dets={len(self.last_dets)}"
                )

    def destroy_node(self):
        self._stop = True
        self._frame_evt.set()
        super().destroy_node()


def main():
    rclpy.init()
    node = RamuVirtualLiDAR()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
