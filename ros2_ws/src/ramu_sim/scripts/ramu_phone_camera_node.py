#!/usr/bin/env python3
"""
Ramu Stage-1 Ad-Free Phone Camera Streamer + Live OpenCV ArUco ROS 2 Node
=========================================================================
Hosts a zero-ad, self-signed HTTPS web app on port 8443:
  - Phone (OnePlus Nord Chrome): https://192.168.1.21:8443/
  - Mac / Desktop Live Preview:  https://192.168.1.21:8443/view
  - Live Annotated MJPEG Feed:   https://192.168.1.21:8443/preview.mjpg
  - Live JSON Telemetry:         https://192.168.1.21:8443/status

Publishes to ROS 2 Humble (when rclpy is available):
  - /camera/image_raw    (sensor_msgs/Image, bgr8)
  - /dock/aruco_pose     (geometry_msgs/PoseStamped, DICT_4X4_50 ID 0, 45 mm)
"""

import json
import math
import os
import ssl
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from urllib.parse import urlparse, parse_qs

import cv2
import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False

HOST = "0.0.0.0"
PORT = int(os.environ.get("RAMU_CAM_PORT", "8443"))
HTTP_PREVIEW_PORT = int(os.environ.get("RAMU_CAM_HTTP_PORT", "8080"))
MARKER_SIZE_M = float(os.environ.get("RAMU_ARUCO_SIZE_M", "0.045"))  # 45 mm dock tile
DOCK_MARKER_ID = int(os.environ.get("RAMU_ARUCO_ID", "0"))
CERT_DIR = os.path.expanduser("~/.ramu_camera_certs")


def ensure_self_signed_cert(cert_dir: str):
    os.makedirs(cert_dir, exist_ok=True)
    cert_path = os.path.join(cert_dir, "cert.pem")
    key_path = os.path.join(cert_dir, "key.pem")
    if os.path.exists(cert_path) and os.path.exists(key_path):
        return cert_path, key_path

    # Generate a 10-year self-signed cert with SAN for 192.168.1.21
    cmd = [
        "openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes",
        "-keyout", key_path, "-out", cert_path, "-days", "3650",
        "-subj", "/CN=ramu-camera.local",
        "-addext", "subjectAltName=IP:192.168.1.21,IP:127.0.0.1,DNS:adimanav,DNS:localhost",
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return cert_path, key_path


def rotmat_to_quat(R):
    """Convert 3x3 rotation matrix to (x, y, z, w) quaternion."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0.0:
        s = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)


class CameraVisionState:
    def __init__(self, ros_node=None):
        self.ros_node = ros_node
        self.lock = threading.Lock()
        self.latest_stream_jpg = None
        self.frame_event = threading.Condition(self.lock)
        self.pending_raw_jpg = None
        self.vision_event = threading.Condition(self.lock)
        self.frame_count = 0
        self.last_frame_ts = 0.0
        self.fps = 0.0
        self._fps_ts = time.time()
        self._fps_frames = 0
        self.last_markers = []
        self.dock_marker = None
        self.last_ai_dets = []
        self.last_ai_ts = 0.0
        self._last_vision_ts = 0.0

        # OpenCV 4.5.x & 4.7+ compatible ArUco detector (DICT_4X4_50)
        if hasattr(cv2.aruco, "getPredefinedDictionary"):
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        else:
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)

        if hasattr(cv2.aruco, "DetectorParameters"):
            self.aruco_params = cv2.aruco.DetectorParameters()
        else:
            self.aruco_params = cv2.aruco.DetectorParameters_create()

        self.use_new_detector = hasattr(cv2.aruco, "ArucoDetector")
        if self.use_new_detector:
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        # Background vision thread: runs OpenCV ArUco + ROS 2 publish without blocking FPV stream!
        self._worker = threading.Thread(target=self._vision_loop, daemon=True)
        self._worker.start()

    def _detect_markers(self, gray):
        if self.use_new_detector:
            return self.detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)

    def _estimate_pose(self, corners, cam_mtx, dist_coeffs):
        half = MARKER_SIZE_M / 2.0
        obj_pts = np.array(
            [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
            dtype=np.float32,
        )
        rvecs, tvecs = [], []
        for c in corners:
            ok, rvec, tvec = cv2.solvePnP(
                obj_pts, c[0].astype(np.float32), cam_mtx, dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if not ok:
                ok, rvec, tvec = cv2.solvePnP(obj_pts, c[0].astype(np.float32), cam_mtx, dist_coeffs)
            rvecs.append(rvec)
            tvecs.append(tvec)
        return rvecs, tvecs

    def ingest_jpeg(self, jpg_bytes: bytes) -> dict:
        """Zero-latency path: immediately forward raw JPEG to MJPEG viewers and queue latest for ArUco."""
        now = time.time()
        with self.lock:
            self.frame_count += 1
            self.last_frame_ts = now
            self._fps_frames += 1
            dt = now - self._fps_ts
            if dt >= 1.0:
                self.fps = self._fps_frames / dt
                self._fps_frames = 0
                self._fps_ts = now

            # Push raw JPEG straight to FPV viewers (<1 ms) when no marker or AI box overlay is active
            has_ai = (now - self.last_ai_ts < 3.5) and len(self.last_ai_dets) > 0
            if not self.last_markers and not has_ai:
                self.latest_stream_jpg = jpg_bytes
                self.frame_event.notify_all()

            # Throttle OpenCV decode + ArUco + ROS publish to ~6.5 Hz (saves 2 full CPU cores; FPV stays 30 FPS!)
            if (now - self._last_vision_ts) >= 0.15:
                self._last_vision_ts = now
                self.pending_raw_jpg = jpg_bytes
                self.vision_event.notify()

            return {
                "ok": True,
                "fps": round(self.fps, 1),
                "frames": self.frame_count,
                "detected": self.dock_marker is not None,
                "dock": self.dock_marker,
                "markers": self.last_markers,
            }

    def _vision_loop(self):
        while True:
            with self.vision_event:
                while self.pending_raw_jpg is None:
                    self.vision_event.wait(timeout=1.0)
                raw = self.pending_raw_jpg
                self.pending_raw_jpg = None
            try:
                self._run_vision(raw)
            except Exception:
                pass

    def _run_vision(self, jpg_bytes: bytes):
        arr = np.frombuffer(jpg_bytes, dtype=np.uint8)
        frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if frame is None:
            return

        h, w = frame.shape[:2]
        # Approximate OnePlus Nord main rear lens (~78 deg HFOV -> fx = 0.81 * w)
        f = 0.81 * float(w)
        cam_mtx = np.array([[f, 0.0, w / 2.0], [0.0, f, h / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist_coeffs = np.zeros((4, 1), dtype=np.float64)

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self._detect_markers(gray)

        markers_out = []
        dock_info = None
        annotated_jpg = None

        if ids is not None and len(ids) > 0:
            annotated = frame.copy()
            cv2.aruco.drawDetectedMarkers(annotated, corners, ids)
            rvecs, tvecs = self._estimate_pose(corners, cam_mtx, dist_coeffs)

            for idx, marker_id_arr in enumerate(ids):
                mid = int(marker_id_arr[0])
                rvec = rvecs[idx]
                tvec = tvecs[idx]
                tx, ty, tz = float(tvec[0][0]), float(tvec[1][0]), float(tvec[2][0])
                dist_m = math.sqrt(tx * tx + ty * ty + tz * tz)

                R, _ = cv2.Rodrigues(rvec)
                yaw_deg = math.degrees(math.atan2(R[0, 2], R[2, 2]))
                qx, qy, qz, qw = rotmat_to_quat(R)

                if hasattr(cv2, "drawFrameAxes"):
                    cv2.drawFrameAxes(annotated, cam_mtx, dist_coeffs, rvec, tvec, MARKER_SIZE_M * 0.6)

                c_pt = tuple(corners[idx][0][0].astype(int))
                label = f"ID {mid}: {dist_m*100:.1f}cm X:{tx*100:+.1f}cm Yaw:{yaw_deg:+.1f}d"
                cv2.putText(
                    annotated, label, (max(8, c_pt[0] - 10), max(24, c_pt[1] - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 120), 2, cv2.LINE_AA
                )

                m_dict = {
                    "id": mid,
                    "dist_m": round(dist_m, 4),
                    "x_m": round(tx, 4),
                    "y_m": round(ty, 4),
                    "z_m": round(tz, 4),
                    "yaw_deg": round(yaw_deg, 2),
                }
                markers_out.append(m_dict)
                if mid == DOCK_MARKER_ID:
                    dock_info = m_dict
                    if self.ros_node is not None:
                        self.ros_node.publish_aruco_pose(tx, ty, tz, qx, qy, qz, qw)

            ok, enc = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            if ok:
                annotated_jpg = enc.tobytes()

        # Also draw live YOLOv8n AI bounding boxes + metric distances on FPV when present!
        with self.lock:
            ai_dets = list(self.last_ai_dets) if (time.time() - self.last_ai_ts < 3.5) else []
        if ai_dets:
            canvas = annotated if (ids is not None and len(ids) > 0) else frame.copy()
            for det in ai_dets:
                bx1, by1, bx2, by2 = det["box"]
                p1 = (int(bx1 * w), int(by1 * h))
                p2 = (int(bx2 * w), int(by2 * h))
                lbl = det["label"]
                d_str = f" {det['dist_m']:.2f}m" if det.get("dist_m") else ""
                col = (0, 165, 255) if lbl in ("chair", "dining table", "couch", "bed", "person") else (50, 220, 120)
                cv2.rectangle(canvas, p1, p2, col, 2)
                cv2.putText(
                    canvas, f"{lbl}{d_str}", (p1[0], max(16, p1[1] - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv2.LINE_AA
                )
            ok, enc = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            if ok:
                annotated_jpg = enc.tobytes()

        if self.ros_node is not None:
            self.ros_node.publish_image(frame)

        with self.lock:
            self.last_markers = markers_out
            self.dock_marker = dock_info
            if annotated_jpg is not None:
                self.latest_stream_jpg = annotated_jpg
                self.frame_event.notify_all()


if HAS_ROS2:
    class RamuCameraROSNode(Node):
        def __init__(self):
            super().__init__("ramu_phone_camera")
            self.img_pub = self.create_publisher(Image, "/camera/image_raw", 10)
            self.pose_pub = self.create_publisher(PoseStamped, "/dock/aruco_pose", 10)
            self.raw_cmd_pub = self.create_publisher(String, "/ramu/raw_cmd", 10)
            self.nav_cmd_pub = self.create_publisher(String, "/ramu/nav_cmd", 10)
            self.telem_lock = threading.Lock()
            self.latest_telem = {}
            self.latest_telem_ts = 0.0
            self.latest_map_meta = {"nav_state": "IDLE"}
            self.last_img_pub_ts = 0.0
            self.create_subscription(String, "/ramu/telemetry_json", self._on_telem, 10)
            self.create_subscription(String, "/ramu/map_meta", self._on_map_meta, 10)
            self.create_subscription(String, "/ramu/ai_detections", self._on_ai_dets, 5)
            self.vision_state = None
            self.get_logger().info(
                f"Ramu Vision + Command Center ROS 2 Node ready! Topics: /camera/image_raw, /dock/aruco_pose, /ramu/raw_cmd, /ramu/nav_cmd "
                f"(DICT_4X4_50 ID={DOCK_MARKER_ID}, size={MARKER_SIZE_M*1000:.0f}mm)"
            )

        def _on_ai_dets(self, msg: String):
            try:
                dets = json.loads(msg.data)
                if self.vision_state is not None:
                    with self.vision_state.lock:
                        self.vision_state.last_ai_dets = dets
                        self.vision_state.last_ai_ts = time.time()
            except Exception:
                pass

        def _on_map_meta(self, msg: String):
            try:
                d = json.loads(msg.data)
                with self.telem_lock:
                    self.latest_map_meta = d
            except Exception:
                pass

        def send_nav_cmd(self, payload: dict):
            m = String()
            m.data = json.dumps(payload)
            self.nav_cmd_pub.publish(m)

        def _on_telem(self, msg: String):
            try:
                d = json.loads(msg.data)
                with self.telem_lock:
                    self.latest_telem = d
                    self.latest_telem_ts = time.time()
            except Exception:
                pass

        def get_robot_telemetry(self) -> dict:
            with self.telem_lock:
                age = round(time.time() - self.latest_telem_ts, 2) if self.latest_telem_ts else None
                out = dict(self.latest_telem)
                out["age_s"] = age
                out["nav"] = dict(self.latest_map_meta)
                return out

        def send_raw_cmd(self, cmd: str):
            m = String()
            m.data = cmd
            self.raw_cmd_pub.publish(m)

        def publish_image(self, bgr_frame):
            now = time.time()
            if now - self.last_img_pub_ts < 0.15:  # ~6.5 Hz to ROS 2 (zero DDS backlog; FPV stays 30 FPS!)
                return
            self.last_img_pub_ts = now
            msg = Image()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "camera_optical_frame"
            msg.height, msg.width = bgr_frame.shape[:2]
            msg.encoding = "bgr8"
            msg.is_bigendian = False
            msg.step = msg.width * 3
            msg.data = bgr_frame.tobytes()
            self.img_pub.publish(msg)

        def publish_aruco_pose(self, tx, ty, tz, qx, qy, qz, qw):
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "camera_optical_frame"
            msg.pose.position.x = tx
            msg.pose.position.y = ty
            msg.pose.position.z = tz
            msg.pose.orientation.x = qx
            msg.pose.orientation.y = qy
            msg.pose.orientation.z = qz
            msg.pose.orientation.w = qw
            self.pose_pub.publish(msg)


PHONE_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Ramu Phone Camera</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0b0f17; color: #e6edf3; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; padding: 14px; }
  h1 { font-size: 1.15rem; margin-bottom: 4px; display: flex; align-items: center; gap: 8px; }
  .sub { font-size: 0.78rem; color: #8b949e; margin-bottom: 12px; }
  .card { background: #161b22; border: 1px solid #30363d; border-radius: 12px; padding: 12px; margin-bottom: 12px; }
  video { width: 100%; border-radius: 10px; background: #000; display: block; max-height: 44vh; object-fit: cover; }
  canvas { display: none; }
  .row { display: flex; gap: 8px; flex-wrap: wrap; margin-top: 10px; }
  button, select {
    flex: 1; min-width: 110px; padding: 12px 10px; border-radius: 10px; border: 1px solid #30363d;
    font-size: 0.92rem; font-weight: 600; cursor: pointer; background: #21262d; color: #e6edf3;
  }
  button.primary { background: #238636; border-color: #2ea043; color: #fff; }
  button.stop { background: #da3633; border-color: #f85149; color: #fff; }
  .status { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 0.85rem; line-height: 1.5; }
  .badge { display: inline-block; padding: 2px 8px; border-radius: 999px; font-size: 0.75rem; font-weight: 700; }
  .ok { background: #1f6feb33; color: #58a6ff; border: 1px solid #1f6feb; }
  .lock { background: #23863644; color: #3fb950; border: 1px solid #2ea043; }
  .warn { background: #9e6a0344; color: #d29922; border: 1px solid #bb8009; }
  #blackout {
    display: none; position: fixed; inset: 0; background: #000; z-index: 999;
    color: #30363d; font-size: 0.85rem; align-items: center; justify-content: center; flex-direction: column; gap: 10px;
  }
</style>
</head>
<body>
  <h1>📷 Ramu Vision Streamer</h1>
  <div class="sub">100% Ad-Free · Direct to Ubuntu ROS 2 (192.168.1.21) · ArUco DICT_4X4_50</div>

  <div class="card">
    <video id="vid" playsinline autoplay muted></video>
    <canvas id="cvs"></canvas>
    <div class="row">
      <button id="btnStart" class="primary" onclick="toggleStream()">▶ Start Camera</button>
      <button onclick="setBlackout(true)">🌙 OLED Black</button>
    </div>
    <div class="row">
      <select id="resSel">
        <option value="320x240">320 × 240 (Max Speed · 25+ FPS)</option>
        <option value="480x360" selected>480 × 360 (Fast FPV · 20 FPS)</option>
        <option value="640x480">640 × 480 (Sharp ArUco)</option>
        <option value="1280x720">1280 × 720 (HD · Far ArUco)</option>
      </select>
      <select id="qualSel">
        <option value="0.45">JPEG 45% (Fastest)</option>
        <option value="0.55" selected>JPEG 55% (Fast)</option>
        <option value="0.72">JPEG 72% (Sharp)</option>
      </select>
    </div>
  </div>

  <div class="card status">
    <div>Stream: <span id="stStream" class="badge warn">STOPPED</span> &nbsp; <span id="stFps">0.0 FPS</span></div>
    <div style="margin-top:6px;">Dock ArUco ID 0: <span id="stAruco" class="badge warn">WAITING</span></div>
    <div id="stPose" style="margin-top:6px; color:#8b949e;">Point rear camera at ArUco ID 0 tile...</div>
  </div>

  <div id="blackout" onclick="setBlackout(false)">
    <div>🌙 OLED Battery Saver Active (Camera Streaming)</div>
    <div id="boInfo" style="color:#484f58;">Tap anywhere to wake screen</div>
  </div>

<script>
let streaming = false;
let mediaStream = null;
let wakeLock = null;
const vid = document.getElementById('vid');
const cvs = document.getElementById('cvs');
const ctx = cvs.getContext('2d');

async function requestWakeLock() {
  try {
    if ('wakeLock' in navigator) {
      wakeLock = await navigator.wakeLock.request('screen');
    }
  } catch (e) {}
}

function setBlackout(on) {
  document.getElementById('blackout').style.display = on ? 'flex' : 'none';
}

async function toggleStream() {
  if (streaming) {
    streaming = false;
    if (mediaStream) { mediaStream.getTracks().forEach(t => t.stop()); mediaStream = null; }
    if (wakeLock) { try { await wakeLock.release(); } catch(e){} wakeLock = null; }
    document.getElementById('btnStart').textContent = '▶ Start Camera';
    document.getElementById('btnStart').className = 'primary';
    document.getElementById('stStream').textContent = 'STOPPED';
    document.getElementById('stStream').className = 'badge warn';
    return;
  }

  const [w, h] = document.getElementById('resSel').value.split('x').map(Number);
  try {
    mediaStream = await navigator.mediaDevices.getUserMedia({
      video: { facingMode: { ideal: 'environment' }, width: { ideal: w }, height: { ideal: h }, frameRate: { ideal: 30 } },
      audio: false
    });
    vid.srcObject = mediaStream;
    await vid.play();
    await requestWakeLock();
    streaming = true;
    document.getElementById('btnStart').textContent = '⏹ Stop Camera';
    document.getElementById('btnStart').className = 'stop';
    document.getElementById('stStream').textContent = 'LIVE';
    document.getElementById('stStream').className = 'badge ok';
    pumpFrames(w, h);
  } catch (err) {
    alert('Camera error: ' + err.message);
  }
}

async function pumpFrames(targetW, targetH) {
  let inFlight = 0;
  while (streaming) {
    if (vid.readyState >= 2 && vid.videoWidth > 0 && inFlight < 2) {
      // Scale canvas to target resolution even if camera sensor outputs 640x480
      const scale = Math.min(1.0, Math.max(targetW, targetH) / Math.max(vid.videoWidth, vid.videoHeight));
      cvs.width = Math.round(vid.videoWidth * scale);
      cvs.height = Math.round(vid.videoHeight * scale);
      ctx.drawImage(vid, 0, 0, cvs.width, cvs.height);
      const q = parseFloat(document.getElementById('qualSel').value);
      const blob = await new Promise(r => cvs.toBlob(r, 'image/jpeg', q));
      if (blob && streaming) {
        inFlight++;
        fetch('/frame', {
          method: 'POST',
          headers: { 'Content-Type': 'image/jpeg' },
          body: blob
        }).then(async (resp) => {
          if (resp.ok) {
            const data = await resp.json();
            document.getElementById('stFps').textContent = data.fps.toFixed(1) + ' FPS';
            if (data.dock) {
              const d = data.dock;
              document.getElementById('stAruco').textContent = 'LOCKED';
              document.getElementById('stAruco').className = 'badge lock';
              const txt = `Dist: ${(d.dist_m*100).toFixed(1)} cm | X: ${(d.x_m*100).toFixed(1)} cm | Yaw: ${d.yaw_deg.toFixed(1)}°`;
              document.getElementById('stPose').textContent = txt;
              document.getElementById('boInfo').textContent = `${data.fps.toFixed(1)} FPS · ${txt}`;
            } else {
              document.getElementById('stAruco').textContent = 'SEARCHING';
              document.getElementById('stAruco').className = 'badge warn';
              document.getElementById('stPose').textContent =
                data.markers.length ? ('Other IDs: ' + data.markers.map(m => m.id).join(', ')) : 'No ArUco marker in view';
              document.getElementById('boInfo').textContent = `${data.fps.toFixed(1)} FPS · Streaming (tap to wake)`;
            }
          }
        }).catch(() => {}).finally(() => { inFlight--; });
      }
      await new Promise(r => setTimeout(r, 10));
    } else {
      await new Promise(r => setTimeout(r, 15));
    }
  }
}
</script>
</body>
</html>
"""

VIEW_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Ramu Live ArUco View</title>
<style>
  body { background: #0b0f17; color: #e6edf3; font-family: -apple-system, sans-serif; padding: 16px; text-align: center; }
  img { max-width: 96vw; max-height: 78vh; border-radius: 12px; border: 1px solid #30363d; background: #000; }
  .meta { margin-top: 10px; font-family: monospace; color: #8b949e; }
</style>
</head>
<body>
  <h2>🤖 Ramu Live Camera + OpenCV ArUco Feed</h2>
  <img src="/preview.mjpg" alt="Waiting for OnePlus Nord to press Start Camera...">
  <div class="meta" id="meta">Open https://192.168.1.21:8443/ on your OnePlus Nord and tap Start Camera</div>
  <script>
    setInterval(async () => {
      try {
        const r = await fetch('/status');
        const d = await r.json();
        document.getElementById('meta').textContent =
          `FPS: ${d.fps} | Frames: ${d.frames} | Dock ID 0: ` +
          (d.dock ? `LOCKED (${(d.dock.dist_m*100).toFixed(1)} cm, X ${(d.dock.x_m*100).toFixed(1)} cm, Yaw ${d.dock.yaw_deg}°)` : 'Not in view');
      } catch(e) {}
    }, 500);
  </script>
</body>
</html>
"""


CONTROL_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Ramu Ubuntu Command Center</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: system-ui, -apple-system, sans-serif; background: #0b1120; color: #f1f5f9; padding: 12px; }
  .wrap { max-width: 920px; margin: 0 auto; }
  h2 { font-size: 1.2rem; display: flex; align-items: center; justify-content: space-between; flex-wrap: wrap; gap: 8px; margin-bottom: 4px; }
  .sub { color: #94a3b8; font-size: 12px; margin-bottom: 12px; }
  .cols { display: grid; grid-template-columns: 1.15fr 0.85fr; gap: 12px; align-items: start; }
  @media (max-width: 720px) { .cols { grid-template-columns: 1fr; } }
  .card { background: #162032; border: 1px solid #293548; border-radius: 12px; padding: 12px; margin-bottom: 10px; }
  .cambox { background: #020617; border: 1px solid #334155; border-radius: 10px; overflow: hidden; }
  .cambox img { width: 100%; display: block; max-height: 300px; object-fit: contain; background: #000; }
  .cambar { display: flex; justify-content: space-between; align-items: center; padding: 6px 10px; background: #1e293b; font-family: monospace; font-size: 12px; color: #cbd5e1; }
  .grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin: 8px 0; }
  button { padding: 13px 8px; border: none; border-radius: 10px; font-size: 14px; font-weight: 700; cursor: pointer; color: #fff; background: #059669; }
  button:active { transform: scale(0.97); }
  .stop { background: #dc2626; width: 100%; padding: 13px; font-size: 16px; margin-bottom: 8px; }
  .util { background: #475569; padding: 7px 11px; font-size: 12px; border-radius: 8px; }
  .mono { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 12.5px; line-height: 1.6; }
  .pill { display: inline-block; padding: 2px 8px; border-radius: 999px; font-size: 11px; font-weight: 700; font-family: monospace; }
  .ok { background: #064e3b; color: #34d399; border: 1px solid #10b981; }
  .warn { background: #78350f; color: #fbbf24; border: 1px solid #f59e0b; }
  .err { background: #7f1d1d; color: #f87171; border: 1px solid #ef4444; }
  svg text { font-family: ui-monospace, monospace; }
</style>
</head>
<body>
<div class="wrap">
  <h2>
    <span>🤖 Ramu Ubuntu ROS 2 Command Center</span>
    <span id="linkBadge" class="pill warn">CONNECTING...</span>
  </h2>
  <div class="sub">Hosted on Ubuntu (192.168.1.21) · Zero ESP32 HTTP Load · ROS 2 UDP (:3334/:3335) · Keys: W/A/S/D, Q/E, Space=STOP</div>

  <div class="cols">
    <!-- Left Column: Live FPV + Drive Controls -->
    <div>
      <div class="cambox" style="margin-bottom:10px;">
        <img id="cam" src="/preview.mjpg" alt="Waiting for OnePlus Nord (https://192.168.1.21:8443/)">
        <div class="cambar">
          <span id="camst">Cam: waiting for phone...</span>
          <button class="util" onclick="reloadCam()">↻ Reload</button>
        </div>
      </div>

      <div class="card">
        <button class="stop" onclick="cmd('S')">🛑 EMERGENCY STOP (Space)</button>
        <div class="grid">
          <button onclick="go(0,0,0.8)">↺ CCW (Q)</button>
          <button onclick="go(s(),0,0)">⬆ FWD (W)</button>
          <button onclick="go(0,0,-0.8)">↻ CW (E)</button>
          <button onclick="go(0,s(),0)">⬅ LEFT (A)</button>
          <button onclick="go(-s(),0,0)">⬇ BACK (S)</button>
          <button onclick="go(0,-s(),0)">➡ RIGHT (D)</button>
        </div>
        <div style="margin-top:8px;display:flex;gap:8px;align-items:center;flex-wrap:wrap;font-size:13px;">
          Speed: <input id="spd" type="range" min="10" max="40" value="22" oninput="document.getElementById('sv').textContent=(this.value/100).toFixed(2)">
          <b id="sv">0.22</b> m/s
          <button class="util" onclick="cmd('Z')">Zero Odom</button>
          <button id="gbtn" class="util" onclick="toggleGuard()">Guard: OFF</button>
        </div>
      </div>
    </div>

    <!-- Right Column: Live 2D Sensor Radar + Telemetry -->
    <div>
      <div class="card">
        <div style="font-weight:700;font-size:13px;color:#38bdf8;margin-bottom:6px;">📡 Live 9-Sensor Radar Ring</div>
        <svg viewBox="0 0 280 210" style="width:100%;max-height:205px;display:block;background:#0b1120;border-radius:8px;border:1px solid #293548;">
          <!-- Robot Body -->
          <rect x="112" y="88" width="56" height="68" rx="8" fill="#1e293b" stroke="#64748b" stroke-width="1.5"/>
          <text x="140" y="126" text-anchor="middle" fill="#94a3b8" font-size="11" font-weight="700">RAMU</text>
          <!-- Bumper Bar -->
          <rect id="rBmp" x="108" y="80" width="64" height="6" rx="3" fill="#10b981"/>
          <!-- 5 Perimeter Beams -->
          <line id="bUS" x1="140" y1="80" x2="140" y2="26" stroke="#38bdf8" stroke-width="3" stroke-linecap="round"/>
          <line id="bFL" x1="118" y1="84" x2="86" y2="34" stroke="#a78bfa" stroke-width="3" stroke-linecap="round"/>
          <line id="bFR" x1="162" y1="84" x2="194" y2="34" stroke="#a78bfa" stroke-width="3" stroke-linecap="round"/>
          <line id="bSL" x1="112" y1="120" x2="40" y2="120" stroke="#a78bfa" stroke-width="3" stroke-linecap="round"/>
          <line id="bSR" x1="168" y1="120" x2="240" y2="120" stroke="#a78bfa" stroke-width="3" stroke-linecap="round"/>
          <!-- Labels -->
          <text id="lUS" x="140" y="18" text-anchor="middle" fill="#38bdf8" font-size="11" font-weight="700">US: -</text>
          <text id="lFL" x="62" y="34" text-anchor="middle" fill="#c4b5fd" font-size="11" font-weight="700">FL: -</text>
          <text id="lFR" x="218" y="34" text-anchor="middle" fill="#c4b5fd" font-size="11" font-weight="700">FR: -</text>
          <text id="lSL" x="44" y="110" text-anchor="middle" fill="#c4b5fd" font-size="11" font-weight="700">SL: -</text>
          <text id="lSR" x="236" y="110" text-anchor="middle" fill="#c4b5fd" font-size="11" font-weight="700">SR: -</text>
          <!-- Cliff Badges -->
          <text id="lCL" x="68" y="192" text-anchor="middle" fill="#34d399" font-size="11" font-weight="700">Cliff-L: -</text>
          <text id="lCR" x="212" y="192" text-anchor="middle" fill="#34d399" font-size="11" font-weight="700">Cliff-R: -</text>
        </svg>
      </div>

      <div class="card mono">
        <div>Status: <b id="st">-</b> &nbsp;|&nbsp; IMU: <b id="im">-</b></div>
        <div>Odom: x=<b id="ox">0.00</b>m &nbsp; y=<b id="oy">0.00</b>m &nbsp; yaw=<b id="oth">0.0</b>°</div>
        <div>Vel:  vx=<b id="vx">0.00</b> &nbsp; vy=<b id="vy">0.00</b> &nbsp; wz=<b id="wz">0.00</b></div>
        <div>Enc:  M1=<b id="e1">0</b> &nbsp; M2=<b id="e2">0</b> &nbsp; M3=<b id="e3">0</b></div>
        <div>Bumper: <b id="bmp">-</b> &nbsp;|&nbsp; Safety Guard: <b id="grd">OFF</b></div>
      </div>
    </div>
  </div>

  <!-- Full-Width Live 2D Home Map + Click-to-Navigate Autonomous Panel -->
  <div class="card" style="margin-top:2px;">
    <div style="display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px;margin-bottom:8px;">
      <div>
        <span style="font-weight:700;font-size:14px;color:#38bdf8;">🗺️ Live 2D Home Map (10m × 10m · Click Anywhere for Autonomous Nav!)</span>
        <span id="navBadge" class="pill ok" style="margin-left:8px;">IDLE</span>
      </div>
      <div style="display:flex;gap:6px;flex-wrap:wrap;">
        <button class="util" style="background:#0d9488;" onclick="navCmd({cmd:'scan360'})">🔄 360° Scan</button>
        <button class="util" style="background:#7c3aed;" onclick="navCmd({cmd:'explore'})">🧭 Auto-Explore</button>
        <button class="util" style="background:#0284c7;" onclick="navCmd({cmd:'save'})">💾 Save Map</button>
        <button class="util" onclick="navCmd({cmd:'clear'})">🧹 Clear Map</button>
        <button class="util" style="background:#b91c1c;" onclick="navCmd({cmd:'stop'});cmd('S');">⏹ Cancel Nav</button>
      </div>
    </div>
    <div style="display:flex;gap:12px;flex-wrap:wrap;align-items:flex-start;">
      <img id="mapImg" src="/map.png" onclick="clickMap(event)" title="Click anywhere on the map to navigate autonomously!"
           style="width:360px;max-width:100%;aspect-ratio:1/1;border-radius:10px;border:1px solid #334155;cursor:crosshair;background:#162032;" />
      <div class="mono" style="flex:1;min-width:220px;color:#cbd5e1;font-size:12px;">
        <div style="font-weight:700;color:#f1f5f9;margin-bottom:4px;">Legend (Virtual-LiDAR + Official slam_toolbox + Nav2 MPPI):</div>
        <div>⬜ <b>White</b> = Explored Free Floor</div>
        <div>🟥 <b>Red</b> = Straight Walls (Depth-Anything-V2 Metric + slam_toolbox Ceres!)</div>
        <div>🔵 <b>Cyan Dots</b> = Live 120-Ray 3D Virtual-LiDAR Hits (0.22–1.35 m height)</div>
        <div>🟢 <b>Green Circle + Arrow</b> = Ramu (51 cm footprint, SLAM-locked pose)</div>
        <div>🟡 <b>Gold Line</b> = Official Nav2 Holonomic MPPI Path</div>
        <div>🟨 <b>Yellow Box</b> = Wall Dock ArUco ID 0 Landmark</div>
        <div style="margin-top:8px;color:#94a3b8;">Tip: Click <b>🔄 360° Scan</b> for a crisp zero-blur room sweep, or <b>🧭 Auto-Explore</b> for autonomous multi-room mapping!</div>
      </div>
    </div>
  </div>
</div>
<script>
let guardOn = false;
function s(){ return document.getElementById('spd').value / 100.0; }
function reloadCam(){ document.getElementById('cam').src = '/preview.mjpg?t=' + Date.now(); }
async function go(vx,vy,wz){ await navCmd({cmd:'stop'}); await fetch(`/api/vel?vx=${vx}&vy=${vy}&wz=${wz}`); }
async function cmd(c){ if(c==='S') await navCmd({cmd:'stop'}); await fetch(`/api/cmd?c=${encodeURIComponent(c)}`); }
async function navCmd(obj){ await fetch('/api/nav', {method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify(obj)}); }
function clickMap(ev){
  const el = ev.target;
  const r = el.getBoundingClientRect();
  const u = (ev.clientX - r.left) / r.width;
  const v = (ev.clientY - r.top) / r.height;
  const wx = (u * 10.0) - 5.0;
  const wy = 5.0 - (v * 10.0);
  navCmd({cmd:'goal', x: wx, y: wy});
}
setInterval(()=>{ document.getElementById('mapImg').src = '/map.png?t=' + Date.now(); }, 500);
async function toggleGuard(){ guardOn = !guardOn; await cmd('G ' + (guardOn ? 1 : 0)); }

function beamColor(mm, warnMm){
  if(mm < 0) return '#475569';
  if(mm < warnMm) return '#ef4444';
  if(mm < warnMm * 1.8) return '#f59e0b';
  return '#10b981';
}

async function poll(){
  try{
    const [rResp, cResp] = await Promise.all([fetch('/api/robot'), fetch('/status')]);
    const j = await rResp.json();
    const c = await cResp.json();

    const lb = document.getElementById('linkBadge');
    if(j.age_s !== null && j.age_s < 1.5){
      lb.textContent = 'ROS 2 LIVE (' + (j.st || 'OK') + ')';
      lb.className = 'pill ok';
    } else {
      lb.textContent = 'WAITING FOR ESP32 UDP';
      lb.className = 'pill warn';
    }

    if(j.x !== undefined){
      document.getElementById('st').textContent = j.st || 'OK';
      document.getElementById('im').textContent = j.imu ? 'OK ('+(j.th*57.2958).toFixed(1)+'°)' : 'OFF';
      document.getElementById('ox').textContent = j.x.toFixed(2);
      document.getElementById('oy').textContent = j.y.toFixed(2);
      document.getElementById('oth').textContent = (j.th*57.2958).toFixed(1);
      document.getElementById('vx').textContent = j.vx.toFixed(2);
      document.getElementById('vy').textContent = j.vy.toFixed(2);
      document.getElementById('wz').textContent = j.wz.toFixed(2);
      if(j.e){
        document.getElementById('e1').textContent = j.e[0];
        document.getElementById('e2').textContent = j.e[1];
        document.getElementById('e3').textContent = j.e[2];
      }
      const bEl = document.getElementById('bmp');
      bEl.textContent = j.bmp ? '🛑 HIT!' : 'OK';
      bEl.style.color = j.bmp ? '#f87171' : '#34d399';
      document.getElementById('rBmp').setAttribute('fill', j.bmp ? '#ef4444' : '#10b981');

      guardOn = !!j.guard;
      document.getElementById('grd').textContent = guardOn ? 'ON (Braking Active)' : 'OFF';
      document.getElementById('grd').style.color = guardOn ? '#34d399' : '#94a3b8';
      const gb = document.getElementById('gbtn');
      gb.textContent = 'Guard: ' + (guardOn ? 'ON' : 'OFF');
      gb.style.background = guardOn ? '#059669' : '#475569';

      const tof = j.tof || [-1,-1,-1,-1,-1,-1];
      const usMm = j.us > 0 ? Math.round(j.us * 10) : -1;
      document.getElementById('lUS').textContent = j.us > 0 ? 'US: '+j.us.toFixed(0)+'cm' : 'US: ---';
      document.getElementById('lFL').textContent = tof[0] >= 0 ? 'FL: '+tof[0]+'mm' : 'FL: OFF';
      document.getElementById('lFR').textContent = tof[1] >= 0 ? 'FR: '+tof[1]+'mm' : 'FR: OFF';
      document.getElementById('lSL').textContent = tof[2] >= 0 ? 'SL: '+tof[2]+'mm' : 'SL: OFF';
      document.getElementById('lSR').textContent = tof[3] >= 0 ? 'SR: '+tof[3]+'mm' : 'SR: OFF';
      document.getElementById('lCL').textContent = tof[4] >= 0 ? 'Cliff-L: '+tof[4]+'mm' : 'Cliff-L: OFF';
      document.getElementById('lCR').textContent = tof[5] >= 0 ? 'Cliff-R: '+tof[5]+'mm' : 'Cliff-R: OFF';
      document.getElementById('lCL').setAttribute('fill', tof[4] > 180 ? '#ef4444' : '#34d399');
      document.getElementById('lCR').setAttribute('fill', tof[5] > 180 ? '#ef4444' : '#34d399');

      document.getElementById('bUS').setAttribute('stroke', beamColor(usMm, 200));
      document.getElementById('bFL').setAttribute('stroke', beamColor(tof[0], 200));
      document.getElementById('bFR').setAttribute('stroke', beamColor(tof[1], 200));
      document.getElementById('bSL').setAttribute('stroke', beamColor(tof[2], 160));
      document.getElementById('bSR').setAttribute('stroke', beamColor(tof[3], 160));
      if(j.nav){
        const nb = document.getElementById('navBadge');
        nb.textContent = j.nav.nav_state || 'IDLE';
        nb.className = 'pill ' + (j.nav.nav_state === 'NAVIGATING' ? 'warn' : (j.nav.nav_state === 'GOAL_REACHED' || j.nav.nav_state === 'IDLE' ? 'ok' : 'err'));
      }
    }

    const d = c.dock;
    document.getElementById('camst').textContent = d
      ? `ArUco ID0: ${(d.dist_m*100).toFixed(0)}cm X:${(d.x_m*100).toFixed(0)}cm Yaw:${d.yaw_deg.toFixed(0)}° (${c.fps}fps)`
      : `Cam: ${c.fps} FPS · No ArUco`;
  }catch(e){}
}

document.addEventListener('keydown', (e)=>{
  if(e.repeat) return;
  const k = e.key.toLowerCase();
  if(k==='w') go(s(),0,0);
  else if(k==='s') go(-s(),0,0);
  else if(k==='a') go(0,s(),0);
  else if(k==='d') go(0,-s(),0);
  else if(k==='q') go(0,0,0.8);
  else if(k==='e') go(0,0,-0.8);
  else if(k===' ') { e.preventDefault(); cmd('S'); }
});
setInterval(poll, 200); poll();
</script>
</body>
</html>
"""


def make_handler(state: CameraVisionState):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):
            pass  # keep journald clean

        def _send_bytes(self, code: int, ctype: str, body: bytes):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)
            if path == "/":
                self._send_bytes(200, "text/html; charset=utf-8", PHONE_HTML.encode("utf-8"))
            elif path == "/control":
                self._send_bytes(200, "text/html; charset=utf-8", CONTROL_HTML.encode("utf-8"))
            elif path == "/view":
                self._send_bytes(200, "text/html; charset=utf-8", VIEW_HTML.encode("utf-8"))
            elif path == "/api/robot":
                data = state.ros_node.get_robot_telemetry() if state.ros_node is not None else {"age_s": None}
                self._send_bytes(200, "application/json", json.dumps(data).encode("utf-8"))
            elif path == "/api/vel":
                vx = float(qs.get("vx", ["0"])[0])
                vy = float(qs.get("vy", ["0"])[0])
                wz = float(qs.get("wz", ["0"])[0])
                if state.ros_node is not None:
                    state.ros_node.send_raw_cmd(f"W {vx:.3f} {vy:.3f} {wz:.3f}")
                self._send_bytes(200, "text/plain", b"OK")
            elif path == "/api/cmd":
                c = qs.get("c", ["S"])[0]
                if state.ros_node is not None:
                    state.ros_node.send_raw_cmd(c)
                self._send_bytes(200, "text/plain", b"OK")
            elif path == "/map.png":
                if os.path.exists("/tmp/ramu_live_map.png"):
                    with open("/tmp/ramu_live_map.png", "rb") as f:
                        self._send_bytes(200, "image/png", f.read())
                else:
                    self._send_bytes(404, "text/plain", b"Map initializing")
            elif path == "/status":
                with state.lock:
                    payload = {
                        "fps": round(state.fps, 1),
                        "frames": state.frame_count,
                        "age_s": round(time.time() - state.last_frame_ts, 2) if state.last_frame_ts else None,
                        "dock": state.dock_marker,
                        "markers": state.last_markers,
                    }
                self._send_bytes(200, "application/json", json.dumps(payload).encode("utf-8"))
            elif self.path == "/preview.mjpg" or self.path.startswith("/preview.mjpg?"):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                try:
                    with state.lock:
                        first_jpg = state.latest_stream_jpg
                    if first_jpg:
                        part = (
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(first_jpg)).encode("ascii")
                            + b"\r\n\r\n"
                            + first_jpg
                            + b"\r\n"
                        )
                        self.wfile.write(part)
                        self.wfile.flush()
                    while True:
                        with state.frame_event:
                            state.frame_event.wait(timeout=1.0)
                            jpg = state.latest_stream_jpg
                        if jpg:
                            part = (
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode("ascii")
                                + b"\r\n\r\n"
                                + jpg
                                + b"\r\n"
                            )
                            self.wfile.write(part)
                            self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, ssl.SSLError):
                    pass
            else:
                self._send_bytes(404, "text/plain", b"Not Found")

        def do_POST(self):
            if self.path == "/frame":
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0 or length > 5_000_000:
                    self._send_bytes(400, "application/json", b'{"ok":false,"error":"bad_length"}')
                    return
                raw = self.rfile.read(length)
                res = state.ingest_jpeg(raw)
                self._send_bytes(200, "application/json", json.dumps(res).encode("utf-8"))
            elif self.path == "/api/nav":
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if 0 < length < 10000 else b"{}"
                try:
                    payload = json.loads(raw.decode("utf-8"))
                    if state.ros_node is not None:
                        state.ros_node.send_nav_cmd(payload)
                    self._send_bytes(200, "application/json", b'{"ok":true}')
                except Exception:
                    self._send_bytes(400, "application/json", b'{"ok":false}')
            else:
                self._send_bytes(404, "text/plain", b"Not Found")

    return Handler


def main():
    ros_node = None
    if HAS_ROS2:
        rclpy.init()
        ros_node = RamuCameraROSNode()
        ros_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
        ros_thread.start()

    state = CameraVisionState(ros_node=ros_node)
    if ros_node is not None:
        ros_node.vision_state = state
    cert_path, key_path = ensure_self_signed_cert(CERT_DIR)

    handler_cls = make_handler(state)
    ThreadingHTTPServer.allow_reuse_address = True

    # Plain HTTP preview server on :8080 for zero-cert-warning embedding in ESP32 Web UI
    http_preview = ThreadingHTTPServer((HOST, HTTP_PREVIEW_PORT), handler_cls)
    threading.Thread(target=http_preview.serve_forever, daemon=True).start()

    httpd = ThreadingHTTPServer((HOST, PORT), handler_cls)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(certfile=cert_path, keyfile=key_path)
    httpd.socket = ctx.wrap_socket(httpd.socket, server_side=True)

    print(
        f"[ramu_phone_camera] HTTPS phone app: https://192.168.1.21:{PORT}/ | "
        f"HTTP preview: http://192.168.1.21:{HTTP_PREVIEW_PORT}/preview.mjpg (ROS2={HAS_ROS2})",
        flush=True,
    )
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        http_preview.server_close()
        httpd.server_close()
        if ros_node is not None:
            ros_node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
