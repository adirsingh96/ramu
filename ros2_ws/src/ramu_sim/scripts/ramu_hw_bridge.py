#!/usr/bin/env python3
"""
Ramu Stage-1 — ROS 2 Humble <-> ESP32-S3 UDP Hardware Bridge
- Receives 20 Hz JSON telemetry from ESP32-S3 on UDP :3334 -> publishes:
    /odom                (nav_msgs/Odometry)
    /imu/data            (sensor_msgs/Imu)
    /sensors/scan        (sensor_msgs/LaserScan — 5-ray perimeter ring: SR, FR, US, FL, SL)
    /sensors/bumper      (std_msgs/Bool)
    /ramu/telemetry_json (std_msgs/String — full live JSON for Ubuntu Command Center)
    TF: odom -> base_footprint
- Subscribes to:
    /cmd_vel             (geometry_msgs/Twist) -> "V <vx> <vy> <wz>" (350 ms watchdog)
    /ramu/raw_cmd        (std_msgs/String)     -> raw UDP command ("W ...", "S", "Z", "G 1")
"""

import json
import math
import socket
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster


def yaw_to_quat(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class RamuHwBridge(Node):
    def __init__(self):
        super().__init__("ramu_hw_bridge")
        self.declare_parameter("esp_ip", "192.168.1.24")
        self.declare_parameter("telem_port", 3334)
        self.declare_parameter("cmd_port", 3335)

        self.esp_ip = self.get_parameter("esp_ip").value
        self.telem_port = int(self.get_parameter("telem_port").value)
        self.cmd_port = int(self.get_parameter("cmd_port").value)

        self.rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx_sock.bind(("0.0.0.0", self.telem_port))
        self.rx_sock.setblocking(False)

        self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self.scan_pub = self.create_publisher(LaserScan, "/sensors/scan", 10)
        self.bmp_pub = self.create_publisher(Bool, "/sensors/bumper", 10)
        self.telem_pub = self.create_publisher(String, "/ramu/telemetry_json", 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.cmd_sub = self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.raw_sub = self.create_subscription(String, "/ramu/raw_cmd", self.on_raw_cmd, 10)

        self.timer = self.create_timer(0.01, self.poll_udp)
        # Ping ESP32 on startup so it locks onto this Ubuntu server's IP
        self.tx_sock.sendto(b"S\n", (self.esp_ip, self.cmd_port))
        self.get_logger().info(
            f"Ramu HW Bridge ready: ESP32={self.esp_ip} (rx :{self.telem_port}, tx :{self.cmd_port})"
        )

    def on_cmd_vel(self, msg: Twist):
        pkt = f"V {msg.linear.x:.3f} {msg.linear.y:.3f} {msg.angular.z:.3f}\n".encode()
        self.tx_sock.sendto(pkt, (self.esp_ip, self.cmd_port))

    def on_raw_cmd(self, msg: String):
        line = msg.data.strip()
        if line:
            self.tx_sock.sendto((line + "\n").encode(), (self.esp_ip, self.cmd_port))

    def _to_range_m(self, val_mm, offset_m=0.22):
        if val_mm is None or val_mm < 15 or val_mm >= 1990:
            return float("inf")
        return float(val_mm) * 0.001 + offset_m

    def poll_udp(self):
        while True:
            try:
                data, _ = self.rx_sock.recvfrom(1024)
            except BlockingIOError:
                break
            raw_str = data.decode("utf-8", errors="ignore").strip()
            try:
                j = json.loads(raw_str)
            except json.JSONDecodeError:
                continue

            now = self.get_clock().now().to_msg()
            x = float(j.get("x", 0.0))
            y = float(j.get("y", 0.0))
            th = float(j.get("th", 0.0))
            vx = float(j.get("vx", 0.0))
            vy = float(j.get("vy", 0.0))
            wz = float(j.get("wz", 0.0))
            gz = float(j.get("gz", 0.0))
            qx, qy, qz, qw = yaw_to_quat(th)

            # 1) Broadcast odom -> base_footprint TF
            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id = "odom"
            tf.child_frame_id = "base_footprint"
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = 0.0
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

            # 2) Publish /odom
            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = "odom"
            odom.child_frame_id = "base_footprint"
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = vx
            odom.twist.twist.linear.y = vy
            odom.twist.twist.angular.z = gz if j.get("imu", 0) else wz
            self.odom_pub.publish(odom)

            # 3) Publish /imu/data
            imu = Imu()
            imu.header.stamp = now
            imu.header.frame_id = "imu_link"
            imu.orientation.x = qx
            imu.orientation.y = qy
            imu.orientation.z = qz
            imu.orientation.w = qw
            imu.angular_velocity.z = gz
            self.imu_pub.publish(imu)

            # 4) Publish /sensors/bumper
            bmp_msg = Bool()
            bmp_msg.data = bool(j.get("bmp", 0))
            self.bmp_pub.publish(bmp_msg)

            # 5) Publish 5-ray perimeter LaserScan (-90, -60, -30, 0, +30, +60, +90 -> 7 slots @ 30 deg step)
            tof = j.get("tof", [-1, -1, -1, -1, -1, -1])
            us_cm = float(j.get("us", -1.0))
            us_m = (us_cm * 0.01 + 0.24) if (us_cm > 2.0 and us_cm < 195.0) else float("inf")
            if isinstance(tof, list) and len(tof) >= 4:
                scan = LaserScan()
                scan.header.stamp = now
                scan.header.frame_id = "base_footprint"
                scan.angle_min = -math.pi / 2.0
                scan.angle_max = math.pi / 2.0
                scan.angle_increment = math.radians(30.0)
                scan.range_min = 0.05
                scan.range_max = 2.20
                scan.ranges = [
                    self._to_range_m(tof[3], 0.19),   # -90 deg (Side-Right @ 320mm crossbar end = 19 cm from center!)
                    float("inf"),                     # -60 deg
                    self._to_range_m(tof[1], 0.24),   # -30 deg (Front-Right)
                    us_m,                             #   0 deg (HC-SR04 Front)
                    self._to_range_m(tof[0], 0.24),   # +30 deg (Front-Left)
                    float("inf"),                     # +60 deg
                    self._to_range_m(tof[2], 0.19),   # +90 deg (Side-Left @ 320mm crossbar end = 19 cm from center!)
                ]
                self.scan_pub.publish(scan)

            # 6) Publish full raw JSON for Ubuntu Command Center UI
            tmsg = String()
            tmsg.data = raw_str
            self.telem_pub.publish(tmsg)


def main():
    rclpy.init()
    node = RamuHwBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.tx_sock.sendto(b"S\n", (node.esp_ip, node.cmd_port))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
