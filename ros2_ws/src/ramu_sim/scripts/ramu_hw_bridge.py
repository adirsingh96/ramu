#!/usr/bin/env python3
"""
Ramu Stage-1 — ROS 2 Humble <-> ESP32-S3 UDP Hardware Bridge
- Receives 20 Hz JSON telemetry from ESP32-S3 on UDP :3334 -> publishes /odom, /imu/data, and odom->base_footprint TF
- Subscribes to /cmd_vel -> forwards "V <vx> <vy> <wz>" to ESP32-S3 on UDP :3335 (350 ms watchdog on ESP32)
"""

import json
import math
import socket
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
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
        self.tf_broadcaster = TransformBroadcaster(self)
        self.cmd_sub = self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)

        self.timer = self.create_timer(0.01, self.poll_udp)
        # Send a harmless zero-cmd ping on startup so ESP32 learns this server's IP immediately
        self.tx_sock.sendto(b"S\n", (self.esp_ip, self.cmd_port))
        self.get_logger().info(
            f"Ramu HW Bridge ready: ESP32={self.esp_ip} (rx :{self.telem_port}, tx :{self.cmd_port})"
        )

    def on_cmd_vel(self, msg: Twist):
        pkt = f"V {msg.linear.x:.3f} {msg.linear.y:.3f} {msg.angular.z:.3f}\n".encode()
        self.tx_sock.sendto(pkt, (self.esp_ip, self.cmd_port))

    def poll_udp(self):
        while True:
            try:
                data, _ = self.rx_sock.recvfrom(1024)
            except BlockingIOError:
                break
            try:
                j = json.loads(data.decode("utf-8", errors="ignore"))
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
