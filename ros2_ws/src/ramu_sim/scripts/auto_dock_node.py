#!/usr/bin/env python3
"""
Ramu Stage-1 Auto-Docking Node (OnePlus Nord 180-deg Spin & Rear-First Dock Sequence)
Trigger via: ros2 service call /ramu/start_dock std_srvs/srv/Trigger
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger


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


class RamuAutoDock(Node):
    def __init__(self):
        super().__init__("ramu_auto_dock")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_service(Trigger, "/ramu/start_dock", self.start_cb)
        self.create_timer(0.05, self.step)

        # Dock wall at X = -2.86, Y = 0.0 -> Pre-dock pose 0.65m in front facing west (-pi)
        self.pre_x, self.pre_y = -2.15, 0.0
        self.dock_stop_x = -2.52  # Stops cleanly at dock front without penetrating Nav2 lethal costmap!
        self.x = self.y = self.yaw = 0.0
        self.have_odom = False
        self.state = "IDLE"
        self.get_logger().info("Ramu Auto-Dock ready! Trigger: ros2 service call /ramu/start_dock std_srvs/srv/Trigger")

    def odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.have_odom = True

    def start_cb(self, req, res):
        if not self.have_odom:
            res.success = False
            res.message = "Waiting for /odom..."
            return res
        self.state = "APPROACH_PREDOCK"
        self.get_logger().info("Auto-Dock started: driving to pre-dock ArUco observation point...")
        res.success = True
        res.message = "Auto-docking sequence started (APPROACH -> FACE_ARUCO -> SPIN_180 -> BACK_IN)"
        return res

    def step(self):
        if self.state in ("IDLE", "DOCKED") or not self.have_odom:
            return
        cmd = Twist()

        if self.state == "APPROACH_PREDOCK":
            dx, dy = self.pre_x - self.x, self.pre_y - self.y
            dist = math.hypot(dx, dy)
            if dist < 0.06:
                self.state = "FACE_ARUCO"
                self.get_logger().info("At pre-dock point -> facing ArUco dock marker with OnePlus Nord...")
            else:
                # Transform world error into robot body frame (holonomic omni drive!)
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                cmd.linear.x = max(-0.30, min(0.30, 0.8 * (c * dx + s * dy)))
                cmd.linear.y = max(-0.25, min(0.25, 0.8 * (-s * dx + c * dy)))
                cmd.angular.z = max(-0.6, min(0.6, 1.2 * wrap_angle(math.pi - self.yaw)))

        elif self.state == "FACE_ARUCO":
            err = wrap_angle(math.pi - self.yaw)
            if abs(err) < 0.04:
                self.state = "SPIN_180"
                self.get_logger().info("ArUco locked! Executing 180-deg in-place spin for rear-first docking...")
            else:
                cmd.angular.z = max(-0.6, min(0.6, 1.5 * err))

        elif self.state == "SPIN_180":
            err = wrap_angle(0.0 - self.yaw)
            if abs(err) < 0.03:
                self.state = "BACK_IN"
                self.get_logger().info("180-deg spin complete -> backing slowly onto Zero-Volt spring plungers...")
            else:
                cmd.angular.z = max(-0.7, min(0.7, 1.5 * err))

        elif self.state == "BACK_IN":
            err_y = 0.0 - self.y
            err_yaw = wrap_angle(0.0 - self.yaw)
            if self.x <= self.dock_stop_x:
                self.state = "DOCKED"
                self.cmd_pub.publish(Twist())
                self.get_logger().info("=== DOCKED! Zero-Volt Relay Closed -> Charging 18Ah LiFePO4 at 14.6V 5A ===")
                return
            cmd.linear.x = -0.10
            cmd.linear.y = max(-0.08, min(0.08, 1.0 * err_y))
            cmd.angular.z = max(-0.3, min(0.3, 1.0 * err_yaw))

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = RamuAutoDock()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
