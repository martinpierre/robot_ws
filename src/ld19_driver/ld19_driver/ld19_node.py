#!/usr/bin/env python3
"""
Node ROS 2 : lit le LiDAR LD19 (ld19.py) et publie sensor_msgs/LaserScan sur /scan.

  - LD19 : angles horaires ; ROS (REP-103) : anti-horaire  ->  angle_ros = 360 - angle_ld19
  - Les mesures sont rangées dans N cases angulaires régulières (LaserScan = pas fixe)
  - Distance 0 / hors plage -> inf
"""
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from ld19_driver.ld19 import LD19


class LD19Node(Node):
    def __init__(self):
        super().__init__("ld19_node")

        self.declare_parameter("port", "/dev/ldlidar")
        self.declare_parameter("baudrate", 230400)
        self.declare_parameter("frame_id", "laser")
        self.declare_parameter("topic", "scan")
        self.declare_parameter("num_bins", 360)       # 1 degré par case
        self.declare_parameter("range_min", 0.02)     # m
        self.declare_parameter("range_max", 12.0)     # m
        self.declare_parameter("min_intensity", 0)

        p = self.get_parameter
        self.frame_id = p("frame_id").value
        self.n = int(p("num_bins").value)
        self.range_min = float(p("range_min").value)
        self.range_max = float(p("range_max").value)
        self.min_intensity = int(p("min_intensity").value)

        self.pub = self.create_publisher(
            LaserScan, p("topic").value, qos_profile_sensor_data
        )

        port = p("port").value
        self.get_logger().info(f"Ouverture du LD19 sur {port}")
        self.lidar = LD19(port, int(p("baudrate").value))

        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _build_msg(self, points, scan_time: float) -> LaserScan:
        n = self.n
        inc = 2.0 * math.pi / n

        ranges = [math.inf] * n
        intens = [0.0] * n

        for angle_deg, dist_mm, inten in points:
            if dist_mm == 0 or inten < self.min_intensity:
                continue
            d = dist_mm / 1000.0
            if d < self.range_min or d > self.range_max:
                continue
            ang = math.radians((360.0 - angle_deg) % 360.0)
            idx = int(round(ang / inc)) % n
            if d < ranges[idx]:
                ranges[idx] = d
                intens[idx] = float(inten)

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = 0.0
        msg.angle_max = 2.0 * math.pi - inc
        msg.angle_increment = inc
        msg.scan_time = scan_time
        msg.time_increment = scan_time / n
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = ranges
        msg.intensities = intens
        return msg

    def _loop(self):
        last = None
        try:
            for scan in self.lidar.scans():
                if not self._running:
                    break
                now = time.monotonic()
                if last is None:               # premier tour souvent partiel
                    last = now
                    continue
                scan_time = now - last
                last = now
                self.pub.publish(self._build_msg(scan, scan_time))
        except Exception as e:
            self.get_logger().error(f"Erreur de lecture LD19 : {e}")

    def destroy_node(self):
        self._running = False
        try:
            self.lidar.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = LD19Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
