#!/usr/bin/env python3
"""
Node ROS 2 : /cmd_vel (geometry_msgs/Twist) -> 4 roues mecanum via motors.py (L298N + PCA9685).

Repère ROS : x avant, y gauche, wz anti-horaire (positif = tourner à gauche).
Commande en boucle ouverte (pas d'encodeurs) : les vitesses sont approximatives.
Sécurité : arrêt automatique si aucun /cmd_vel reçu pendant `cmd_timeout` secondes.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from robot_base import motors


def mecanum(vx, vy, wz, k):
    """Cinématique mecanum (m/s par roue). k = demi-empattement + demi-voie (m)."""
    fl = vx - vy - k * wz
    fr = vx + vy + k * wz
    rl = vx + vy - k * wz
    rr = vx - vy + k * wz
    return fl, fr, rl, rr


def to_duty(w, max_wheel, min_duty, max_duty):
    """Vitesse de roue (m/s) -> rapport cyclique signé, avec zone morte du moteur."""
    r = w / max_wheel
    if abs(r) < 1e-3:
        return 0.0
    d = min_duty + (max_duty - min_duty) * min(abs(r), 1.0)
    return math.copysign(d, r)


class MotorNode(Node):
    def __init__(self):
        super().__init__("motor_node")
        self.declare_parameter("max_wheel_speed", 0.30)  # m/s atteints à max_duty (à mesurer)
        self.declare_parameter("k", 0.15)                # demi-empattement + demi-voie (m)
        self.declare_parameter("min_duty", 0.35)         # PWM minimal pour que les roues tournent
        self.declare_parameter("max_duty", 0.60)         # plafond de sécurité
        self.declare_parameter("cmd_timeout", 0.5)       # s

        p = self.get_parameter
        self.max_wheel = float(p("max_wheel_speed").value)
        self.k = float(p("k").value)
        self.min_duty = float(p("min_duty").value)
        self.max_duty = float(p("max_duty").value)
        self.timeout = float(p("cmd_timeout").value)

        self.last_cmd = self.get_clock().now()
        self.moving = False
        self.create_subscription(Twist, "cmd_vel", self._on_cmd, 10)
        self.create_timer(0.05, self._watchdog)
        self.get_logger().info("motor_node prêt, en attente de /cmd_vel")

    def _on_cmd(self, msg: Twist):
        wheels = mecanum(msg.linear.x, msg.linear.y, msg.angular.z, self.k)
        m = max(abs(w) for w in wheels)
        if m > self.max_wheel:                       # on réduit tout proportionnellement
            wheels = tuple(w * self.max_wheel / m for w in wheels)
        duties = [to_duty(w, self.max_wheel, self.min_duty, self.max_duty) for w in wheels]
        motors.drive_wheels(*duties)
        self.moving = any(d != 0.0 for d in duties)
        self.last_cmd = self.get_clock().now()

    def _watchdog(self):
        dt = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        if self.moving and dt > self.timeout:
            motors.stop_car()
            self.moving = False
            self.get_logger().warn("Pas de /cmd_vel : arrêt des moteurs")

    def destroy_node(self):
        try:
            motors.stop_car()
            motors.GPIO.cleanup()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = MotorNode()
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
