#!/usr/bin/env python3

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from .serial_link import SerialLink


@dataclass
class DriveCommand:
    throttle: int = 0
    steering: int = 0


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def apply_deadzone(value: float, deadzone: float) -> float:
    if abs(value) < deadzone:
        return 0.0
    return value


class SparxBaseNode(Node):
    """Bridge ROS2 /cmd_vel to the Sparx ESP32 serial RC controller.

    This assumes the Cytron motor driver is in mixed RC mode:
    - /cmd_vel.linear.x maps to RC throttle.
    - /cmd_vel.angular.z maps to RC steering.
    - No Pi-side left/right track mixing is performed.
    """

    def __init__(self) -> None:
        super().__init__("sparx_base_node")

        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("baud_rate", 115200)

        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("command_rate_hz", 20.0)
        self.declare_parameter("cmd_vel_timeout_sec", 0.35)

        # Twist scaling:
        # A Twist value equal to max_linear_x or max_angular_z becomes full +/-1000 command.
        self.declare_parameter("max_linear_x", 0.5)
        self.declare_parameter("max_angular_z", 1.5)

        # Final command limits sent to ESP32.
        self.declare_parameter("max_throttle_cmd", 1000)
        self.declare_parameter("max_steering_cmd", 1000)

        self.declare_parameter("linear_deadzone", 0.01)
        self.declare_parameter("angular_deadzone", 0.01)

        self.declare_parameter("invert_throttle", False)
        self.declare_parameter("invert_steering", False)

        # Optional ESP32 setup on node start.
        self.declare_parameter("configure_esp_on_start", True)
        self.declare_parameter("arm_on_start", True)
        self.declare_parameter("esp_timeout_ms", 300)
        self.declare_parameter("esp_max_throttle_us", 500)
        self.declare_parameter("esp_max_steer_us", 500)

        # Logging and telemetry.
        self.declare_parameter("publish_serial_rx", True)
        self.declare_parameter("log_serial_rx", False)

        self.serial_port = str(self.get_parameter("serial_port").value)
        self.baud_rate = int(self.get_parameter("baud_rate").value)
        self.cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)

        self.command_rate_hz = float(self.get_parameter("command_rate_hz").value)
        self.cmd_vel_timeout_sec = float(self.get_parameter("cmd_vel_timeout_sec").value)

        self.max_linear_x = float(self.get_parameter("max_linear_x").value)
        self.max_angular_z = float(self.get_parameter("max_angular_z").value)
        self.max_throttle_cmd = int(self.get_parameter("max_throttle_cmd").value)
        self.max_steering_cmd = int(self.get_parameter("max_steering_cmd").value)

        self.linear_deadzone = float(self.get_parameter("linear_deadzone").value)
        self.angular_deadzone = float(self.get_parameter("angular_deadzone").value)

        self.invert_throttle = bool(self.get_parameter("invert_throttle").value)
        self.invert_steering = bool(self.get_parameter("invert_steering").value)

        self.configure_esp_on_start = bool(self.get_parameter("configure_esp_on_start").value)
        self.arm_on_start = bool(self.get_parameter("arm_on_start").value)
        self.esp_timeout_ms = int(self.get_parameter("esp_timeout_ms").value)
        self.esp_max_throttle_us = int(self.get_parameter("esp_max_throttle_us").value)
        self.esp_max_steer_us = int(self.get_parameter("esp_max_steer_us").value)

        self.publish_serial_rx = bool(self.get_parameter("publish_serial_rx").value)
        self.log_serial_rx = bool(self.get_parameter("log_serial_rx").value)

        if self.command_rate_hz <= 0:
            raise ValueError("command_rate_hz must be > 0")

        self.seq = 1
        self.current_command = DriveCommand()
        self.last_cmd_vel_time: Optional[float] = None
        self.was_connected = False
        self.config_sent = False

        self.serial = SerialLink(
            self.serial_port,
            self.baud_rate,
            read_timeout=0.0,
            on_log=lambda msg: self.get_logger().warn(msg),
        )

        self.status_pub = self.create_publisher(String, "/sparx/base/status", 10)
        self.serial_rx_pub = self.create_publisher(String, "/sparx/base/serial_rx", 50)

        self.create_subscription(Twist, self.cmd_vel_topic, self.on_cmd_vel, 10)

        period = 1.0 / self.command_rate_hz
        self.timer = self.create_timer(period, self.on_timer)

        self.get_logger().info(
            f"Sparx base node started. Listening to {self.cmd_vel_topic}, "
            f"sending serial to {self.serial_port} at {self.baud_rate}."
        )

    def next_seq(self) -> int:
        value = self.seq
        self.seq += 1
        if self.seq > 2_000_000_000:
            self.seq = 1
        return value

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def send(self, line: str) -> bool:
        ok = self.serial.write_line(line)
        if not ok:
            self.publish_status("serial_disconnected")
        return ok

    def configure_esp(self) -> None:
        if not self.configure_esp_on_start:
            self.config_sent = True
            return

        self.send("PING")
        self.send(f"CFG {self.next_seq()} timeout_ms {self.esp_timeout_ms}")
        self.send(f"CFG {self.next_seq()} max_throttle_us {self.esp_max_throttle_us}")
        self.send(f"CFG {self.next_seq()} max_steer_us {self.esp_max_steer_us}")

        if self.arm_on_start:
            self.send(f"ARM {self.next_seq()} 1")

        self.config_sent = True
        self.publish_status("esp_config_sent")

    def twist_to_drive(self, msg: Twist) -> DriveCommand:
        linear = apply_deadzone(float(msg.linear.x), self.linear_deadzone)
        angular = apply_deadzone(float(msg.angular.z), self.angular_deadzone)

        if not math.isfinite(linear):
            linear = 0.0
        if not math.isfinite(angular):
            angular = 0.0

        if self.max_linear_x <= 0:
            throttle_norm = 0.0
        else:
            throttle_norm = clamp(linear / self.max_linear_x, -1.0, 1.0)

        if self.max_angular_z <= 0:
            steering_norm = 0.0
        else:
            steering_norm = clamp(angular / self.max_angular_z, -1.0, 1.0)

        if self.invert_throttle:
            throttle_norm *= -1.0

        if self.invert_steering:
            steering_norm *= -1.0

        throttle = int(round(throttle_norm * self.max_throttle_cmd))
        steering = int(round(steering_norm * self.max_steering_cmd))

        throttle = int(clamp(throttle, -1000, 1000))
        steering = int(clamp(steering, -1000, 1000))

        return DriveCommand(throttle=throttle, steering=steering)

    def on_cmd_vel(self, msg: Twist) -> None:
        self.current_command = self.twist_to_drive(msg)
        self.last_cmd_vel_time = self.get_clock().now().nanoseconds / 1e9

    def command_is_fresh(self) -> bool:
        if self.last_cmd_vel_time is None:
            return False

        now = self.get_clock().now().nanoseconds / 1e9
        return (now - self.last_cmd_vel_time) <= self.cmd_vel_timeout_sec

    def read_serial(self) -> None:
        for line in self.serial.read_available_lines():
            if self.publish_serial_rx:
                msg = String()
                msg.data = line
                self.serial_rx_pub.publish(msg)

            if self.log_serial_rx:
                self.get_logger().info(f"ESP32: {line}")

    def on_timer(self) -> None:
        connected = self.serial.open()

        if connected and not self.was_connected:
            self.get_logger().info("Serial connected")
            self.publish_status("serial_connected")
            self.config_sent = False

        if not connected:
            self.was_connected = False
            return

        self.was_connected = True

        if not self.config_sent:
            self.configure_esp()

        self.read_serial()

        if self.command_is_fresh():
            cmd = self.current_command
            self.send(f"DRV {self.next_seq()} {cmd.throttle} {cmd.steering}")
            self.publish_status(f"drive throttle={cmd.throttle} steering={cmd.steering}")
        else:
            self.send(f"STOP {self.next_seq()}")
            self.publish_status("stopped cmd_vel_timeout")


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = SparxBaseNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("Stopping Sparx base node: sending STOP and DISARM")
        try:
            node.send(f"STOP {node.next_seq()}")
            node.send(f"ARM {node.next_seq()} 0")
        except Exception as exc:
            node.get_logger().warn(f"Shutdown serial command failed: {exc}")

        node.serial.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
