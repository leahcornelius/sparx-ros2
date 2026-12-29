"""Local process supervision and ROS 2 health reporting for SparX."""
import os
import subprocess
import sys
import time
from pathlib import Path

SERIAL = {
    "base": "CP2102_USB_to_UART_Bridge_Controller_0001",
    "lidar": "CP2102N_USB_to_UART_Bridge_Controller_be5c69a7e95cf011a54c5d401045c30f",
}
TOPICS = {"base": "/sparx/base/status", "lidar": "/scan",
          "camera": "/camera/depth/camera_info"}


def port(role):
    return "/dev/serial/by-id/usb-Silicon_Labs_" + SERIAL[role] + "-if00-port0"


def cameras(root=Path("/sys/bus/usb/devices")):
    found = []
    for dev in root.iterdir():
        try:
            if (dev / "idVendor").read_text().strip() == "2bc5" and (
                    dev / "idProduct").read_text().strip() == "0800":
                found.append(dev)
        except OSError:
            continue
    return found


def problem(role):
    if role in SERIAL:
        if not Path(port(role)).exists():
            return "Missing " + port(role)
        if not os.access(port(role), os.R_OK | os.W_OK):
            return "Serial permission denied"
    if role == "camera":
        count = len(cameras())
        if count != 1:
            return f"Expected one Gemini 335, found {count}"
    return ""


def command(role):
    if role == "base":
        return ["ros2", "run", "sparx_base", "base_node", "--ros-args",
                "-r", "__node:=sparx_base_node", "--params-file",
                "/etc/sparx/base.yaml", "-p", "serial_port:=" + port(role)]
    if role == "description":
        return ["ros2", "launch", "sparx_description", "description.launch.py"]
    if role == "lidar":
        return ["ros2", "launch", "sllidar_ros2", "sllidar_c1_launch.py",
                "serial_port:=" + port(role), "serial_baudrate:=460800",
                "frame_id:=laser_frame"]
    if role == "camera":
        args = ["ros2", "launch", "orbbec_camera", "gemini_330_series.launch.py",
                "enable_depth:=true", "enable_accel:=true", "enable_gyro:=true",
                "enable_sync_output_accel_gyro:=true"]
        if os.getenv("CAMERA_SERIAL"):
            args.append("serial_number:=" + os.environ["CAMERA_SERIAL"])
        return args
    raise ValueError(role)


def stale(start, last, now):
    return now - (last if last is not None else start) > (15 if last is not None else 60)


def service_state(name):
    """What systemd says about a service. Empty while systemd cannot answer."""
    try:
        state = subprocess.run(
            ["systemctl", "show", "sparx-" + name + ".service",
             "-p", "ActiveState,SubState,Result,NRestarts"],
            capture_output=True, text=True, timeout=4, check=True)
    except (OSError, subprocess.SubprocessError):
        return {}  # It reloads itself during updates.
    return dict(line.split("=", 1) for line in state.stdout.splitlines())


def main(role):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, LaserScan
    from std_msgs.msg import String

    rclpy.init(args=[])
    host = os.uname().nodename
    node = rclpy.create_node("sparx_monitor_" + host + "_" + role)
    pub = node.create_publisher(DiagnosticArray, "/diagnostics", 10)
    last = None

    def received(msg):
        nonlocal last
        if role != "base" or msg.data.startswith(("drive ", "stopped ")):
            last = time.monotonic()

    def report(items):
        array = DiagnosticArray()
        array.header.stamp = node.get_clock().now().to_msg()
        for name, level, message, details in items:
            status = DiagnosticStatus(name=host + "/" + name, hardware_id=host,
                                      level=level, message=message)
            status.values = [KeyValue(key=k, value=v) for k, v in details.items()]
            array.status.append(status)
        pub.publish(array)

    if role == "health":
        from sparx_power import Power
        power = Power()
        roles = os.environ["ROLES"].split()
        while rclpy.ok():
            items = []
            for name in roles:
                fields = service_state(name)
                error = problem(name)
                running = fields.get("SubState") == "running"
                items.append((name + "/systemd", DiagnosticStatus.ERROR if error or
                              not running else DiagnosticStatus.OK,
                              error or fields.get("SubState", "unknown"), fields))
            items.append(power.diagnostic(DiagnosticStatus))
            report(items)
            rclpy.spin_once(node, timeout_sec=2)
        return

    if role in TOPICS:
        kind = {"camera": CameraInfo, "base": String, "lidar": LaserScan}[role]
        node.create_subscription(kind, TOPICS[role], received, qos_profile_sensor_data)
    while problem(role) and rclpy.ok():
        error = problem(role)
        report([(role, DiagnosticStatus.ERROR, error, {})])
        rclpy.spin_once(node, timeout_sec=2)
    if not rclpy.ok():
        return
    child = subprocess.Popen(command(role))
    start = time.monotonic()
    reported = 0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.5)
        now = time.monotonic()
        if child.poll() is not None:
            raise RuntimeError(f"{role} exited with {child.returncode}")
        if now - start < 1:
            continue
        if now - reported < 1:
            continue
        reported = now
        error = problem(role)
        if role == "description":
            if "robot_state_publisher" in node.get_node_names():
                last = now
        if error or stale(start, last, now):
            reason = error or "No heartbeat from " + TOPICS.get(role, "robot_state_publisher")
            node.get_logger().error(reason)
            report([(role, DiagnosticStatus.ERROR, reason, {})])
            # systemd kills the rest of this unit's cgroup before restarting.
            raise RuntimeError(reason)
        waiting = last is None or now - last > 5
        label = TOPICS.get(role, "robot_state_publisher")
        report([(role, DiagnosticStatus.WARN if waiting else DiagnosticStatus.OK,
                 ("Waiting for " if waiting else "Observed ") + label, {})])


if __name__ == "__main__":
    main(sys.argv[1])
