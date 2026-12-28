"""Run as the Pi's normal user. Only file installation and systemd use sudo."""
import os
import getpass
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

HERE = Path(__file__).resolve().parent
HOSTS = {"sparxpi": ("sparx", "base description", "sparx"),
         "sparxpi4": ("sparxpi", "lidar camera", "sparx_sensors")}


def unit(user, roles, role):
    return f"""[Unit]
Description=SparX {role}
After=network.target
StartLimitIntervalSec=0

[Service]
Type=simple
User={user}
WorkingDirectory=/home/{user}
Environment=HOME=/home/{user}
Environment=ROS_DOMAIN_ID=42
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
Environment="ROLES={roles}"
EnvironmentFile=-/etc/sparx/environment
ExecStart=/bin/bash /opt/sparx/run.sh {role}
KillMode=control-group
KillSignal=SIGINT
TimeoutStopSec=12
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
"""


def sudo(*args):
    subprocess.run(["sudo", *args], check=True)


def install():
    user, roles, workspace = HOSTS[os.uname().nodename]
    if getpass.getuser() != user or os.getuid() == 0:
        raise SystemExit("Run as " + user)
    prefix = Path.home() / workspace / "ros2_ws/install"
    packages = ["sparx_base", "sparx_description"] if user == "sparx" else [
        "sllidar_ros2", "orbbec_camera"]
    subprocess.run(["bash", "-ec", 'source /opt/ros/jazzy/setup.bash\n'
                    'source "$1/setup.bash"\nshift\n'
                    'python3 -c "import rclpy, diagnostic_msgs.msg, sensor_msgs.msg, std_msgs.msg"\n'
                    'for pkg in "$@"; do ros2 pkg prefix "$pkg"; done',
                    "check", str(prefix), *packages], check=True)
    with tempfile.TemporaryDirectory() as temp:
        work = Path(temp)
        files = {HERE / name: "/opt/sparx/" + name for name in ("run.sh", "monitor.py", "sparx_power.py")}
        if user == "sparx" and not Path("/etc/sparx/base.yaml").exists():
            # Capture actual live motor calibration, including local inversions.
            config = subprocess.check_output(["bash", "-ec",
                "source /opt/ros/jazzy/setup.bash\nexport ROS_DOMAIN_ID=42\n"
                "ros2 param dump /sparx_base_node"], text=True, timeout=30)
            import yaml
            from monitor import port
            params = yaml.safe_load(config)["/sparx_base_node"]["ros__parameters"]
            for key in ("invert_throttle", "invert_steering", "arm_on_start", "baud_rate"):
                print(key, params[key])
            if not params.get("configure_esp_on_start"):
                raise SystemExit("Check ESP configuration before deploying")
            params["serial_port"] = port("base")
            (work / "base.yaml").write_text(yaml.safe_dump(
                {"/sparx_base_node": {"ros__parameters": params}}))
            files[work / "base.yaml"] = "/etc/sparx/base.yaml"
        units = []
        for role in roles.split() + ["health"]:
            name = f"sparx-{role}.service"
            units.append(name)
            (work / name).write_text(unit(user, roles, role))
            files[work / name] = "/etc/systemd/system/" + name
        subprocess.run(["bash", "-n", HERE / "run.sh"], check=True)
        backup = Path.home() / ("sparx-backup-" + str(time.time_ns()))
        backup.mkdir(mode=0o700)
        for dest in files.values():
            if Path(dest).exists():
                shutil.copyfile(dest, backup / Path(dest).name)
        print("Previous files:", backup)
        for src, dest in files.items():
            sudo("install", "-D", "-m", "0644", str(src), dest)
        sudo("systemctl", "daemon-reload")
        sudo("systemctl", "enable", *units)
        sudo("systemctl", "restart", *units)
        print("Check systemctl status", *units)


if __name__ == "__main__":
    install()
