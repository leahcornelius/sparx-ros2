#!/bin/bash
# Pi 3 only. Keep motor power isolated and the physical E-stop engaged.
set -Eeuo pipefail
unit=sparx-guard.service
root=/opt/sparx-guard/pi_guard
rev=d38707675b174deff8ed8050e4a7d0367b26d4f6
test "$EUID" = 0
test "$(hostname)" = sparxpi
cd "$root"
exec 9>/run/lock/sparx-guard-cycles.lock
flock -n 9
trap 'echo "Stopped at line $LINENO. Inspect before retrying." >&2
      systemctl show -p ActiveState -p Result -p MainPID "$unit"
      journalctl -b -u "$unit" -n 35 --no-pager' ERR

prop() { systemctl show "$unit" -p "$1" --value; }
latched() {
    python3 -I -c 'import json,sys
with open("/var/lib/sparx-guard/interlock.json") as f:
    p=json.load(f)
if p.get("stop") is not True or p.get("require_arming_after_boot") is not True:
    sys.exit("Require latched stop and manual arming")'
}
free() {
    test "$(prop MainPID)" = 0
    [[ "$(prop ActiveState)" =~ ^(failed|inactive)$ ]]
    test "$(readlink /etc/systemd/system/sparx-base.service)" = /dev/null
    test "$(systemctl show -p ActiveState --value sparx-base.service)" = inactive
    tty=$(readlink -e /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0)
    test -c "$tty"
    test "$(stat -Lc '%U:%G %a' "$tty")" = 'sparx-guard:sparx-guard 600'
    rc=0
    holders=$(fuser "$tty" 2>&1) || rc=$?
    test "$rc" = 1
    test -z "$holders"
    latched
}
verify() {
    sha256sum -c - <<'SUM'
7cd9f4920829c78a429c0319e3fd29672aef6ad36e662f06fd196a3ee552b479  guard.py
04d0925db1d3736f83a54982517fe99b9927fd9e5408b63a9a3b197ab4ae43fd  service.py
SUM
}
start_guard() {
    free
    systemctl start "$unit"
    pid=$(prop MainPID)
    test "$pid" -gt 0
    for n in {1..30}; do
        sleep 1
        test "$(prop MainPID)" = "$pid"
        if ss -Hltnp 'sport = :9443' | grep -F "pid=$pid," >/dev/null; then break; fi
    done
    ss -Hltnp 'sport = :9443' | grep -F "pid=$pid,"
    journalctl -b -u "$unit" "_PID=$pid" --no-pager -o cat |
        grep -F "ESP32 startup verified: disarmed and neutral."
    test "$(fuser "$tty" 2>/dev/null | xargs)" = "$pid"
    latched
}
sha256sum -c - <<'SUM'
0662dd7693f59742935a839e2ab746f9a20b9b6d1a61b98ebec1b1246750bde3  transport.py
SUM
case "${1:-}" in
install)
    free
    sha256sum -c - <<'SUM'
fae393597c1aa650ee275440dd1e171fedb0bda2b636a6b5bed9a9a000036261  guard.py
9ebf45774a6ee08a29a143d7e16f69c7e1ae2f20077bcc7c8c76d1ad1c0e356e  service.py
SUM
    backup=$(mktemp -d /var/backups/sparx-cycles.XXXXXXXX)
    echo "Backup: $backup"
    cp -a guard.py service.py "$backup/"
    mkdir "$backup/new"
    cd "$backup/new"
    for file in guard.py service.py; do
        curl -fsSL --retry 2 --max-time 30 -o "$file" \
            "https://raw.githubusercontent.com/leahcornelius/sparx-ros2/$rev/pi_guard/$file"
    done
    verify
    python3 -I -m py_compile guard.py service.py
    free
    install -o root -g root -m 0644 guard.py service.py "$root/"
    cd "$root"
    verify
    systemctl reset-failed "$unit"
    echo "Installed and verified. Guard stopped."
    ;;
test)
    verify
    test "$(prop UnitFileState)" = enabled
    test "$(prop ActiveState)" = inactive
    for cycle in {1..5}; do
        echo "Cycle $cycle/5"
        start_guard
        sleep 5
        test "$(prop MainPID)" = "$pid"
        latched
        ss -Htnp state established 'sport = :9443' | wc -l | xargs echo "Connected sockets:"
        time systemctl stop "$unit"
        test "$(prop Result)" = success
        test "$(prop ActiveState)" = inactive
        logs=$(journalctl -b -u "$unit" "_PID=$pid" --no-pager -o cat)
        grep -F 'Shutdown' <<< "$logs"
        grep -Fxq 'Shutdown: disarmed and neutral' <<< "$logs"
        free
        echo "PASS $cycle/5"
    done
    start_guard
    echo "PASS: five clean stops. Guard running, software stop latched."
    ;;
*) echo "Use install or test"; exit 2 ;;
esac
