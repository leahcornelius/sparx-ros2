#!/bin/bash
# One-time migration from the verified Pi 3 startup-timeout release.
set -euo pipefail
test "$(hostname)" = sparxpi
test "$EUID" -eq 0
unit=sparx-guard.service
check_stopped() {
    test "$(systemctl show -p MainPID --value "$unit")" = 0
    case "$(systemctl show -p ActiveState --value "$unit")" in
        inactive|failed) ;;
        *) echo "Guard must already be stopped" >&2; exit 1 ;;
    esac
    test "$(readlink /etc/systemd/system/sparx-base.service)" = /dev/null
    test "$(systemctl show -p ActiveState --value sparx-base.service)" = inactive
    tty=$(readlink -e /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0)
    test -c "$tty"
    test "$(stat -Lc '%U:%G %a' "$tty")" = 'sparx-guard:sparx-guard 600'
    rc=0
    holders=$(fuser "$tty" 2>&1) || rc=$?
    if [ "$rc" != 1 ] || [ -n "$holders" ]; then
        echo "Cannot confirm free serial adapter: $holders" >&2
        exit 1
    fi
}
check_stopped
cd /opt/sparx-guard/pi_guard
sha256sum -c - <<'OLD'
613cc75134a8a4f87dbc919c548e0db0d4f2698a1ff22d4e78ad8d6c217f204c  guard.py
b1f5fc5cf46d0758807f140c480523a6a3040dd217c0c45d61abd1ea293dd4f6  service.py
91329c84072ce29e5d9b53bd5d16741c2a3966cbb95656a014c355a2e6b7ea12  transport.py
OLD
backup=$(mktemp -d /var/backups/sparx-shutdown.XXXXXXXX)
echo "Backup: $backup"
cp -a guard.py service.py transport.py "$backup/"
mkdir "$backup/new"
cd "$backup/new"
for file in guard.py service.py transport.py; do
    curl -fsSL --retry 2 --max-time 30 -o "$file" \
        "https://raw.githubusercontent.com/leahcornelius/sparx-ros2/release/guard-commissioning/pi_guard/$file"
done
sha256sum -c - <<'NEW'
fae393597c1aa650ee275440dd1e171fedb0bda2b636a6b5bed9a9a000036261  guard.py
9ebf45774a6ee08a29a143d7e16f69c7e1ae2f20077bcc7c8c76d1ad1c0e356e  service.py
0662dd7693f59742935a839e2ab746f9a20b9b6d1a61b98ebec1b1246750bde3  transport.py
NEW
python3 -m py_compile guard.py service.py transport.py
check_stopped
install -o root -g root -m 0644 guard.py service.py transport.py /opt/sparx-guard/pi_guard/
for file in guard.py service.py transport.py; do
    cmp "$file" "/opt/sparx-guard/pi_guard/$file"
done
systemctl reset-failed "$unit"
echo "Update verified. Guard remains stopped."
