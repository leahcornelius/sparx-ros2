#!/bin/bash
# Supervised Pi 3 migration only. Never starts/stops the service or touches state.
set -euo pipefail
umask 077
test "$EUID" = 0
test "$(hostname)" = sparxpi
unit=sparx-guard.service
dest=/opt/sparx-guard/pi_guard
base=/var/backups/sparx-sync-b8e6472
rev=b8e6472d1b420eda800ae612496524456d4ecfe6
old() {
    sha256sum -c - <<'EOF'
2006e4a17fb3fa96c0f068e6b5b47f0ffe7d395b7cc9b2a56d8d87697850f292  guard.py
04d0925db1d3736f83a54982517fe99b9927fd9e5408b63a9a3b197ab4ae43fd  service.py
EOF
}
new() {
    sha256sum -c - <<'EOF'
8351407932e799b3cfabf28efad9b645a128eded0dab52d70a69c6c62640c303  guard.py
bd4d9eb191bec8141c8ec833e249288b698065eeb4a441547eff7e67f4cd66ab  service.py
EOF
}
free() {
    test "$(systemctl show -p MainPID --value "$unit")" = 0
    test "$(systemctl show -p ActiveState --value "$unit")" = inactive
    test "$(readlink /etc/systemd/system/sparx-base.service)" = /dev/null
    test "$(systemctl show -p ActiveState --value sparx-base.service)" = inactive
    tty=$(readlink -e /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0)
    test -c "$tty"
    test "$(stat -Lc '%U:%G %a' "$tty")" = 'sparx-guard:sparx-guard 600'
    rc=0
    holders=$(fuser "$tty" 2>&1) || rc=$?
    test "$rc" = 1 && test -z "$holders" || exit 1
}
cd "$dest"
sha256sum -c - <<'EOF'
083310512793d8966817fee349874caaa2d61e667937962368de656bb46538d9  __init__.py
0662dd7693f59742935a839e2ab746f9a20b9b6d1a61b98ebec1b1246750bde3  transport.py
EOF
case "$1" in
prepare)
    old
    mkdir -p "$base/new"
    cp -an guard.py service.py "$base/"
    (cd "$base" && old)
    cd "$base/new"
    for f in guard.py service.py; do
        if [[ -n ${2:-} ]]; then
            test -f "$2/$f"
            install -m 0600 "$2/$f" "$f"
        else
            curl -fsSL --max-time 30 --retry 2 "https://raw.githubusercontent.com/leahcornelius/sparx-ros2/$rev/pi_guard/$f" -o "$f"
        fi
    done
    new
    python3 -m py_compile guard.py service.py
    echo "Prepared and backed up under $base"
    exit 0 ;;
install) old; source_dir=$base/new; verify=new ;;
rollback) source_dir=$base; verify=old ;;
check) new; exit 0 ;;
*) exit 2 ;;
esac
(cd "$source_dir" && "$verify")
free
for f in guard.py service.py; do
    install -o root -g root -m 0644 "$source_dir/$f" "$dest/$f.next"
done
free
for f in guard.py service.py; do
    mv -T "$dest/$f.next" "$dest/$f"
done
"$verify"
echo "Files verified. Guard remains stopped."
