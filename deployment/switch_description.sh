#!/usr/bin/env bash
# Switch Pi 3 to a new sparx_description, or back again. See DESCRIPTION_INSTALL.md.
#   switch_description.sh NEW_PACKAGE_FOLDER
#   switch_description.sh --back BACKUP_FOLDER
# Run as sparx, not root. If anything fails, or you press Ctrl-C, the old model is put back.
set -euo pipefail

WS=${SPARX_WS:-$HOME/sparx/ros2_ws}
CTL=${SPARX_SYSTEMCTL:-sudo systemctl}
HOLD=${SPARX_HOLD:-20}  # s the service must keep the same process.
NAME=sparx_description

restart() {
    $CTL restart sparx-description
    sleep 3
    local first; first=$($CTL show -P MainPID sparx-description)
    sleep "$HOLD"
    [ "$first" != 0 ] && [ "$first" = "$($CTL show -P MainPID sparx-description)" ]
}

put_back() {
    for part in src build install; do test -d "$1/$part/$NAME" || { echo "No $part in $1"; return 1; }; done
    for part in src build install; do
        rm -rf "${WS:?}/$part/$NAME" && cp -a "$1/$part/$NAME" "$WS/$part/$NAME" || return 1
    done
    restart
}

joints() {
    ( set +u; source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
      xacro "$WS/install/$NAME/share/$NAME/urdf/sparx.urdf.xacro" | grep -c '<joint' )
}

[ "$(id -u)" != 0 ] || { echo "Run this as sparx, without sudo"; exit 1; }
[ $# -ge 1 ] || { sed -n 2,5p "$0"; exit 1; }
echo "Stop navigation, mapping and recordings first."
read -rp "Is SparX parked, with the E-stop pressed and the motor battery unplugged? Type yes: " answer
[ "$answer" = yes ] || { echo "Nothing changed"; exit 1; }

if [ "$1" = --back ]; then
    put_back "$2" && echo "DONE. The old model is running again." || { echo "FAILED. Check: systemctl status sparx-description"; exit 1; }
    exit
fi

NEW=$(realpath "$1")
test -f "$NEW/package.xml" && test -f "$NEW/config/tensioner.yaml"
$CTL show -P ActiveState sparx-description | grep -qx active
B=$HOME/sparx-model-backup-$(date +%Y%m%dT%H%M%S)
for part in src build install; do mkdir -p "$B/$part"; cp -a "$WS/$part/$NAME" "$B/$part/"; diff -r --no-dereference "$WS/$part/$NAME" "$B/$part/$NAME"; done
echo "Old model saved in $B"

finished=no
finish() {
    [ $finished = yes ] && return
    trap '' INT TERM HUP; set +e
    echo "FAILED. Putting the old model back."
    if put_back "$B"; then echo "The old model is running again."; else echo "ROLLBACK INCOMPLETE. The old model is in $B"; fi
}
trap finish EXIT
trap 'exit 1' INT TERM HUP

for part in src build install; do rm -rf "${WS:?}/$part/$NAME"; done
cp -a "$NEW" "$WS/src/$NAME"
( set +u; source /opt/ros/jazzy/setup.bash; cd "$WS"; colcon build --packages-select $NAME )
[ "$(joints)" = 6 ]
restart
finished=yes
echo "DONE. The new model is running. To go back: bash $(realpath "$0") --back $B"
