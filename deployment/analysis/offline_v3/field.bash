#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
case "${1:-}" in
  record)
    [[ "${2:-}" == --live42 ]] || { echo "Recording requires explicit --live42"; exit 2; }
    shift 2
    source /opt/ros/jazzy/setup.bash
    [[ "$ROS_DOMAIN_ID" == 42 && "$ROS_AUTOMATIC_DISCOVERY_RANGE" == SUBNET && "$RMW_IMPLEMENTATION" == rmw_cyclonedds_cpp && -z "$CYCLONEDDS_URI" && -z "$ROS_LOCALHOST_ONLY" && -z "$ROS_STATIC_PEERS" && -z "$ROS_DISCOVERY_SERVER" ]] || { echo "Use a fresh configured WSL live sensor shell"; exit 2; }
    python3 -B field.py capture --live42 "$@" ;;
  analyze|rehearse)
    source ./offline_env.bash
    python3 -B field.py "$@" ;;
  link)
    shift
    python3 -B link_watch.py "$@" ;;
  *) echo 'Use link, record --live42, analyze or rehearse. See FIELD.md'; exit 2 ;;
esac
