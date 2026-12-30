#!/usr/bin/env bash
# Start the listener, which only listens; run it in the background:
#   start.sh FOLDER [options of watch_robot.py]
# The project's Python environment and ROS have to be active.
set -euo pipefail

folder=$(realpath -m "${1:?usage: start.sh FOLDER [options]}")
shift
mkdir -p "$folder"
domain=${ROS_DOMAIN_ID:-0}
exec 9> "/tmp/hsr_monitoring_${domain}_$(id -u).lock"
if ! flock -n 9; then
    echo "A listener for ROS domain $domain runs already" >&2
    exit 3
fi
echo $$ > "$folder/listener.pid"
echo "Listening in ROS domain $domain, alerts in $folder/alerts.log"
exec python -u "$(dirname "$(realpath "$0")")/watch_robot.py" "$folder" "$@" >> "$folder/alerts.log" 2>&1
