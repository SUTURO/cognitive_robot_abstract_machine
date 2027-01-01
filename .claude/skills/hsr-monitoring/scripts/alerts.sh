#!/usr/bin/env bash
# Print the alerts of a listener as they come:
#   alerts.sh FOLDER
# A later call goes on after the last line an earlier one printed. It ends, and says so,
# when the listener has ended.
set -euo pipefail

folder=${1:?usage: alerts.sh FOLDER}
log=$folder/alerts.log
position_file=$folder/alerts.position
for _ in $(seq 60); do
    [ -f "$log" ] && break
    sleep 0.5
done
if [ ! -f "$log" ]; then
    echo "No listener writes to $folder"
    exit 1
fi
printed=0
[ -f "$position_file" ] && printed=$(cat "$position_file")
while true; do
    # looked up before reading, so that the last lines are not missed
    is_running=true
    kill -0 "$(cat "$folder/listener.pid")" 2> /dev/null || is_running=false
    written=$(wc -l < "$log")
    if [ "$written" -gt "$printed" ]; then
        sed -n "$((printed + 1)),${written}p" "$log"
        printed=$written
        echo "$printed" > "$position_file"
    fi
    if [ "$is_running" = false ]; then
        echo "THE LISTENER HAS ENDED, the robot is no longer watched"
        exit 1
    fi
    sleep 1
done
