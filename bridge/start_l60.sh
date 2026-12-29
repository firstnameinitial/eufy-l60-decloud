#!/bin/sh
# Start (or restart) the l60-bridge on the HA box (SSH add-on). Idempotent.
DIR=${L60_DIR:-/config/l60}
pkill -f l60_bridge.py 2>/dev/null
sleep 1
nohup python3 "$DIR/l60_bridge.py" >>"$DIR/l60_bridge.log" 2>&1 &
sleep 2
echo "l60-bridge: pid=$(pgrep -f l60_bridge.py)"
