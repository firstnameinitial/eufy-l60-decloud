#!/bin/sh
# l60_supervisor.sh — keep l60_bridge.py alive and periodically refresh the floor plan.
# Singleton (flock), 30s loop.
DIR=${L60_DIR:-/config/l60}
LOCK=$DIR/supervisor.lock
LOG=$DIR/supervisor.log
REFRESH_EVERY=60   # 60 x 30s = 30 min
BAGS=${BAGS_DIR:-/share/l60/vac_bags}
WWW=${WWW_DIR:-/config/www/l60}
exec 9>"$LOCK"
flock -n 9 || exit 0
log() { echo "$(date '+%Y-%m-%d %H:%M:%S') $1" >> "$LOG"; }
log "l60_supervisor started (pid $$)"

_cfg() { grep -E "^$1=" "$DIR/config.env" 2>/dev/null | tail -n1 | cut -d= -f2- | tr -d '\r'; }

EVEREST_MODE=$(_cfg EVEREST_MODE); [ -z "$EVEREST_MODE" ] && EVEREST_MODE=1
WS_PORT=$(_cfg WS_PORT);           [ -z "$WS_PORT" ] && WS_PORT=8774
_BAGS=$(_cfg BAGS_DIR);            [ -n "$_BAGS" ] && BAGS="$_BAGS"
_WWW=$(_cfg WWW_DIR);              [ -n "$_WWW" ] && WWW="$_WWW"

n=$REFRESH_EVERY
while true; do
  if ! pgrep -f 'l60_bridge.py' >/dev/null 2>&1; then
    log "bridge process missing -> start_l60.sh"
    L60_DIR="$DIR" sh "$DIR/start_l60.sh" >> "$LOG" 2>&1
  elif ! (echo | nc -w2 127.0.0.1 "$WS_PORT" >/dev/null 2>&1); then
    log "ws :$WS_PORT not answering -> restart bridge"
    pkill -f 'l60_bridge.py' 2>/dev/null
    sleep 2
    L60_DIR="$DIR" sh "$DIR/start_l60.sh" >> "$LOG" 2>&1
  fi

  # Legacy mode (EVEREST_MODE=0) only: archive vendor .ebag files over SSH.
  # In EVEREST_MODE=1, l60_recorder.py writes native clean JSONs and triggers the pipeline directly.
  if [ "$EVEREST_MODE" = "0" ]; then
    b=$((${b:-0}+1))
    if [ "$b" -ge 10 ] && grep -q '"offline_since":null' "$DIR/link.json" 2>/dev/null; then
      b=0
      mkdir -p "$BAGS"
      for f in $(python3 "$DIR/l60_ssh.py" 'ls /userdata/system/record/*/bags/*.ebag* 2>/dev/null' 2>/dev/null | tr -d '\r' | grep '^/userdata' | grep -v '_temp'); do
        [ -s "$BAGS/$(basename "$f")" ] && continue
        python3 "$DIR/l60_scp.py" "REMOTE:$f" "$BAGS/$(basename "$f")" >/dev/null 2>&1 \
          && { log "archived $(basename "$f")"; decode=1; } \
          || { rm -f "$BAGS/$(basename "$f")"; log "archive FAILED $(basename "$f")"; }
      done
    fi
  fi

  # Run pipeline once at startup (backfill) and after legacy archive pulls.
  if [ "${decode:-1}" = 1 ]; then
    decode=0
    mkdir -p "$BAGS" "$WWW"
    python3 "$DIR/l60_bag.py" --pipeline --bags "$BAGS" --www "$WWW" --l60 "$DIR" >> "$LOG" 2>&1 \
      || log "ebag pipeline FAILED"
  fi

  # Refresh rendered floor plan every 30 min while vacuum is online (SCP of everest-server files; never :6000).
  n=$((n+1))
  if [ "$n" -ge "$REFRESH_EVERY" ]; then
    if grep -q '"offline_since":null' "$DIR/link.json" 2>/dev/null || [ ! -f "$DIR/link.json" ]; then
      L60_DIR="$DIR" WWW_DIR="$WWW" python3 "$DIR/l60_map_refresh.py" --v3 >> "$LOG" 2>&1 \
        && log "map refreshed" || log "map refresh FAILED"
    fi
    n=0
  fi
  sleep 30
done
