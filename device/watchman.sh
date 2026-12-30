#!/bin/sh
# watchman.sh - Wi-Fi + debug_mode + service watchdog for rooted Eufy RoboVac L60
# Lives in /userdata/watchman.sh (persistent). Hooked at boot from /oem/sdk/insmod.sh.
#
# Duties (one pass every 60s):
#   1. Protect /userdata/cfg/wpa_supplicant.conf against Wi-Fi wipes.
#   2. Connectivity escalation on consecutive gateway ping failures:
#      >=3 wpa_cli reconnect; >=8 S66_wifi restart; >=15 reboot.
#   3. Ensure /userdata/debug_mode exists so everest-server binds MRPT :6000
#      for on-demand live lidar viewing (never probes :6000 with nc; competing
#      probes can wedge everest-server's CEntityTcp::closeThreads()).
#   4. Write a single-line JSON heartbeat to /userdata/log/watchman.status.

IFACE="wlan0"
GW="${WATCHMAN_GW:-$(ip route 2>/dev/null | awk '/^default/{print $3; exit}')}"
CONF="/userdata/cfg/wpa_supplicant.conf"
GOOD="/userdata/cfg/wpa_supplicant.conf.good"
LOG="/userdata/log/watchman.log"
STATUS="/userdata/log/watchman.status"
PIDFILE="/userdata/watchman.pid"
MAXLOG=102400
INTERVAL=60

mkdir -p /userdata/log

log() { echo "$(date '+%Y-%m-%d %H:%M:%S') $1" >> "$LOG"; }

write_status() {
    printf '{"ts":"%s","wifi_fail":%s,"everest_restarted":%s,"mrpt_client":%s,"mrpt_listen":%s}\n' \
        "$(date '+%Y-%m-%dT%H:%M:%S')" "$FAIL" "$EVEREST_RESTARTED" "$MC" "$ML" > "$STATUS.tmp" 2>/dev/null \
        && mv "$STATUS.tmp" "$STATUS" 2>/dev/null
}

rotate_log() {
    [ -f "$LOG" ] || return
    sz=$(wc -c < "$LOG" 2>/dev/null || echo 0)
    if [ "$sz" -gt "$MAXLOG" ]; then
        tail -n 500 "$LOG" > "$LOG.tmp" 2>/dev/null && mv "$LOG.tmp" "$LOG"
        log "log rotated (kept last 500 lines)"
    fi
}

# 2026-12-30: vendor systemApp used to compress/delete old logs and keep 15 MB free.
# everest_relay replaced it, so do it here: a full /userdata zeroes config files
# (volume falls back to 80) and breaks everest-server's silent nightly self-restart.
# Only closed logs match; everest's open log ends in .temp.
MINFREE_KB=20480
prune_logs() {
    n=0
    while [ "$n" -lt 200 ]; do
        free=$(df -k /userdata 2>/dev/null | awk 'NR>1{print $(NF-2)}' | tail -n 1)
        case "$free" in ''|*[!0-9]*) return ;; esac
        [ "$free" -ge "$MINFREE_KB" ] && break
        old=$(ls -tr /userdata/log/*_logfile.txt /userdata/log/*client_file.log /userdata/log/*_watchdog.txt 2>/dev/null | head -n 1)
        [ -n "$old" ] || break
        rm -f "$old" || break
        sync
        n=$((n + 1))
    done
    [ "$n" -gt 0 ] && log "pruned $n old log file(s), ${free} KB free"
}

wifi_connected() {
    wpa_cli -i "$IFACE" status 2>/dev/null | grep -q 'wpa_state=COMPLETED'
}

conf_ok() {
    [ -f "$CONF" ] && grep -q 'ssid=' "$CONF"
}

MRPT_HEX="1770"

mrpt_has_client() {
    grep -qiE "^ *[0-9]+: [0-9A-F]{8}:${MRPT_HEX} [0-9A-F]{8}:[0-9A-F]{4} 01" /proc/net/tcp 2>/dev/null
}

mrpt_listening() {
    grep -qiE "^ *[0-9]+: [0-9A-F]{8}:${MRPT_HEX} 00000000:0000 0A" /proc/net/tcp 2>/dev/null
}

FAIL=0
SGRACE=0
EVEREST_RESTARTED=0
MC=0
ML=0

# Singleton guard (guards against racy boot hooks and PID reuse)
if [ -f "$PIDFILE" ]; then
    oldpid=$(cat "$PIDFILE" 2>/dev/null)
    if [ -n "$oldpid" ] && [ "$oldpid" != "$$" ] && kill -0 "$oldpid" 2>/dev/null \
       && grep -qs watchman.sh "/proc/$oldpid/cmdline"; then
        exit 0
    fi
fi
echo "$$" > "$PIDFILE"
trap 'rm -f "$PIDFILE"; exit' TERM INT

log "watchman started (pid $$)"

while true; do
    rotate_log
    prune_logs
    [ -z "$GW" ] && GW=$(ip route 2>/dev/null | awk '/^default/{print $3; exit}')

    # 1. Protect wpa_supplicant.conf
    if conf_ok; then
        if wifi_connected; then
            if [ ! -f "$GOOD" ] || ! cmp -s "$CONF" "$GOOD"; then
                cp "$CONF" "$GOOD" && log "backed up known-good wpa_supplicant.conf"
            fi
        fi
    elif [ -s "$GOOD" ]; then
        cp "$GOOD" "$CONF"
        wpa_cli -i "$IFACE" reconfigure >/dev/null 2>&1
        log "ALERT: restored wpa_supplicant.conf from .good"
    fi

    # 2. Gateway reachability escalation
    if [ -n "$GW" ] && ping -c1 -W2 "$GW" >/dev/null 2>&1; then
        [ "$FAIL" -gt 0 ] && log "connectivity restored after $FAIL failed check(s)"
        FAIL=0
    else
        FAIL=$((FAIL + 1))
        log "ping ${GW:-<no-gw>} failed (consecutive: $FAIL)"
        if [ "$FAIL" -ge 15 ]; then
            log "CRITICAL: $FAIL consecutive failures, rebooting"
            sync; sleep 2; reboot
        elif [ "$FAIL" -ge 8 ]; then
            log "bouncing wifi stack (S66_wifi restart)"
            wpa_cli -i "$IFACE" disconnect >/dev/null 2>&1
            sleep 3
            /etc/init.d/S66_wifi restart >> "$LOG" 2>&1
        elif [ "$FAIL" -ge 3 ]; then
            wpa_cli -i "$IFACE" reconnect >/dev/null 2>&1
        fi
    fi

    # 3. MRPT :6000 listener self-heal (no active nc probe!)
    MC=0; mrpt_has_client && MC=1
    ML=0; mrpt_listening && ML=1
    if [ "$SGRACE" -gt 0 ]; then
        SGRACE=$((SGRACE - 1))
    elif [ "$ML" = "0" ]; then
        if [ ! -f /userdata/debug_mode ]; then
            echo 1 > /userdata/debug_mode; sync
            log "mrpt: recreated /userdata/debug_mode"
        fi
        if pidof everest-server >/dev/null 2>&1; then
            log "mrpt: :6000 not listening while everest alive -> restarting everest-server"
            killall everest-server 2>/dev/null
            SGRACE=6
            EVEREST_RESTARTED=1
        fi
    else
        EVEREST_RESTARTED=0
    fi

    write_status
    sleep "$INTERVAL"
done
