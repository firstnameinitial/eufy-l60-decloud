#!/bin/sh
# decloud.sh - Route-layer WAN isolation + local NTP sync for rooted Eufy RoboVac L60
# Lives in /userdata/decloud.sh (persistent). Hooked at boot from /oem/sdk/insmod.sh.
#
# When /userdata/decloud_tuya exists, blackholes all routed IPv4 space outside the
# vacuum's own LAN subnet using eight non-zero prefixes (1.0.0.0/8 .. 128.0.0.0/1).
# Note: if Home Assistant sits on a different VLAN/subnet, add an explicit host/subnet
# route via your gateway or enforce WAN isolation at your router firewall instead. Avoids 0.0.0.0/1 because vendor CNetCheckControl mistakes any
# destination-0 route in /proc/net/route for the default gateway.
#
# Syncs wall-clock time from the local router (or NTP_SERVER if set) so logs and
# timestamps remain valid on a completely offline vacuum.

NTP_SERVER="${NTP_SERVER:-$(ip route 2>/dev/null | awk '/^default/{print $3; exit}')}"
WAN_BLOCKS="1.0.0.0/8 2.0.0.0/7 4.0.0.0/6 8.0.0.0/5 16.0.0.0/4 32.0.0.0/3 64.0.0.0/2 128.0.0.0/1"
LEGACY_ZERO="0.0.0.0/1"

# Initial NTP sync after Wi-Fi comes up
(
    for _ in $(seq 1 60); do
        srv="${NTP_SERVER:-$(ip route 2>/dev/null | awk '/^default/{print $3; exit}')}"
        [ -n "$srv" ] && ntpd -n -q -p "$srv" >/dev/null 2>&1 && break
        sleep 5
    done
) &

while true; do
    srv="${NTP_SERVER:-$(ip route 2>/dev/null | awk '/^default/{print $3; exit}')}"
    [ -n "$srv" ] && ntpd -n -q -p "$srv" >/dev/null 2>&1 &

    ip route del blackhole "$LEGACY_ZERO" 2>/dev/null
    for net in $WAN_BLOCKS; do
        if [ -f /userdata/decloud_tuya ]; then
            ip route add blackhole "$net" 2>/dev/null
        else
            ip route del blackhole "$net" 2>/dev/null
        fi
    done

    sleep 1800
done
