#!/usr/bin/with-contenv bashio
set -euo pipefail

L60_HOST="$(bashio::config 'l60_host')"
if [ -z "${L60_HOST}" ]; then
    bashio::exit.nok "l60_host must be set to your vacuum's LAN IP address."
fi

if bashio::config.true 'everest_mode'; then
    EVEREST_MODE="1"
else
    EVEREST_MODE="0"
fi

EVEREST_PORT="$(bashio::config 'everest_port')"
MRPT_PORT="$(bashio::config 'mrpt_port')"
MQTT_PREFIX="$(bashio::config 'mqtt_prefix')"
WWW_SUBDIR="$(bashio::config 'www_subdir')"
BAGS_SUBDIR="$(bashio::config 'bags_subdir')"

MQTT_HOST="$(bashio::config 'mqtt_host')"
MQTT_PORT="$(bashio::config 'mqtt_port')"
MQTT_USER="$(bashio::config 'mqtt_user')"
MQTT_PASS="$(bashio::config 'mqtt_pass')"

if [ -z "${MQTT_HOST}" ]; then
    if bashio::services.available "mqtt"; then
        MQTT_HOST="$(bashio::services mqtt 'host')"
        MQTT_PORT="$(bashio::services mqtt 'port')"
        MQTT_USER="$(bashio::services mqtt 'username')"
        MQTT_PASS="$(bashio::services mqtt 'password')"
        bashio::log.info "Using Home Assistant MQTT service at ${MQTT_HOST}:${MQTT_PORT}"
    else
        MQTT_HOST="core-mosquitto"
        MQTT_PORT="${MQTT_PORT:-1883}"
        bashio::log.warning "MQTT service not discovered; falling back to ${MQTT_HOST}:${MQTT_PORT}"
    fi
fi

WWW_DIR="/homeassistant/www/${WWW_SUBDIR#/}"
BAGS_DIR="/share/${BAGS_SUBDIR#/}"
mkdir -p /data "${WWW_DIR}" "${BAGS_DIR}"

# One-time migration from standalone /config/l60 state files if /data is fresh
if [ ! -f /data/nogo.json ] && [ -d /homeassistant/l60 ]; then
    for f in faults.json nogo.json link.json manual_hotspots.json; do
        if [ -f "/homeassistant/l60/${f}" ] && [ ! -f "/data/${f}" ]; then
            cp "/homeassistant/l60/${f}" "/data/${f}"
            bashio::log.info "Migrated ${f} from /config/l60 into /data"
        fi
    done
fi

export L60_DIR="/data"
export L60_HOST
export EVEREST_MODE
export EVEREST_PORT
export MRPT_PORT
export WWW_DIR
export BAGS_DIR
export WS_PORT="8774"
export WS_TOKEN="$(bashio::config 'ws_token')"
export MQTT_HOST
export MQTT_PORT
export MQTT_USER
export MQTT_PASS
export MQTT_PREFIX
export L60_PW="$(bashio::config 'l60_pw')"
export L60_DEV_ID="$(bashio::config 'l60_dev_id')"
export L60_LOCAL_KEY="$(bashio::config 'l60_local_key')"
export FAILSAFE_IDLE_MIN="$(bashio::config 'failsafe_idle_min')"
export FAILSAFE_LOW_BATT="$(bashio::config 'failsafe_low_batt')"
export START_TIMEOUT_S="$(bashio::config 'start_timeout_s')"
export PYTHONUNBUFFERED="1"

# Startup backfill + periodic floor-plan refresh (when L60_PW is configured)
(
    python3 /app/bridge/l60_bag.py --pipeline --bags "${BAGS_DIR}" --www "${WWW_DIR}" --l60 /data || true
    if [ -n "${L60_PW}" ]; then
        while true; do
            sleep 1800
            if grep -q '"offline_since":null' /data/link.json 2>/dev/null || [ ! -f /data/link.json ]; then
                python3 /app/bridge/l60_map_refresh.py --v3 || true
            fi
        done
    fi
) &

bashio::log.info "Starting Eufy L60 Decloud bridge (host=${L60_HOST}, everest_mode=${EVEREST_MODE}, www=${WWW_DIR})"
exec python3 -u /app/bridge/l60_bridge.py
