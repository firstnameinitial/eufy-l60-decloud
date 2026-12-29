# Eufy L60 Decloud App

Runs the local `l60_bridge.py` daemon for a rooted **Eufy RoboVac L60 (T2267)** inside Home Assistant OS.

## Prerequisites

1. A rooted Eufy RoboVac L60 with `everest_relay` installed as `/oem/bin/systemApp` (recommended, `everest_mode: true`) — see [ROOTING.md](https://github.com/firstnameinitial/eufy-l60-decloud/blob/main/docs/ROOTING.md) — or legacy stock Tuya local control (`everest_mode: false`).
2. An MQTT broker (Home Assistant's Mosquitto broker is auto-discovered automatically when `mqtt_host` is left blank).

## Configuration

| Option | Default | Description |
|---|---|---|
| `l60_host` | `""` | **Required.** LAN IP address of the RoboVac L60. |
| `everest_mode` | `true` | Connect directly to `everest_relay` (`:6669`). Set `false` for legacy Tuya `:6668` mode. |
| `everest_port` | `6669` | TCP port of `everest_relay` on the vacuum. |
| `mrpt_port` | `6000` | MRPT lidar telemetry port on the vacuum (viewer-only in Everest mode). |
| `www_subdir` | `l60` | Subdirectory under `/config/www/` for `vac_trail.json`, `vac_cleans.json`, `vac_hotspots.json`, `vac_nogo.json`, and rendered maps (served at `/local/<www_subdir>/`). |
| `bags_subdir` | `l60/vac_bags` | Subdirectory under `/share/` for native clean recordings and historical `.ebag` JSONs. |
| `mqtt_prefix` | `l60` | MQTT topic prefix (`l60/state`, `l60/cmd/*`, etc.). |
| `mqtt_host` | `""` | Leave blank to auto-discover Home Assistant's Mosquitto broker. |
| `mqtt_port` | `1883` | MQTT broker port (ignored when auto-discovered). |
| `mqtt_user` / `mqtt_pass` | `""` | Optional external MQTT credentials (ignored when auto-discovered). |
| `ws_token` | `""` | Optional `?token=...` required for the live lidar WebSocket (`:8774`). |
| `l60_pw` | `""` | Vacuum root SSH password (only needed for map refresh / `decloud_tuya` toggle). |
| `l60_dev_id` / `l60_local_key` | `""` | Only needed if `everest_mode: false` (legacy Tuya `:6668`). |
| `failsafe_idle_min` | `60` | Send vacuum home if idle off the dock for this many minutes (`0` disables). |
| `failsafe_low_batt` | `20` | Shorten off-dock idle failsafe to 5 minutes at or below this battery %. |
| `start_timeout_s` | `45` | Raise `START_FAILED_STILL_DOCKED` if a clean command stays on the dock this long. |

## Persistence

- Bridge state (`faults.json`, `nogo.json`, `link.json`, `manual_hotspots.json`) is stored persistently in `/data`.
- Public card data is written to `/config/www/<www_subdir>/` (accessible at `/local/<www_subdir>/`).
- Native clean recordings are saved in `/share/<bags_subdir>/`.

## Optional Map Card

Copy `card/l60-map-card.js` from the repository to `/config/www/l60-map-card.js`, add `/local/l60-map-card.js` as a Lovelace module resource, and add a custom card of type `custom:l60-vacuum-card`.
