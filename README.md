# eufy-l60-decloud

**Independent project, not affiliated with or endorsed by Anker, Eufy, or 3irobotix.
Modifying `/oem` or device files can brick your vacuum. Back up stock binaries off-device first. No warranty.**

Fully local replacement control stack and Home Assistant integration for a rooted **Eufy RoboVac L60 (T2267)** (SigmaStar ARMv7 SoC, 128 MB RAM, 3irobotix `everest-server`).

Replaces vendor `/oem/bin/systemApp` (7.3 MB) and `/oem/bin/cloud_cli` (3.1 MB) inside the writable `/userdata/debug_dir/oem` overlay with a 436 KB static C Unix-socket-to-TCP relay (`everest_relay`), shifting all bridge, MQTT discovery, map rendering, clean recording, and automatic struggle-zone avoidance to Home Assistant.

- **Zero cloud runtime dependency** — survives cold reboots with WAN completely blackholed.
- **~41 MB RAM and ~16 MB flash freed** on the robot (from ~8 MB free RAM to ~49 MB free on a 128 MB device).
- **Local consumables, voltage, temperature, and map-frame pose** directly from `everest-server` (previously hidden behind cloud-only Tuya DPs).
- **Automatic problem-zone detection & avoidance** — records every clean natively (`l60_recorder.py`), clusters repeated dwells, shuffles, and positioned faults into hotspots, and pushes away-mode no-go zones directly via `cmd=72`.
- **Viewer-only MRPT `:6000`** — stays closed while no live lidar viewer is open, eliminating idle traffic and the `CEntityTcp::closeThreads()` socket wedge.
- **Reversible** — factory read-only `/oem` partition stays intact underneath `/userdata/debug_dir/oem`; legacy Tuya `:6668` mode remains available via `EVEREST_MODE=0`.

## Architecture

```
                         Eufy RoboVac L60 (ARMv7, 128 MB RAM)
  ┌──────────────────────────────────────────────────────────────────────┐
  │ everest-server (SLAM / navigation / motors / lidar)                  │
  │   ├── /tmp/everest_sock ──▶ everest_relay (as /oem/bin/systemApp)    │
  │   │                           └── TCP :6669 (CMsgHead + protobuf)    │
  │   └── TCP :6000 (MRPT lidar, viewer-only, closed when idle)          │
  │ cloud_cli.stub (as /oem/bin/cloud_cli, keeps Monitor happy)          │
  │ watchman.sh + decloud.sh (Wi-Fi guard, WAN blackhole, local NTP)     │
  └───────────────────────────────┬──────────────────────────────────────┘
                                  │ LAN (TCP :6669, on-demand :6000, SCP maps)
                                  ▼
                       Home Assistant Host (Python 3, stdlib only)
  ┌──────────────────────────────────────────────────────────────────────┐
  │ eufy_l60_decloud/bridge/l60_bridge.py (HA App or standalone)         │
  │   ├── everest_proto.py  (CMsgHead + DevAppMessages codec & faults)   │
  │   ├── l60_recorder.py   (native clean logs -> l60_bag.py pipeline)   │
  │   ├── l60_store.py      (fault journal, canonical no-go, failsafe)   │
  │   ├── l60_trail.py      (live map-frame cleaning track)              │
  │   └── l60_map_refresh.py + l60_floorplan_v3.py (floor-plan render)   │
  │         │                                         │                  │
  │         ▼                                         ▼                  │
  │   MQTT discovery (l60/*)               card/l60-map-card.js          │
  └──────────────────────────────────────────────────────────────────────┘
```

## Why not Valetudo?

1. **RAM ceiling (128 MB total):** Even after removing vendor `systemApp` and `cloud_cli`, `everest-server` with Cartographer SLAM uses ~73 MB, leaving ~49 MB of headroom for map/relocalisation spikes. Running a Node.js Valetudo process (~45–60 MB RSS) on-device risks OOM-killing SLAM mid-clean.
2. **No upstream backend:** Valetudo does not implement a 3irobotix/Eufy `everest-server` backend (`CMsgHead` over `/tmp/everest_sock`), so the protocol work had to be built from scratch regardless.
3. **Thinnest possible on-device footprint:** `everest_relay` is a single-threaded, dependency-free static C binary (<1 MB RSS, zero heap churn after startup). All higher-level state — MQTT, map rendering, clean history, struggle-zone clustering, and dock failsafe — runs off-device on the Home Assistant host.

## Repository layout

| Path | Role |
|---|---|
| `device/everest_relay.c` | Static ARMv7 C relay (`/tmp/everest_sock` ↔ TCP `:6669`), frame cache, `cmd=401` heartbeat. |
| `device/Makefile` | Host and static ARMv7 cross-compilation targets (`make docker-arm` needs only Docker). |
| `device/cloud_cli.stub` | Minimal sleep stub for `/oem/bin/cloud_cli` so vendor `Monitor` does not crash-loop it. |
| `device/watchman.sh` | On-device Wi-Fi protection, log pruning (keeps 20 MB free on `/userdata`), and `:6000` listener self-heal (no active `:6000` probes). |
| `device/decloud.sh` | Optional route-layer WAN blackhole + local gateway NTP sync. |
| `repository.yaml` | Home Assistant App (Add-on) repository manifest. |
| `eufy_l60_decloud/` | Home Assistant App wrapper (`config.yaml`, `build.yaml`, `Dockerfile`, `run.sh`, `DOCS.md`). |
| `eufy_l60_decloud/bridge/l60_bridge.py` | Main daemon (`EVEREST_MODE=1` default; legacy Tuya `:6668` optional via `EVEREST_MODE=0`). |
| `eufy_l60_decloud/bridge/everest_proto.py` | `CMsgHead` framing, `DevAppMessages` protobuf / binary pose codec, and fault translation. |
| `eufy_l60_decloud/bridge/l60_recorder.py` | Native clean session recorder feeding `l60_bag.py --pipeline` (replaces `.ebag` files). |
| `eufy_l60_decloud/bridge/l60_bag.py` | Historical `.ebag` decoder + unified clean-history and struggle-hotspot clustering pipeline. |
| `eufy_l60_decloud/bridge/l60_store.py` | Persistent fault journal, canonical no-go store (home/away profiles), and off-dock failsafe. |
| `eufy_l60_decloud/bridge/l60_trail.py` | Atomic live map-frame trail writer (`vac_trail.json`). |
| `eufy_l60_decloud/bridge/l60_map_refresh.py` | Floor-plan & room renderer from `everest-server` files (`scheme_data.info1`, `.plan`). |
| `eufy_l60_decloud/bridge/config.example.env` | Standalone configuration template. |
| `card/l60-map-card.js` | Self-contained Lovelace card (rooms, zone/spot clean, no-go editor, live trail, hotspots). |
| `docs/ROOTING.md` | Prerequisites, vendor overlay flags (`/userdata/{adb_mode,sys_debug_mode}`), and rollback. |
| `docs/EVEREST_PROTOCOL.md` | Native `/tmp/everest_sock` wire framing, command IDs, protobuf fields, and fault table. |
| `docs/EBAG_FORMAT.md` | Vendor `.ebag` (`eros.bag`) recording format and how `l60_recorder.py` replaces it. |
| `tests/run.sh` | Host test suite (C relay compile + loopback + Python codec/store/recorder/bridge tests). |

## Quickstart

### 1. Prerequisites & device preparation
See [docs/ROOTING.md](docs/ROOTING.md) for SSH access, enabling the writable `/userdata/debug_dir/oem` overlay (`/userdata/sys_debug_mode`), and backing up stock binaries.

### 2. Build and install on the L60
```sh
cd device
make docker-arm    # produces everest_relay.armv7 (or `make arm` with arm-linux-gnueabihf-gcc)
```
Back up `/userdata/debug_dir/oem/bin/{systemApp,cloud_cli}` off-device and verify SHA256 hashes before replacing:
```sh
# On the L60 (after copying everest_relay.armv7 to /userdata/bin/everest_relay):
kill -STOP $(pidof Monitor)
killall systemApp cloud_cli 2>/dev/null
cp /userdata/bin/everest_relay /userdata/debug_dir/oem/bin/systemApp
chmod 755 /userdata/debug_dir/oem/bin/systemApp
cp /userdata/bin/cloud_cli.stub /userdata/debug_dir/oem/bin/cloud_cli
chmod 755 /userdata/debug_dir/oem/bin/cloud_cli
sync && reboot
```
Install `device/watchman.sh` and `device/decloud.sh` in `/userdata/` and hook them from `/oem/sdk/insmod.sh`.

### 3. Run the Home Assistant bridge

**Option A — Home Assistant App / Add-on (Recommended for HAOS):**
1. In Home Assistant, go to **Settings → Apps (Add-ons) → App Store → ⋮ → Repositories** and add:
   ```
   https://github.com/firstnameinitial/eufy-l60-decloud
   ```
2. Install **Eufy L60 Decloud**, set `l60_host` to your vacuum's LAN IP (Mosquitto is auto-discovered), and start the App.

**Option B — Standalone Python (HA Core / Container / Linux host):**
The bridge uses Python 3 standard library only (no pip packages required):
```sh
mkdir -p /config/l60 /config/www/l60 /share/l60/vac_bags
cp eufy_l60_decloud/bridge/* /config/l60/
cp /config/l60/config.example.env /config/l60/config.env
# Edit /config/l60/config.env: set L60_HOST, MQTT_*, L60_PW
sh /config/l60/l60_supervisor.sh &
```
Optional Lovelace map card: copy `card/l60-map-card.js` to `/config/www/l60-map-card.js`, register it as a dashboard resource (`/local/l60-map-card.js`), and add a custom card of type `custom:l60-vacuum-card`.

### 4. Rollback
Two independent recovery paths:
- **Overlay restore:** copy your backed-up stock `systemApp` and `cloud_cli` back to `/userdata/debug_dir/oem/bin/`, set `EVEREST_MODE=0` in `config.env`, and reboot the vacuum.
- **Factory `/oem` restore:** remove `/userdata/sys_debug_mode` on the vacuum and reboot — init reverts `/oem` to the untouched read-only squashfs partition.

## Testing

```sh
sh tests/run.sh
```
Compiles `everest_relay` on the host (if a C compiler is present), runs an end-to-end relay loopback test, and executes offline tests for `everest_proto`, `l60_store`, `l60_recorder` (dwell/shuffle/fault clustering + pause exclusion + away-mode auto-avoid push), and `l60_bridge`.

## Notes & limitations

- **Network exposure:** `everest_relay` (`:6669`), `everest-server`'s MRPT telemetry port (`:6000`), and the optional live-lidar WebSocket (`:8774`, set `WS_TOKEN` in `config.env`) have no TLS and are intended for a trusted LAN / IoT VLAN only.
- **Watchman ping check:** `device/watchman.sh` pings the default gateway every 60 s and reboots after 15 consecutive failures; ensure your router answers ICMP echo on the vacuum's subnet (or set `WATCHMAN_GW` to a host that does).
- **SSH helpers:** `eufy_l60_decloud/bridge/l60_ssh.py` and `l60_scp.py` disable strict host-key checking for the robot's legacy OpenSSH server; keep the robot on a trusted management/IoT segment.
- **Home Assistant `/local/` files:** rendered floor plans, trails, clean history, and home/away no-go profiles are written to `WWW_DIR` (`/config/www/l60`, served under `/local/l60/` without authentication). Keep this in mind if your Home Assistant instance is exposed to the internet.
- Room-table edits (`merge` / `divide` / `rename` via Tuya DP170) are only wired for `EVEREST_MODE=0`; normal day-to-day cleaning, room selection, zones, no-go zones, fan, BoostIQ, volume, locate, consumables, live trails, and auto-avoid hotspots all run natively in `EVEREST_MODE=1`.

## License

GPL-3.0-only. See [LICENSE](LICENSE).
