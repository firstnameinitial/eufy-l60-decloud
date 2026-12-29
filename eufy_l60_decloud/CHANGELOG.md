# Changelog

## 1.1.3

- Stop any active/paused clean before starting a new `zone_clean`, `goto`, `room_clean`, or `spot` command so `everest-server` enters the new target instead of resuming the previous paused zone.

## 1.1.2

- Fixed HA App `bashio` Supervisor API access (`#!/usr/bin/with-contenv bashio` + `hassio_api: true`).

## 1.1.1

- Added automatic one-time migration of standalone `/config/l60/*.json` state files into `/data`.
- Added startup `l60_bag.py --pipeline` backfill and 30-minute `l60_map_refresh.py --v3` background refresh (when `l60_pw` is configured) inside the App.

## 1.1.0

- Packaged the bridge as a Home Assistant App (Add-on) repository with automatic Mosquitto service discovery and persistent `/data` storage.
- Fixed `cmd=80` pose decoding for `everest-server`'s live 21-byte binary pose struct (`<IIBfff`), restoring live map location, cleaning trail (`vac_trail.json`), and native clean recording paths.
- Fixed `WorkingMode` `36` / `37` (`CAppMoppingState` global auto clean / paused) so HA reports `cleaning` / `paused` accurately instead of `returning`.
- Fixed pause/resume flow: `l60/cmd/start` while paused now resumes the active zone/room/auto job with `CtrlValue=1` instead of aborting into a fresh auto clean; added `l60/cmd/stop` (`CleanType=0, CtrlValue=0`).
- Fixed `FaultCode=2103` (normal charging status) no longer triggering a false `CANNOT_RECHARGE_IN_BASE` error on dock return.

## 1.0.0

- Initial public release of `everest_relay`, `l60_bridge.py` (`EVEREST_MODE=1`), native clean recorder (`l60_recorder.py`), and Lovelace map card.
