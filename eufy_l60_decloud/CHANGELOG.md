# Changelog

## 1.1.0

- Packaged the bridge as a Home Assistant App (Add-on) repository with automatic Mosquitto service discovery and persistent `/data` storage.
- Fixed `cmd=80` pose decoding for `everest-server`'s live 21-byte binary pose struct (`<IIBfff`), restoring live map location, cleaning trail (`vac_trail.json`), and native clean recording paths.
- Fixed `WorkingMode` `36` / `37` (`CAppMoppingState` global auto clean / paused) so HA reports `cleaning` / `paused` accurately instead of `returning`.
- Fixed pause/resume flow: `l60/cmd/start` while paused now resumes the active zone/room/auto job with `CtrlValue=1` instead of aborting into a fresh auto clean; added `l60/cmd/stop` (`CleanType=0, CtrlValue=0`).
- Fixed `FaultCode=2103` (normal charging status) no longer triggering a false `CANNOT_RECHARGE_IN_BASE` error on dock return.

## 1.0.0

- Initial public release of `everest_relay`, `l60_bridge.py` (`EVEREST_MODE=1`), native clean recorder (`l60_recorder.py`), and Lovelace map card.
