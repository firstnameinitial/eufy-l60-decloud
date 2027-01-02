# Native `everest-server` IPC protocol (`/tmp/everest_sock`)

Documented from offline analysis of `everest-server` and live protocol verification on the Eufy RoboVac L60 (T2267).

## Transport and framing

- **Socket:** Unix stream socket `/tmp/everest_sock`. `everest_relay` (installed as `/oem/bin/systemApp`) is the server; `everest-server` (`CMsgClient`) connects as client and automatically reconnects every 2 s if disconnected.
- **Header (`CMsgHead`, 32 bytes, little-endian `<IiiiQII`):**

| Offset | Type | Field | Notes |
|---|---|---|---|
| `0x00` | `uint32` | `magic` | `0x5867A9B0` |
| `0x04` | `int32` | `cmd` | Command ID |
| `0x08` | `int32` | `len` | Payload byte length (client→everest max `4064` B) |
| `0x0C` | `int32` | `serialno` | Sequence number echoed in responses |
| `0x10` | `uint64` | `ts` | Timestamp (ms) |
| `0x18` | `uint32` | `buf_ptr` | `0` on wire |
| `0x1C` | `uint32` | `pad` | `0` on wire |

Payloads are `DevAppMessages` protobuf messages (no extra length prefix inside `CMsgHead`).

## 60-second keepalive requirement (`cmd=401`)

`everest-server` runs `CManagerSocket::checkSocketOnline()` with a 60-second `CCountDownOnce` timer. If no `cmd=401` (`DeviceHeartBeatCmd`) arrives within 60 s, `everest-server` closes and reconnects `/tmp/everest_sock`.

`everest_relay` handles this autonomously on-device by sending `cmd=401` (`net_status=1, ota_status=0, system_time_status=1, voice_upgrade_status=0`, 8-byte protobuf `08 01 10 00 18 01 20 00`) on socket connect and on every incoming `cmd=400`, keeping the IPC link stable even when Home Assistant is offline.

## Command IDs

| Cmd | Direction | Protobuf / Payload | Role |
|---|---|---|---|
| `0` | Bridge ↔ Relay | `len=0` → `uint32 connected` | Relay-local health check (not forwarded to `everest-server`). |
| `1` / `2` | Bridge → Everest | `DeviceCleanCtrl` | Normal clean control: `CleanType` `0`=stop/idle, `1`=auto, `2`=edge, `3`=spot, `4`=dock, `9`=selected rooms (`RoomIds=[dp_id+9]`, runs as `WorkingMode` `36`/`37`); `CtrlValue` `0`=stop, `1`=start/resume, `2`=pause. |
| `3` / `4` | Bridge → Everest | `DeviceCleanCtrl` | Remote joystick control. |
| `5` / `6` | Bridge → Everest | `DeviceCleanCtrl` | Rich clean control: `CleanType` `0`=idle, `6`=zone/area, `7`=drive to a point (`handleMapIDSetNavigationTargetReq`; **not** rooms: with `RoomIds` it is dropped without a reply); `CtrlValue` `1`=start/resume, `2`=pause. |
| `72` / `73` | Bridge → Everest | `DeviceSetAreas` | Full replace of virtual walls (`type=1`, 2 pts) and forbidden no-go boxes (`type=2`, 4 pts), coordinates in map-frame metres (`float`). Empty `areas` clears all zones. |
| `74` / `75` | Bridge → Everest | `DeviceSetAreas` | Set zone-clean rectangle(s) (`map_id=0`, `type=0`, 4 corners in map metres). Follow with `cmd=5` (`CleanType=6, CtrlValue=1`). |
| `78` / `79` | Everest → Bridge | Compressed map | Global / memory map notifications. |
| `80` | Everest → Bridge | 21-byte binary `<IIBfff` | Native **map-frame** pose stream: `map_id:u32`, `pose_id:u32`, `kind:u8`, `x:f32` (m), `y:f32` (m), `phi:f32` (rad). |
| `81` | Everest → Bridge | Empty | Path reset notification (start of new track). |
| `82` | Everest → Bridge | Clean result | Clean completion summary. |
| `200` / `201` | Bridge → Everest | `DeviceCleanConfig` | User settings: `1:RepeatClean`, `3:CarpetTurbo`, `25:BlowerLevel` (`0`=Quiet, `1`=Standard, `2`=Turbo, `3`=Max), `29:Volume` (`0..100`). |
| `214` | Bridge → Everest | Empty | Locate beep (`SeekLocationReq`). |
| `400` | Everest → Bridge | `DeviceMapIDWorkStatusInfo` | Periodic status push (~every 5 s): working mode, battery, charge state, fault code, fan, BoostIQ, volume, voltage, temperature. |
| `401` | Relay → Everest | `DeviceHeartBeatCmd` | Keepalive reset (resets 60 s timeout). |
| `504` / `505` | Bridge ↔ Everest | `DeviceConsumablesParam` | Local consumables runtime (`1:rolling_brush`, `2:side_brush`, `3:filter_mesh`, `4:mop`, `5:water_tank`, `6:sensor`, `7:dustbag`). |

## Field scaling (`cmd=400`)

- **Battery (field 4):** when `> 100`, subtract `100` (e.g. `200` = `100%` while charging).
- **ChargeState (field 5):** `1` = on dock / charging.
- **Voltage (field 54):** millivolts (`16500` → `16.50 V`).
- **Temperature (field 55):** millidegrees Celsius (`25000` → `25.0 °C`).
- **WorkingMode (field 3):** `0` = idle/docked, `5` = returning (`CAppGoChargeState`), `30`/`31` = zone clean / paused (`CAppLocalCleanState`), `36`/`37` = global auto clean / paused (`CAppMoppingState`), `25`/`26` = room clean / paused.
- **FaultCode (field 7):** `2100..2199` are operational status codes (`2103` charging, `2104` returning, `2105` charged, `2108` relocating, `2110` starting). Real fault codes (`500..3000` outside `21xx`) map to standard Eufy error/prompt codes in `eufy_l60_decloud/bridge/everest_proto.py` (`EVEREST_FAULT_TO_EUFY`).
