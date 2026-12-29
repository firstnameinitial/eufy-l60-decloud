# `.ebag` recording format and native replacement (`l60_recorder.py`)

## Background: what `.ebag` files are

On stock firmware, vendor `cloud_cli` (`debug_svc.recorder`) writes rolling ~4-hour black-box recordings to `/userdata/system/record/<mac>/bags/R0000NN_<start>~<end>.ebag` (`eros.bag` v1). They carry the robot's true map-frame track, clean records, status transitions, and device faults — which `eufy_l60_decloud/bridge/l60_bag.py` decodes into:

- `vac_cleans.json` — historical clean list and simplified paths for the map card.
- `vac_hotspots.json` — clustered struggle hotspots (motion stalls, heading reversals, and positioned faults) that feed `l60_store.py`'s automatic away-mode no-go avoidance layer.
- `faults.json` — positioned fault journal.

## How `EVEREST_MODE=1` replaces `.ebag` without `cloud_cli`

When vendor `cloud_cli` is replaced by `device/cloud_cli.stub`, no new `.ebag` files are written on the robot (saving RAM and flash wear). Instead, `eufy_l60_decloud/bridge/l60_recorder.py` records each clean directly on the Home Assistant host from `everest-server`'s native IPC stream (`cmd=400` status/faults, `cmd=80` map-frame poses, `cmd=81` path resets):

1. Tracks clean start/end, mode, battery, distance, and full map-frame pose history.
2. Maintains a stationary-dwell heartbeat while actively cleaning (excluding intentional owner pauses) so stalls are still caught even if the robot wedges and stops emitting pose updates.
3. Runs `l60_bag.detect_struggle()` (same `dwell` ≥ 25 s in a 0.30 m circle and `shuffle` ≥ 5 reversals > 140° in 1 m / 60 s heuristics).
4. Writes `E<YYYY-MM-DDTHH-MM-SS>_everest.json` in `l60_bag.py`'s exact v2 JSON schema into `BAGS_DIR` alongside any historical decoded `.ebag` archives.
5. Triggers `l60_bag.pipeline()` immediately on clean completion, updating `vac_cleans.json`, `vac_hotspots.json`, and pushing any newly promoted away-mode problem zones (`count >= 2`) to the vacuum via `cmd=72`.

## Vendor `.ebag` container reference (for decoding historical archives)

```
0x000  "eros.bag"            magic (8 bytes)
0x008  uint32 version        (1)
0x00C  uint32 header_len
0x010  BagHeader protobuf    zero-padded to 0x400
0x400  records...            until EOF or all-zero header
```

Each record begins with a 16-byte little-endian header:

| Offset | Type | Meaning |
|---|---|---|
| `0` | `uint8` | `kind`: `1` channel def, `2` log line, `3` IPC message, `4` shm stream blob, `5` data snapshot |
| `1` | `uint8` | `sub` stream ID for `kind == 4` (`0` map+dock, `2` path points, `3` pose, `8` post-reset point, `9` CleanRecordWrap) |
| `2` | `uint16` | Channel ID (`kind` 1/3/5) |
| `4` | `uint32` | Payload length |
| `8` | `uint64` | Timestamp in nanoseconds (local wall clock encoded as UTC) |

**Path point encoding (`kind=4, sub=2/8`):** 5 bytes per point — `x` and `y` as big-endian `uint16` (bit 15 = sign, bits 0–14 = magnitude in cm in the device map frame), followed by `flags` (`bit 4` = new segment / pen up, `bits 2..3` = `0` clean / `3` travel).

**Coordinate frame note:** Both `.ebag` poses and `everest-server` `cmd=80` poses use the **device map frame** (matching `scheme_data.info1` / `vacuum_map.json` and `cmd=72` no-go zones). By contrast, MRPT `:6000` type-306 poses are drifting odometry and should never be used for fault positioning or dock-failsafe distance checks.

Decode any archived `.ebag` manually with:
```sh
python3 eufy_l60_decloud/bridge/l60_bag.py /path/to/R000100.ebag --pretty -o out.json
```
