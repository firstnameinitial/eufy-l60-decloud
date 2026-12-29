# Rooting, overlay persistence, and rollback (Eufy RoboVac L60 / T2267)

## Hardware overview

- **SoC:** SigmaStar ARMv7 Cortex-A7, 128 MB RAM, Linux 4.9.84, BusyBox userland.
- **Storage:** Read-only SquashFS root (`/`) and factory `/oem` partition, plus writable UBIFS `/userdata` (~54 MB).
- **Process layout:** `/etc/init.d/S66_wifi` brings up `wlan0` (`wpa_supplicant` + `udhcpc`) before `/etc/init.d/S90robotManage.sh` starts `/oem/bin/Monitor`. `Monitor` spawns and respawns `everest-server`, `systemApp`, and `cloud_cli`. `/oem/bin/watchdog` only feeds `/dev/watchdog` and does not depend on `systemApp` or `cloud_cli`.

## Prerequisite: root shell access

Obtaining an initial root shell on your own L60 is outside the scope of the runtime scripts here. Publicly documented research on 3irobotix/Eufy T2267 firmware describes local maintenance paths (such as the local voice-pack update handler and Wi-Fi setup paths) that allow placing vendor debug flag files under `/userdata/` without opening the enclosure or soldering UART headers.

Once you have a root shell on the device, two built-in vendor init hooks provide clean, reversible persistence without modifying the read-only root or factory `/oem` flash partitions:

## Vendor persistence flags

| Flag file | Effect at boot |
|---|---|
| `/userdata/adb_mode` | `/etc/init.d/S50sshd` starts OpenSSH (`PermitRootLogin yes`). Legacy RSA host/key algorithms are required by modern OpenSSH clients (`-o HostKeyAlgorithms=+ssh-rsa -o PubkeyAcceptedAlgorithms=+ssh-rsa`). Isolate SSH to your management/IoT VLAN and consider key-based auth or a custom `/etc/shadow` overlay rather than leaving the vendor default root password exposed. |
| `/userdata/sys_debug_mode` | `/etc/init.d/S88scinit` bind-mounts `/userdata/debug_dir/oem` read-write over `/oem`, shadowing factory `/oem` cleanly while leaving the factory flash partition intact. |
| `/userdata/debug_mode` | Enables `everest-server`'s local MRPT telemetry server on TCP `:6000` (used on demand for live lidar). |
| `/userdata/decloud_tuya` | Tells `device/decloud.sh` to blackhole all routed IPv4 space outside the vacuum's own subnet (`1.0.0.0/8`..`128.0.0.0/1`). For multi-VLAN setups where Home Assistant is on another subnet, use a router egress block or add a specific route to HA. |

## Preparing the writable `/oem` overlay

1. Create `/userdata/adb_mode` and `/userdata/sys_debug_mode`, then reboot once so `S88scinit` populates and bind-mounts `/userdata/debug_dir/oem` over `/oem`.
2. Confirm the mount is active:
   ```sh
   mount | grep ' on /oem '
   # expected: ubi0:userdata on /oem type ubifs (rw,relatime)
   ```
3. **Back up stock binaries off-device** (do not store copies inside `/userdata`, which has limited free space):
   - `/userdata/debug_dir/oem/bin/systemApp`
   - `/userdata/debug_dir/oem/bin/cloud_cli`
4. Verify SHA256 hashes of your off-device backups before replacing anything.

## Boot hooks for `watchman.sh` and `decloud.sh`

Copy `device/watchman.sh` and `device/decloud.sh` to `/userdata/` (`chmod 755`, Unix LF line endings) and launch them from `/oem/sdk/insmod.sh` (which resides inside the writable `/oem` overlay):

```sh
[ -x /userdata/watchman.sh ] && nohup /userdata/watchman.sh </dev/null >/dev/null 2>&1 &
[ -x /userdata/decloud.sh ]  && nohup /userdata/decloud.sh  </dev/null >/dev/null 2>&1 &
```

## Rollback

- **Restore stock binaries inside overlay:** copy your backed-up `systemApp` and `cloud_cli` back to `/userdata/debug_dir/oem/bin/` (`chmod 755`), set `EVEREST_MODE=0` in `config.env`, and reboot.
- **Revert completely to factory `/oem`:** delete `/userdata/sys_debug_mode` and reboot. The factory `/oem` partition is never written to.
