#!/bin/sh
set -eu

ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
PY=${PYTHON:-python3}

echo "=== 1. Python codec, store, recorder, and bridge selftests ==="
PYTHONPATH="$ROOT/bridge" "$PY" "$ROOT/bridge/everest_proto.py"
PYTHONPATH="$ROOT/bridge" "$PY" "$ROOT/bridge/l60_store.py"
PYTHONPATH="$ROOT/bridge" "$PY" "$ROOT/bridge/l60_recorder.py"
PYTHONPATH="$ROOT/bridge" "$PY" "$ROOT/bridge/l60_bridge.py" --selftest

echo "=== 2. Host build + loopback test for everest_relay.c ==="
if command -v cc >/dev/null 2>&1; then
    make -C "$ROOT/device" host
    PYTHONPATH="$ROOT/bridge" "$PY" - "$ROOT/device/everest_relay.host" << 'PY'
import os, socket, struct, subprocess, sys, tempfile, time
import everest_proto as EP

relay_bin = sys.argv[1]
td = tempfile.mkdtemp()
usock = os.path.join(td, "everest.sock")
logp = os.path.join(td, "relay.log")

# Pick an ephemeral TCP port
probe = socket.socket()
probe.bind(("127.0.0.1", 0))
port = probe.getsockname()[1]
probe.close()

proc = subprocess.Popen([relay_bin, "-u", usock, "-p", str(port), "-l", logp])
try:
    for _ in range(30):
        if os.path.exists(usock):
            break
        time.sleep(0.1)
    assert os.path.exists(usock), "unix socket not created"

    # Connect mock everest-server on unix socket
    u = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    u.settimeout(3.0)
    u.connect(usock)
    # Expect immediate cmd=401 heartbeat from relay
    up = EP.FrameParser()
    hb_frames = up.feed(u.recv(4096))
    assert any(c == 401 for c, *_ in hb_frames), f"expected cmd=401 heartbeat, got {hb_frames}"

    # Push a cmd=400 WorkStatus; expect cmd=401 reply
    ws_pb = EP.pb_u32(1, 1) + EP.pb_u32(3, 0) + EP.pb_u32(4, 200) + EP.pb_u32(5, 1) + EP.pb_u32(7, 2105) + EP.pb_u32(8, 3)
    u.sendall(EP.pack_frame(400, ws_pb))
    hb2 = up.feed(u.recv(4096))
    assert any(c == 401 for c, *_ in hb2), f"expected cmd=401 reply to cmd=400, got {hb2}"

    # Connect LAN bridge client and verify cached cmd=0 + cmd=400 replay
    t = socket.create_connection(("127.0.0.1", port), timeout=3.0)
    t.settimeout(3.0)
    tp = EP.FrameParser()
    got = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0 and len(got) < 2:
        got += tp.feed(t.recv(4096))
    cmds = [c for c, *_ in got]
    assert 0 in cmds and 400 in cmds, f"expected cached [0, 400], got {cmds}"

    # Send cmd=504 from LAN -> verify arrives at mock everest-server
    t.sendall(EP.pack_frame(504, b"", serialno=77))
    rx = up.feed(u.recv(4096))
    assert any(c == 504 and s == 77 for c, s, *_ in rx), f"expected cmd=504 on unix, got {rx}"

    t.close()
    u.close()
    print("everest_relay loopback test OK")
finally:
    proc.terminate()
    proc.wait(timeout=5)
PY
    rm -f "$ROOT/device/everest_relay.host"
else
    echo "SKIP: no host C compiler (cc) found"
fi

echo "=== All host tests passed ==="
