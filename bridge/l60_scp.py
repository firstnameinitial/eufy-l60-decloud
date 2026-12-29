#!/usr/bin/env python3
"""SCP file transfer helper for a rooted Eufy L60 (legacy crypto, pty password helper).
Reads L60_HOST / L60_PW from environment or sibling config.env.
Usage: l60_scp.py REMOTE:/path/on/l60 /local/path   (or reverse to push)
"""
import os
import pty
import select
import sys
import time


def _load_env():
    cfg = {}
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.env")
    if os.path.exists(path):
        for line in open(path, encoding="utf-8"):
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                cfg[k.strip()] = v.strip()
    return cfg


def main():
    if len(sys.argv) < 3:
        sys.stderr.write("Usage: l60_scp.py <src> <dst> (use REMOTE: prefix for L60)\n")
        sys.exit(2)
    cfg = _load_env()
    host = os.environ.get("L60_HOST") or cfg.get("L60_HOST", "")
    pw = os.environ.get("L60_PW") or cfg.get("L60_PW", "")
    if not host:
        sys.stderr.write("l60_scp.py: set L60_HOST in config.env or environment\n")
        sys.exit(2)
    opts = [
        "-o", "HostKeyAlgorithms=+ssh-rsa",
        "-o", "PubkeyAcceptedAlgorithms=+ssh-rsa",
        "-o", "MACs=+hmac-sha1,hmac-md5",
        "-o", "KexAlgorithms=+diffie-hellman-group1-sha1,diffie-hellman-group14-sha1",
        "-o", "Ciphers=+aes128-cbc,3des-cbc,aes256-cbc",
        "-o", "StrictHostKeyChecking=no", "-o", "UserKnownHostsFile=/dev/null",
        "-o", "ConnectTimeout=8", "-o", "NumberOfPasswordPrompts=1",
    ]
    a1 = sys.argv[1].replace("REMOTE:", "root@%s:" % host)
    a2 = sys.argv[2].replace("REMOTE:", "root@%s:" % host)
    args = ["scp", "-O"] + opts + [a1, a2]
    pid, fd = pty.fork()
    if pid == 0:
        os.execvp("scp", args)
        os._exit(1)
    out = b""
    sent = False
    t0 = time.time()
    while time.time() - t0 < float(os.environ.get("L60_WIN", "120")):
        r, _, _ = select.select([fd], [], [], 1.0)
        if fd in r:
            try:
                d = os.read(fd, 65536)
            except OSError:
                break
            if not d:
                break
            out += d
            if not sent and pw and b"assword" in out:
                os.write(fd, (pw + "\n").encode())
                sent = True
    try:
        _, st = os.waitpid(pid, 0)
    except OSError:
        st = 0
    sys.stderr.write(out.decode("utf-8", "replace")[-400:])
    sys.exit(0 if st == 0 else 1)


if __name__ == "__main__":
    main()
