#!/usr/bin/env python3
"""Run a command on a rooted Eufy L60 over SSH (legacy crypto, pty password helper).
Reads L60_HOST / L60_PW from environment or sibling config.env.
Usage: l60_ssh.py '<shell command>'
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
    cfg = _load_env()
    host = os.environ.get("L60_HOST") or cfg.get("L60_HOST", "")
    pw = os.environ.get("L60_PW") or cfg.get("L60_PW", "")
    if not host:
        sys.stderr.write("l60_ssh.py: set L60_HOST in config.env or environment\n")
        sys.exit(2)
    args = [
        "ssh",
        "-o", "HostKeyAlgorithms=+ssh-rsa",
        "-o", "PubkeyAcceptedAlgorithms=+ssh-rsa",
        "-o", "MACs=+hmac-sha1,hmac-md5",
        "-o", "KexAlgorithms=+diffie-hellman-group1-sha1,diffie-hellman-group14-sha1",
        "-o", "Ciphers=+aes128-cbc,3des-cbc,aes256-cbc",
        "-o", "StrictHostKeyChecking=no", "-o", "UserKnownHostsFile=/dev/null",
        "-o", "ConnectTimeout=8", "-o", "NumberOfPasswordPrompts=1",
        "root@%s" % host, sys.argv[1] if len(sys.argv) > 1 else "id",
    ]
    pid, fd = pty.fork()
    if pid == 0:
        os.execvp("ssh", args)
        os._exit(1)
    out = b""
    sent = False
    t0 = time.time()
    while time.time() - t0 < float(os.environ.get("L60_WIN", "40")):
        r, _, _ = select.select([fd], [], [], 1.0)
        if fd in r:
            try:
                d = os.read(fd, 65536)
            except OSError:
                break
            if not d:
                break
            out += d
            if not sent and pw and (b"assword" in out or b"Password" in out):
                os.write(fd, pw.encode() + b"\n")
                sent = True
    try:
        os.waitpid(pid, os.WNOHANG)
    except OSError:
        pass
    sys.stdout.write(out.decode("utf-8", "replace"))


if __name__ == "__main__":
    main()
