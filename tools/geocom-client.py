#!/usr/bin/env python3
"""Interactive GeoCOM client for trying ts20-sim.

    python tools/geocom-client.py 127.0.0.1 1212

Type a request such as %R1Q,5004: and press Enter. CR LF is added, and the reply is shown with its
response time. Shortcuts: `ping`, `name`, `angles`, `measure`. Standard library only.
"""

import socket
import sys
import time

SHORTCUTS = {
    "ping": ["%R1Q,0:"],
    "name": ["%R1Q,5004:"],
    "angles": ["%R1Q,2003:1"],
    "measure": ["%R1Q,2008:1,1", "%R1Q,2108:5000,1"],
}


def main():
    host = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 1212
    sock = socket.create_connection((host, port), timeout=10)
    sock.settimeout(60)
    f = sock.makefile("rb")
    print(f"connected to {host}:{port}. Type a GeoCOM request, a shortcut ({', '.join(SHORTCUTS)}), or quit.")
    while True:
        try:
            line = input("> ").strip()
        except EOFError:
            break
        if line in ("quit", "exit"):
            break
        for req in SHORTCUTS.get(line, [line] if line else []):
            t0 = time.monotonic()
            sock.sendall(b"\r\n" + req.encode() + b"\r\n")
            reply = f.readline().decode(errors="replace").strip()
            print(f"{req}  ->  {reply}   ({(time.monotonic() - t0) * 1000:.0f} ms)")


if __name__ == "__main__":
    main()
