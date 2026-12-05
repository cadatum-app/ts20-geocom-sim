#!/usr/bin/env python3
"""Steady GeoCOM workload for long runs against ts20-sim (power, soak and endurance tests).

    python tools/workload.py HOST [PORT] [--profile track|idle|mix] [--minutes N] [--csv FILE]

It plays a field controller's request pattern, as observed on a real TS20:

  idle   angle and incline polling, about 1.3 requests/s each
  track  lock-mode set-up, PowerSearch, fine adjust, lock-in, then the continuous measuring cycle
         (lock status, measure, get distance: about 1.3 distances/s, 4 requests/s); angles and
         incline every 15 s, prism and corrections every 30 s. When the lock is lost it polls for
         a while (--relock-after), then searches and locks in again
  mix    track and idle alternating (--mix TRACK_MIN,IDLE_MIN)

Every request is preceded by CR LF, one request at a time, waiting for each reply. A summary line
is printed every minute (and written to --csv): requests/s, bytes each way, distances/s, latency
p50/p95, return codes, lock losses and reconnects. If the connection drops it reconnects every 2 s.

SIMULATOR ONLY. This sends motion commands (PowerSearch, fine adjust, lock-in). On every connect it
first reads the instrument name and serial, and stops unless they are ts20-sim's defaults ("TS20",
1000000). A real instrument reports its own model and serial, so it is never driven. Do not change
that check, and do not start ts20-sim with --name or --serial-number for a run with this tool.

Standard library only.
"""

import argparse
import csv
import math
import socket
import sys
import time
from collections import Counter

SIM_NAME = '"TS20"'
SIM_SERIAL = "1000000"
SLOW = {9051: 40.0, 9052: 40.0, 9037: 40.0, 9028: 15.0, 9027: 15.0, 5245: 5.0}


class Refused(Exception):
    pass


class Link:
    def __init__(self, host, port, stats):
        self.host, self.port, self.stats = host, port, stats
        self.sock = None
        self.buf = b""

    def connect(self):
        self.close()
        self.sock = socket.create_connection((self.host, self.port), timeout=10)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = b""
        name = self.ask(5004)
        serial = self.ask(5003)
        got = (name[1][0] if name[1] else None, serial[1][0] if serial[1] else None)
        if got != (SIM_NAME, SIM_SERIAL):
            self.close()
            raise Refused(f"the other end reports name {got[0]} and serial {got[1]}, not ts20-sim's defaults; "
                          "this tool only runs against the simulator")

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def ask(self, rpc, params=""):
        """Sends one request and returns (rc, values). Raises OSError on a lost link or timeout."""
        line = f"\r\n%R1Q,{rpc}:{params}\r\n".encode()
        t0 = time.monotonic()
        self.sock.settimeout(SLOW.get(rpc, 5.0))
        self.sock.sendall(line)
        while b"\n" not in self.buf:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise OSError("connection closed")
            self.buf += chunk
        reply, self.buf = self.buf.split(b"\n", 1)
        ms = (time.monotonic() - t0) * 1000.0
        self.stats.note(rpc, len(line), len(reply) + 1, ms)
        text = reply.decode(errors="replace").strip()
        if not text.startswith("%R1P,"):
            raise OSError(f"not a GeoCOM reply: {text!r}")
        head, _, body = text.partition(":")
        rc_com = int(head.split(",")[1])
        fields = body.split(",") if body else []
        rc = int(fields[0]) if fields and rc_com == 0 else rc_com
        self.stats.rcs[rc] += 1
        return rc, fields[1:]


class Stats:
    def __init__(self):
        self.reset()
        self.lock_losses = self.reconnects = 0

    def reset(self):
        self.t0 = time.monotonic()
        self.n = self.bytes_out = self.bytes_in = self.dists = 0
        self.lat = []
        self.rcs = Counter()

    def note(self, rpc, out, inn, ms):
        self.n += 1
        self.bytes_out += out
        self.bytes_in += inn
        self.lat.append(ms)

    def row(self, mode):
        dt = max(time.monotonic() - self.t0, 1e-3)
        lat = sorted(self.lat) or [0.0]
        pick = lambda q: lat[min(len(lat) - 1, int(q * len(lat)))]
        return {
            "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "mode": mode,
            "seconds": round(dt, 1),
            "req_per_s": round(self.n / dt, 2),
            "bytes_to_instrument_per_s": round(self.bytes_out / dt, 1),
            "bytes_from_instrument_per_s": round(self.bytes_in / dt, 1),
            "distances_per_s": round(self.dists / dt, 2),
            "latency_p50_ms": round(pick(0.5), 1),
            "latency_p95_ms": round(pick(0.95), 1),
            "return_codes": " ".join(f"{k}:{v}" for k, v in sorted(self.rcs.items())),
            "lock_losses_total": self.lock_losses,
            "reconnects_total": self.reconnects,
        }


class Controller:
    def __init__(self, link, stats, relock_after):
        self.link, self.stats, self.relock_after = link, stats, relock_after
        self.locked = False
        self.search_dir = 1
        self.next_angles = self.next_corr = 0.0
        self.lost_at = None

    # -- set-ups ---------------------------------------------------------------------------------
    def target_setup(self, edm_mode):
        a = self.link.ask
        a(2008, "3,1")
        a(17021, "0")
        a(2020, str(edm_mode))
        a(2021)
        a(17008, "1")
        a(17031)
        a(17031)
        a(2021)
        a(2126)

    def lock_mode(self):
        self.target_setup(6)
        a = self.link.ask
        a(1004, "0")
        a(18005, "0")
        a(2020, "6")
        a(18007, "1")
        a(6043, "1.0")
        a(9067, "4")
        a(9103, "1")

    # -- search and lock -------------------------------------------------------------------------
    def search_and_lock(self):
        a = self.link.ask
        for _ in range(4):
            a(2008, "3,1")
            a(18007, "0")
            a(6021)
            a(2008, "3,1")
            rc, _ = a(9051, f"{self.search_dir},0")
            if rc == 0:
                break
            self.search_dir = -self.search_dir
        else:
            return False
        a(2008, "3,1")
        a(18007, "0")
        if a(9037, "0.349066,0.174533,0")[0] != 0:
            return False
        a(18007, "1")
        a(17008, "1")
        a(17031)
        a(9013)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0:
            time.sleep(0.5)
            if a(6021)[1][:1] == ["1"]:
                a(2008, "1,1")
                rc, v = a(2108, "1504,1")
                if rc in (0, 1284):
                    self.stats.dists += 1
                return True
            a(2003, "1")
        return False

    # -- one step of each profile ----------------------------------------------------------------
    def idle_step(self):
        self.link.ask(2003, "1")
        time.sleep(0.32)
        self.link.ask(2007)
        time.sleep(0.32)

    def track_step(self):
        a = self.link.ask
        now = time.monotonic()
        if not self.locked:
            if self.lost_at is not None and now - self.lost_at < self.relock_after:
                a(6021)
                time.sleep(0.25)
                a(2003, "1")
                time.sleep(0.25)
                return
            self.locked = self.search_and_lock()
            self.lost_at = None if self.locked else now
            self.next_angles, self.next_corr = now + 15, now + 30
            return
        if now >= self.next_corr:
            a(17031)
            a(2126)
            self.next_corr = now + 30
        if now >= self.next_angles:
            a(2007)
            a(2003, "1")
            self.next_angles = now + 15
        status = a(6021)[1][:1]
        if status != ["1"]:
            self.locked = False
            self.lost_at = now
            self.stats.lock_losses += 1
            return
        a(2008, "1,1")
        rc, v = a(2108, "501,1")
        if rc in (0, 1284) and v and float(v[2]) > 0:
            self.stats.dists += 1
        time.sleep(0.55)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("host")
    ap.add_argument("port", nargs="?", type=int, default=1212)
    ap.add_argument("--profile", choices=["track", "idle", "mix"], default="track")
    ap.add_argument("--minutes", type=float, default=0, help="stop after this long (0 = until Ctrl+C)")
    ap.add_argument("--mix", default="20,10", help="for --profile mix: TRACK_MIN,IDLE_MIN (default 20,10)")
    ap.add_argument("--relock-after", type=float, default=20.0,
                    help="seconds to keep polling after a lock loss before searching again (default 20)")
    ap.add_argument("--csv", help="append the per-minute summary rows to this CSV file")
    args = ap.parse_args()
    track_min, idle_min = (float(x) for x in args.mix.split(","))

    stats = Stats()
    link = Link(args.host, args.port, stats)
    ctl = Controller(link, stats, args.relock_after)
    end = time.monotonic() + args.minutes * 60 if args.minutes > 0 else math.inf
    start = time.monotonic()
    writer = None
    if args.csv:
        f = open(args.csv, "a", newline="")
        writer = csv.DictWriter(f, fieldnames=list(stats.row("x").keys()))
        if f.tell() == 0:
            writer.writeheader()

    def mode_now():
        if args.profile != "mix":
            return args.profile
        cycle = (time.monotonic() - start) / 60 % (track_min + idle_min)
        return "track" if cycle < track_min else "idle"

    connected = failing = False
    mode = prev_mode = mode_now()
    next_row = time.monotonic() + 60
    print(f"workload {args.profile} -> {args.host}:{args.port}" + (f" for {args.minutes:g} min" if args.minutes else ""))
    try:
        while time.monotonic() < end:
            try:
                if not connected:
                    link.connect()
                    connected, failing = True, False
                    print(f"{time.strftime('%H:%M:%S')} connected: ts20-sim identity confirmed")
                    ctl.locked = False
                    ctl.lost_at = None
                    prev_mode = None
                mode = mode_now()
                if mode != prev_mode:
                    if mode == "track":
                        ctl.lock_mode()
                        ctl.locked = False
                        ctl.lost_at = None
                    else:
                        link.ask(18007, "0")
                        ctl.locked = False
                    prev_mode = mode
                ctl.track_step() if mode == "track" else ctl.idle_step()
            except Refused as e:
                print(f"STOPPED: {e}")
                return 2
            except OSError as e:
                if connected:
                    stats.reconnects += 1
                    print(f"{time.strftime('%H:%M:%S')} link lost ({e}); reconnecting every 2 s")
                elif not failing:
                    print(f"{time.strftime('%H:%M:%S')} cannot connect ({e}); retrying every 2 s")
                failing = not connected
                connected = False
                link.close()
                time.sleep(2)
            if time.monotonic() >= next_row:
                row = stats.row(mode)
                print(f"{row['utc']} {mode:5} {row['req_per_s']:5.2f} req/s  {row['bytes_to_instrument_per_s']:6.1f} B/s out "
                      f"{row['bytes_from_instrument_per_s']:6.1f} B/s in  {row['distances_per_s']:4.2f} dist/s  "
                      f"p50 {row['latency_p50_ms']} ms p95 {row['latency_p95_ms']} ms  rc {row['return_codes']}  "
                      f"lock losses {row['lock_losses_total']} reconnects {row['reconnects_total']}")
                if writer:
                    writer.writerow(row)
                    f.flush()
                stats.reset()
                next_row += 60
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
    print("stopped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
