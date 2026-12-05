#!/usr/bin/env python3
"""Compare ts20-sim with a real TS20 using READ-ONLY GeoCOM queries.

    python tools/compare.py --sim 127.0.0.1:1212 --ts20 192.168.1.50:1212

Only the fixed list below is ever sent: queries that read values. Nothing turns the instrument,
switches the laser or changes a setting. Standard library only.
"""

import argparse
import datetime
import json
import re
import socket
import time

# Read-only queries (request line, what it checks). Do not add commands that move the
# instrument, switch the laser or change settings.
QUERIES = [
    ("%R1Q,0:", "COM_NullProc"),
    ("%R1Q,0,7:", "TrId echo"),
    ("%R1Q,5004,8:", "TrId echo with a value"),
    ("%R1Q,4242:", "unknown RPC"),
    ("%R1Q,abc:", "malformed request"),
    ("hello", "not GeoCOM"),
    ("%R1Q,5004:", "CSV_GetInstrumentName"),
    ("%R1Q,5034:", "CSV_GetSWVersion"),
    ("%R1Q,5035:", "CSV_GetDeviceConfig"),
    ("%R1Q,108:", "COM_GetDoublePrecision"),
    ("%R1Q,110:", "COM_GetSWVersion"),
    ("%R1Q,5100:", "CSV_GetReflectorlessClass"),
    ("%R1Q,5008:", "CSV_GetDateTime"),
    ("%R1Q,5117:", "CSV_GetDateTimeCentiSec"),
    ("%R1Q,5009:", "CSV_GetVBat"),
    ("%R1Q,5011:", "CSV_GetIntTemp"),
    ("%R1Q,5039:", "CSV_CheckPower"),
    ("%R1Q,5139:25", "CSV_CheckProperty(25)"),
    ("%R1Q,2003:1", "TMC_GetAngle1"),
    ("%R1Q,2107:1", "TMC_GetAngle5"),
    ("%R1Q,2007:", "TMC_GetInclineSwitch"),
    ("%R1Q,2009:", "TMC_GetStation"),
    ("%R1Q,2011:", "TMC_GetHeight"),
    ("%R1Q,2021:", "TMC_GetEdmMode"),
    ("%R1Q,2023:", "TMC_GetPrismCorr"),
    ("%R1Q,2026:", "TMC_GetFace"),
    ("%R1Q,2029:", "TMC_GetAtmCorr"),
    ("%R1Q,2031:", "TMC_GetRefractiveCorr"),
    ("%R1Q,2126:", "TMC_GetSlopeDistCorr"),
    ("%R1Q,2151:", "TMC_GetAtmPpm"),
    ("%R1Q,2154:", "TMC_GetGeoPpm"),
    ("%R1Q,6021:", "MOT_ReadLockStatus"),
    ("%R1Q,9008:", "AUT_ReadTol"),
    ("%R1Q,9012:", "AUT_ReadTimeout"),
    ("%R1Q,9030:", "AUT_GetFineAdjustMode"),
    ("%R1Q,9042:", "AUT_GetSearchArea"),
    ("%R1Q,9102:", "AUT_GetLockFlyMode"),
    ("%R1Q,18006:", "AUS_GetUserAtrState"),
    ("%R1Q,18008:", "AUS_GetUserLockState"),
    ("%R1Q,17009:", "BAP_GetPrismType"),
    ("%R1Q,17022:", "BAP_GetTargetType"),
    ("%R1Q,17031:", "BAP_GetPrismType2"),
    ("%R1Q,17023:0", "BAP_GetPrismDef(round)"),
    ("%R1Q,17023:3", "BAP_GetPrismDef(360)"),
    ("%R1Q,14001:", "SUP_GetConfig"),
    ("%R1Q,1058:", "EDM_GetEglIntensity"),
    ("%R1Q,2108:0,1", "TMC_GetSimpleMea without measuring"),
    ("%R1Q,2116:0,1", "TMC_GetSimpleCoord without measuring"),
    ("%R1Q,2082:0,1", "TMC_GetCoordinate without measuring"),
]

READ_ONLY = re.compile(r"^%R1Q,(0|108|110|4242|5004|5034|5035|5100|5008|5117|5009|5011|5039|5139|2003|2107|2007|2009|2011|2021|2023|2026|2029|2031|2126|2151|2154|6021|9008|9012|9030|9042|9102|18006|18008|17009|17022|17031|17023|14001|1058|2108|2116|2082)(,\d+)?:[\d,]*$|^%R1Q,abc:$|^hello$")


class Endpoint:
    def __init__(self, addr, timeout):
        host, port = addr.rsplit(":", 1)
        self.sock = socket.create_connection((host, int(port)), timeout=10)
        self.sock.settimeout(timeout)
        self.buf = b""

    def ask(self, line):
        assert READ_ONLY.match(line), f"refusing to send a non-read-only line: {line!r}"
        t0 = time.monotonic()
        self.sock.sendall(b"\r\n" + line.encode() + b"\r\n")
        try:
            while b"\n" not in self.buf:
                chunk = self.sock.recv(4096)
                if not chunk:
                    return "(connection closed)", None
                self.buf += chunk
        except socket.timeout:
            return "(no reply)", None
        reply, self.buf = self.buf.split(b"\n", 1)
        return reply.decode(errors="replace").strip(), (time.monotonic() - t0) * 1000


def shape(reply):
    """RC_COM, TrId, RC and the type of each value, for comparison."""
    m = re.match(r"%R1P,(\d+),(\d+):(\d+)(.*)$", reply)
    if not m:
        return reply
    vals = [v for v in re.findall(r'"(?:[^"\\]|\\.)*"|[^,]+', m.group(4).lstrip(","))] if m.group(4) else []
    kinds = []
    for v in vals:
        if v.startswith('"'):
            kinds.append("string")
        elif v.startswith("'"):
            kinds.append("byte")
        elif re.fullmatch(r"-?\d+", v):
            kinds.append("int")
        else:
            kinds.append("double")
    return f"rc_com={m.group(1)} trid={m.group(2)} rc={m.group(3)} [{','.join(kinds)}]"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", required=True, help="simulator host:port")
    ap.add_argument("--ts20", required=True, help="real TS20 host:port (GeoCOM WLAN, port 1212)")
    ap.add_argument("--timeout", type=float, default=3.0, help="seconds to wait for each reply")
    args = ap.parse_args()

    sim, ts20 = Endpoint(args.sim, args.timeout), Endpoint(args.ts20, args.timeout)
    rows, diffs = [], 0
    for line, what in QUERIES:
        r_ts, ms_ts = ts20.ask(line)
        r_sim, ms_sim = sim.ask(line)
        same = shape(r_ts) == shape(r_sim)
        diffs += not same
        rows.append({"request": line, "what": what, "ts20": r_ts, "ts20_ms": ms_ts, "sim": r_sim, "sim_ms": ms_sim, "same_shape": same})
        print(f"{'  ' if same else '!!'} {line:<16} {what}")
        print(f"     TS20 {'' if ms_ts is None else f'{ms_ts:5.0f} ms'}  {r_ts}")
        print(f"     sim  {'' if ms_sim is None else f'{ms_sim:5.0f} ms'}  {r_sim}")
    out = f"compare-{datetime.datetime.now():%Y%m%d-%H%M%S}.json"
    with open(out, "w", encoding="utf-8") as f:
        json.dump(rows, f, indent=1)
    print(f"\n{len(rows) - diffs} of {len(rows)} replies have the same shape. Details: {out}")


if __name__ == "__main__":
    main()
