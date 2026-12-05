# ts20-geocom-sim (`ts20-sim`): Leica TS20 / Captivate GeoCOM Simulator

`ts20-sim` is an independent open-source simulator that behaves like a **Leica TS20 robotic total station running Leica Captivate** on the **Leica GeoCOM protocol**. Point your surveying software at it instead of a real instrument and it answers every GeoCOM request the way a TS20 does: same reply layouts, same number formatting, same return codes and similar response times.

It serves GeoCOM over:

| Like the real TS20's... | Use | Your software connects to |
|---|---|---|
| **WLAN** (GeoCOM on TCP port 1212) | `ts20-sim --wifi` | `<this PC's IP>:1212` |
| **BT (SPP)** (Bluetooth serial) | `ts20-sim --serial COM5` (Windows) or `/dev/rfcomm0` (Linux) | this PC, over Bluetooth |
| **Cable** (serial / USB serial) | `ts20-sim --serial COM3` | the other end of the cable |
| Local testing on one PC | `ts20-sim` | `127.0.0.1:1212`, or a virtual COM port pair |

It simulates a real scene: a prism held by a rod person (who can walk, hide behind a vehicle or
walk out of range), ground and walls for reflectorless shots, a telescope that turns at the
TS20's speed, ATR fine adjust, lock and tracking, PowerSearch, and the EDM. You control the scene
from the console while your software runs.

> **Credits & Disclaimer:** Leica, Leica Geosystems, TS20, Captivate, PowerSearch, ATR, and GeoCOM
> are trademarks of **Leica Geosystems AG**. This project is an independent, clean-room simulator
> built for software development and CI testing—it is **not** affiliated with, sponsored by, or
> endorsed by Leica Geosystems AG, and contains no proprietary Leica source code or manuals. It
> never replaces verification against a real instrument. See [NOTICE.md](NOTICE.md).

---

## 1. Install

**Windows:** download `ts20-sim-windows-x64.zip` from the
[latest release](../../releases/latest), unzip it, and run `ts20-sim.exe` from a terminal.

**Linux / Raspberry Pi:** download `ts20-sim-linux-x64.tar.gz` or `ts20-sim-linux-arm64.tar.gz`, then:

```bash
tar xzf ts20-sim-linux-*.tar.gz && ./ts20-sim --help
```

**From source** (Rust 1.80 or newer):

```bash
cargo build --release
```

The binary is `target/release/ts20-sim` (`ts20-sim.exe` on Windows).

---

## 2. Quick start

### A. Same computer, over TCP (simplest)

```bash
ts20-sim
```

Connect your software to `127.0.0.1`, port `1212`. Try it with any TCP terminal: send `%R1Q,5004:`
followed by CR LF, and the answer is `%R1P,0,0:0,"TS20"`. A small client is included:

```bash
python tools/geocom-client.py 127.0.0.1 1212
```

### B. Phones and tablets on your Wi-Fi

```bash
ts20-sim --wifi
```

This listens on every network interface, port 1212, like a TS20 with GeoCOM set to **WLAN**.
On the phone or tablet, connect to the PC's IP address (shown by `ipconfig` / `ip addr`), port
`1212`. On Windows, allow `ts20-sim` through the firewall on **private** networks when asked.

### C. Bluetooth from a phone or tablet (Windows PC)

The phone connects to the PC over Bluetooth SPP, exactly as it would connect to a TS20 in
**BT (SPP)** mode.

1. Pair the phone or tablet with the PC (Windows **Settings > Bluetooth & devices**).
2. Open **More Bluetooth options > COM Ports**. Click **Add**, choose **Incoming (device
   initiates the connection)**, and note the port name (e.g. `COM5`).
3. Run:
   ```bash
   ts20-sim --serial COM5
   ```
4. In your app, pick the PC from the paired Bluetooth devices and connect.

`ts20-sim --list-ports` shows which ports are Bluetooth. **Use the Incoming port.** An
*outgoing* port is for the PC to call a paired device. (The simulator only ever answers
requests, so it sends nothing to a device that sends none.)

### D. Bluetooth on Linux / Raspberry Pi

```bash
sudo sdptool add --channel=1 SP               # advertise a Serial Port (needs bluetoothd -C)
sudo rfcomm watch /dev/rfcomm0 1 &            # waits for a phone to connect on channel 1
ts20-sim --serial /dev/rfcomm0
```

Pair the phone with the Pi first (`bluetoothctl`: `discoverable on`, `pairable on`, then pair
from the phone). `ts20-sim` keeps retrying `/dev/rfcomm0` until the phone connects, and reopens
it after each disconnect. On recent BlueZ, `sdptool` needs `bluetoothd` started with `-C`
(compatibility mode).

### D2. A Linux device that connects out to a TS20 over Bluetooth (bridge, gateway, data logger)

Some devices sit between a controller and the instrument: they open the Bluetooth SPP link to the
TS20 themselves (on Linux, `rfcomm bind` or `rfcomm connect`). Point such a device at a Windows PC
running `ts20-sim` instead of the TS20:

1. On the PC: add an **Incoming** Bluetooth COM port (section C), say `COM5`, and start
   `ts20-sim --serial COM5`.
2. On the Linux device: pair with the PC (`bluetoothctl`: `scan on`, `pair <PC MAC>`,
   `trust <PC MAC>`; confirm the pairing on the PC).
3. Find the PC's Serial Port channel: `sdptool browse <PC MAC>` and look for *Serial Port* /
   *Channel: N* (on recent BlueZ, `sdptool` needs `bluetoothd -C`). Then bind a spare rfcomm device,
   so any binding to the real instrument stays as it is:

   ```bash
   sudo rfcomm bind 1 <PC MAC> <N>
   ```

4. Have the device open `/dev/rfcomm1`. The Bluetooth link to the PC opens then, and the
   simulator's window shows the requests.

The PC answers exactly like a TS20 in **BT (SPP)** mode, and the Linux device's Bluetooth radio does
the same work as it would with the instrument.

### E. Windows software that expects a COM port

Install a virtual null-modem pair (for example [com0com](https://com0com.sourceforge.net/), signed
build), say `COM22 <-> COM23`. Then:

```bash
ts20-sim --serial COM23
```

Set your software to `COM22`, 115200 baud, 8N1.

### Several at once

```bash
ts20-sim --wifi --serial COM5 --serial COM23
```

All connections talk to **one** instrument, like a TS20 that a controller and a tablet share.

---

## 3. Console commands

Type these in the simulator's window while it runs:

| Command | What it does |
|---|---|
| `status` | Telescope angles, face, target type, lock, tracking, laser, prism position, battery |
| `prism <E> <N> <U>` | Move the prism (metres from the ground mark under the instrument) |
| `prism polar <gon> <m> [dU]` | Place the prism by bearing from north and horizontal distance |
| `walk <m/s>` / `walk off` | The rod person walks a circle around the instrument; a lock follows |
| `roam <m/s>` | Stake-out style: the rod person walks to a point, stands 8 to 30 s, walks on, within the area around where it started |
| `hide` / `show` | Block or clear the line of sight (vehicle, tree, body turned) |
| `blink <every s> <for s>` / `blink off` | Block the line of sight for `<for>` s every `<every>` s |
| `stats` | Traffic since start: requests answered, bytes each way, connections |
| `wall <m>` | Radius of the wall ring that reflectorless shots hit |
| `battery <percent>` | Set the battery charge |
| `drop` | Drop every connection now (radio link lost). Serial ports reopen after 1 s |
| `off` / `on` | Switch the instrument off (it stops answering) or on (settings reset) |
| `quit` | Stop |

Each request and reply is printed with its response time. Use `--quiet` to hide them and
`--log session.jsonl` to record them.

---

## 4. Options

| Option | Default | Meaning |
|---|---|---|
| `--tcp <ADDR>` | `127.0.0.1:1212` | TCP listen address; a bare port means this PC only. Repeatable |
| `--wifi` | | Same as `--tcp 0.0.0.0:1212` |
| `--serial <PORT>` | | Serve a serial port (`COM5`, `/dev/rfcomm0`, `/dev/ttyUSB0`). Repeatable |
| `--baud <N>` | `115200` | Serial baud rate (no effect over Bluetooth, but match your client) |
| `--list-ports` | | List serial ports (on Windows, with their kind: Bluetooth, virtual, USB) |
| `--name <TEXT>` | `TS20` | `CSV_GetInstrumentName` |
| `--serial-number <N>` | `1000000` | `CSV_GetInstrumentNo` |
| `--firmware <R.V.S>` | `11.0.0` | `CSV_GetSWVersion` |
| `--licence <N>` | `25` | Licence property reported as installed by `CSV_CheckProperty`. Repeatable |
| `--prism <E,N,U>` | `18,24,1.5` | Prism position (m) |
| `--instrument-height <m>` | `1.6` | Height of the tilting axis above the ground mark |
| `--wall <m>` | `60` | Wall ring radius for reflectorless |
| `--walk <circle:m/s\|roam:m/s>` | | The rod person moves from the start (see `walk` and `roam` above) |
| `--blink <every,for>` | | Block the line of sight for `for` s every `every` s, e.g. `300,5` |
| `--stats-every <s>` | `0` | Print traffic totals every this many seconds (0 = never) |
| `--battery <%>` | `100` | Battery at start (it drains about 1 % per 5 minutes) |
| `--seed <N>` | `1` | Random seed (noise and start-up circle orientation) |
| `--latency <real\|ms>` | `real` | Link latency: typical TS20 Bluetooth timing per RPC, or a fixed delay |
| `--fast` | | No delays at all: turns, searches and measurements complete at once (CI) |
| `--log <FILE>` | | Append every request and reply as JSON lines |
| `--quiet` | | Do not print each request |

---

## 5. What is simulated

**Protocol**
- Requests `%R1Q,<RPC>[,<TrId>]:<params>`; replies `%R1P,<RC_COM>,<TrId>:<RC>[,<values>]`, CR LF.
  The TrId is echoed (0 when absent).
- Lines may end in CR LF, LF or CR. Blank lines (the CR LF many clients send before a request) and
  noise before `%R1Q` are ignored. Requests split across packets or several requests in one packet
  are handled. Requests are answered one at a time, in order, across all connections.
- Unknown RPC: `%R1P,3081,<TrId>:3081` (`GRC_COM_PROC_UNAVAIL`). Bad parameters: RC 2 (`GRC_IVPARAM`).
- Doubles are formatted like the TS20 (up to 15 decimals and 16 significant digits, trailing zeros
  removed). `COM_SetDoublePrecision` changes the number of decimals.

**Instrument**
- **Angles:** Hz and V with sub-arc-second noise, both faces, compensator values, the TS20's
  `TMC_GetAngle1` layout (accuracy, millisecond time stamps, face).
- **Motors:** `AUT_MakePositioning` and `AUT_ChangeFace` take as long as a TS20 (a face change with
  ATR about 4 s); `MOT_StartController` / `MOT_SetVelocity` drive the telescope continuously
  (joystick).
- **EDM:** prism or reflectorless (`BAP_SetTargetType`), EDM modes, single and tracking
  measurements, with a TS20's timing: about 1 s per standard prism measurement, 1.1 to 1.5 s
  reflectorless, and in continuous mode (EDM mode 6) about 0.5 s for the first distance and tens of
  ms after that. Prism distances need the telescope on the prism (or ATR); reflectorless distances
  hit the ground or the wall ring; nothing returns from the sky. No distance gives RC 1285
  (`GRC_TMC_ANGLE_OK`) with angles and 0; a `TMC_GetSimpleMea` wait that ends first gives RC 6 and
  zeros; a prism moving fast while locked gives RC 1284 with the values, all as on a TS20.
- **ATR, lock and search:** ATR fine adjust (1.5 s close to the prism, longer further off, 26 s
  before `GRC_AUT_NO_TARGET` with nothing in a 20° x 10° window), `AUT_Search`, PowerSearch (one
  turn, about 6.4 s, with no prism; 4.4 s to 13 s to a prism) and the PowerSearch window. A search
  leaves the telescope near the prism, not centred: fine adjust or lock-in centres it.
  `AUT_LockIn` is accepted at once and the lock is reported 0.3 to 4 s later; the lock follows a
  walking prism, predicts for about 1.5 s when it is hidden, then drops (`MOT_ReadLockStatus` 1 / 2 /
  0) and is not regained by itself.
- **Station and coordinates:** station, instrument and reflector heights, orientation,
  `TMC_GetCoordinate`, `TMC_GetSimpleCoord`, atmospheric and geometric ppm, refraction.
- **Prisms:** Leica prism types with names and constants (`Leica Circ Prism` 0 mm,
  `Leica Mini Prism` +17.5 mm, ...), user prisms.
- **System:** identity, firmware, licences, battery, voltages, date and time, power off / on.

**159 RPCs** in total:

| Subsystem | RPCs |
|---|---|
| COM | 0, 1, 107, 108, 109, 110, 111, 112, 113, 114, 115 |
| EDM | 1004, 1007, 1010, 1031, 1032, 1040, 1041, 1044, 1058, 1059, 1061, 1070 |
| TMC | 2003, 2006, 2007, 2008, 2009, 2010, 2011, 2012, 2014, 2016, 2019, 2020, 2021, 2022, 2023, 2024, 2026, 2028, 2029, 2030, 2031, 2082, 2090, 2091, 2107, 2108, 2113, 2114, 2115, 2116, 2117, 2126, 2148, 2151, 2153, 2154, 2167 |
| CSV | 5003, 5004, 5005, 5006, 5007, 5008, 5009, 5010, 5011, 5034, 5035, 5039, 5040, 5041, 5042, 5043, 5100, 5117, 5139, 5155, 5156, 5161, 5162, 5163, 5165, 5245, 5249 |
| MOT | 6001, 6002, 6004, 6021, 6043 |
| WIR | 8011, 8012 |
| AUT | 9007, 9008, 9011, 9012, 9013, 9018, 9019, 9020, 9021, 9027, 9028, 9029, 9030, 9031, 9037, 9040, 9041, 9042, 9043, 9047, 9048, 9051, 9052, 9067, 9102, 9103, 9129 |
| BMM, IOS | 11001, 11002, 11003, 11004, 20000, 20001 |
| CTL, SUP | 12003, 14001, 14002, 14003, 14006 |
| BAP | 17003, 17008, 17009, 17017, 17018, 17019, 17020, 17021, 17022, 17023, 17030, 17031, 17032, 17033, 17034, 17035, 17036, 17037, 17039, 17040 |
| AUS | 18005, 18006, 18007, 18008 |
| KDM, CAM | 23107, 23108, 23669 |

`5245`, `6043`, `9067` and `9129` are not in the GeoCOM manual; they answer as a TS20 did.

How close each reply is to a real TS20 (observed, from the manual, or assumed) is in
[docs/FIDELITY.md](docs/FIDELITY.md). To compare against your own TS20, see
[docs/VERIFY.md](docs/VERIFY.md).

---

## 5a. Long runs: power, soak and endurance tests

To load a device in the middle (a bridge, a gateway, a phone app's link) for hours, run the
simulator with a moving prism and occasional obstructions, and drive it with the included
workload, which plays a field controller's request pattern as observed on a real TS20:

```bash
ts20-sim --serial COM5 --walk roam:1.2 --blink 600,5 --stats-every 60 --quiet --log run.jsonl
python tools/workload.py <address of the device's TCP side> 1212 --profile track --minutes 120 --csv run.csv
```

| Profile | What it sends | Typical load |
|---|---|---|
| `track` | lock set-up, PowerSearch, fine adjust, lock-in, then lock status + measure + distance in a loop; angles and incline every 15 s, prism and corrections every 30 s; after a lock loss it polls (`--relock-after`, default 20 s), then searches again | about 4 requests/s, 1.2 to 1.5 distances/s, 65 B/s to the instrument, 145 B/s back |
| `idle` | angle and incline polling | about 3 requests/s |
| `mix` | `track` and `idle` alternating, `--mix 20,10` minutes | between the two |

`workload.py` prints a line per minute (requests/s, bytes each way, distances/s, latency p50/p95,
return codes, lock losses, reconnects) and appends it to `--csv`. It reconnects if the link drops.
The simulator's `stats` (or `--stats-every`) shows the same traffic from the instrument's side, so
the two can be compared.

**Simulator only.** `workload.py` sends motion commands (PowerSearch, fine adjust, lock-in). On
every connect it reads the name and serial and stops unless they are the simulator's defaults
(`"TS20"`, `1000000`), so it never drives a real instrument. Do not start the simulator with
`--name` or `--serial-number` for these runs.

---

## 6. Use it as a Rust library

```rust
use ts20_sim::{instrument::{Config, Instrument}, scene::Scene, Simulator};

let mut ts = Simulator::new(Instrument::new(Config::default(), Scene::default()));
assert_eq!(ts.request("%R1Q,0:").unwrap(), "%R1P,0,0:0\r\n");
ts.request("%R1Q,9051:1,0");            // PowerSearch to the prism (simulated time, no sleeping)
ts.request("%R1Q,9037:0.349066,0.174533,0");  // ATR fine adjust onto it
ts.request("%R1Q,2008:1,1");            // measure
let reply = ts.request("%R1Q,2108:5000,1").unwrap();   // Hz, V, slope distance
```

`ts20_sim::server::serve_tcp` starts the TCP server in-process for integration tests (see
`tests/tcp.rs`).

---

## 7. Development

```bash
cargo test            # unit tests, 210,000-request robustness test, TCP end to end
cargo clippy --all-targets
```

Releases: push a tag `vX.Y.Z` and GitHub Actions builds Windows x64, Linux x64 and Linux arm64
binaries and attaches them to the release.

---

## 8. Credits, Trademarks & License

- **Leica Geosystems AG:** Credit and acknowledgement to **Leica Geosystems AG** as the creator and
  owner of the Leica TS20 robotic total station, Leica Captivate onboard software, and the GeoCOM
  communication protocol. All trademarks belong to their respective owners; see [NOTICE.md](NOTICE.md).
- **License:** Licensed under the **Mozilla Public License 2.0 (MPL-2.0)** — see [LICENSE](LICENSE).
  Improvements to existing simulator files stay open under MPL-2.0 while allowing teams to run
  `ts20-sim` in commercial development and CI pipelines.
- **Contributing & Security:** Pull requests for additional GeoCOM RPCs, Captivate timing fidelity,
  and tests are welcome — see [CONTRIBUTING.md](CONTRIBUTING.md) and [SECURITY.md](SECURITY.md).
