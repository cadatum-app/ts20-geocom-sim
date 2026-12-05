# Fidelity: how close each reply is to a real TS20

Three sources, in order of trust:

1. **Observed**: recorded from a real Leica TS20 (Captivate 11.0.0), over Bluetooth SPP
   and Wi-Fi TCP port 1212. The simulator reproduces these replies byte for byte, apart from the
   measured values themselves.
2. **Manual**: the reply layout follows the Leica GeoCOM reference manual (TPS1200 / Nova). The
   TS20 still speaks this GeoCOM, but these replies have not been checked on a TS20 yet.
3. **Assumed**: a reasonable guess, marked so it can be checked. [VERIFY.md](VERIFY.md) lists
   read-only commands that settle most of them.

## Observed on a real TS20

| Behaviour | Real TS20 | Simulator |
|---|---|---|
| Framing | Replies are pure GeoCOM, CR LF. TrId is 0 when the request has none | Same |
| Blank lines | Clients send CR LF before each request; the TS20 ignores them | Same |
| Two requests in one write | Both answered, in order | Same |
| Wi-Fi | GeoCOM on TCP port **1212**, no login or preamble | `--wifi` listens on 1212 |
| `0` COM_NullProc | `%R1P,0,0:0` | Same |
| `5004` CSV_GetInstrumentName | The model name, as a quoted string; a `"` inside it is escaped as `\"` | `"TS20"` by default (`--name`); escaping the same |
| `5003` CSV_GetInstrumentNo | 7-digit serial | `1000000` by default (`--serial-number`) |
| `5034` CSV_GetSWVersion | `11,0,0` | Same (`--firmware`) |
| `5035` CSV_GetDeviceConfig | `950,3742` | Same |
| `5039` CSV_CheckPower | `<capacity %>,2,1` | Same; capacity drains slowly |
| `5139` CSV_CheckProperty | `25` -> 1, `44` -> 0 | Same (`--licence`) |
| `5105`/`5106` (optional GeoCOM authentication pair) | **Not sent to an unlicensed TS20.** A client sends them only when the instrument reports the GeoCOM authentication licence (`5139:44` → 1); standard TS20/TS16 units ship with it off. Observed wire shape on an auth-licensed instrument: `5105` → `0,<signed 32-bit challenge>`, `5106 "<base64>",<same int>` → `0` | With licence 44 off (default) the pair is **refused** (RC 3081), matching a real unlicensed instrument. Add `44` to `--licence` to simulate an auth-licensed instrument: `5105` returns a signed-32-bit challenge and `5106` is accepted with RC 0. Values are not validated (the real validation algorithm is unknown) |
| `5249` (undocumented) | `"","","",0` | Same |
| `2003` TMC_GetAngle1 | 9 values: Hz, V, `0.00000011920929`, ms counter, cross and length incline (about 1e-5 to 1e-4 rad), `0.000003141592654`, ms counter, face | Same layout and constants; noise of a few 1e-7 rad between polls as observed |
| `2007` TMC_GetInclineSwitch | `1` | Same |
| `2008` TMC_DoMeasure | `1,1` and `3,1` -> RC 0 | Same |
| `2108` TMC_GetSimpleMea | `Hz,V,SlopeDist`; about 1.0 s after `2008:1,1` (EDM mode 2, prism); RC **1285** with distance `0` when nothing returns (after about 0.65 s) | Same |
| `2108` wait shorter than the measurement | RC **6** (`GRC_TIME_OUT`) with `0,0,0`, after the wait (`2108:501,1` → 530 ms) | Same |
| `2108` reflectorless | 1.1 to 2.3 s (`2108:4505,1`) | 1.05 to 1.5 s plus distance |
| Continuous EDM (mode 6) | First distance after lock-in 0.48 to 0.56 s (sometimes past a 501 ms wait: RC 6); then 25 to 140 ms per `2008:1,1` + `2108:501,1` cycle | 0.42 to 0.56 s first; 20 to 90 ms while it keeps running (within 2 s of the last) |
| `2108` while a locked prism moves fast | RC **1284** (`GRC_TMC_ACCURACY_GUARANTEE`) **with** Hz, V and distance; 6 of 37 at about 0.06 to 0.16 rad/s across the line of sight | From 0.05 rad/s (some) to 0.12 rad/s (all) |
| `2020`/`2021` EDM mode | Prism uses 2, reflectorless 5; read back as set | Same |
| `2023` TMC_GetPrismCorr | Round `0`, mini `0.017500000074506` (a float32 value) | Same |
| `2029` TMC_GetAtmCorr | `0.000000658,<hPa>,<dry °C>,<wet °C>` | Same layout; defaults 1013.25, 12, 7.5 |
| `2031` TMC_GetRefractiveCorr | `1,6378000,0.13` | Same |
| `2126` TMC_GetSlopeDistCorr | `<ppm>,<prism corr>` (e.g. `-0.36559...,0`) | Same; ppm computed from the atmosphere |
| `17021`/`17022` target type | 0 prism, 1 reflectorless, read back as set | Same |
| `17008`/`17031` prism type | `0,"Leica Circ Prism"`, `1,"Leica Mini Prism"` | Same |
| `17031` in reflectorless | RC **3** (`GRC_IVRESULT`) with `0,""` | Same |
| `6021` MOT_ReadLockStatus | `0` not locked, `1` locked, `2` prediction | Same |
| `9013` AUT_LockIn | RC 0 within 30 to 80 ms; `6021` then reads `0` until the lock, **0.3 to 4.3 s** later | RC 0 at once; locked 0.3 to 4 s later (longer when the prism is further from the line of sight) |
| Lock lost (obstruction) | `6021`: 1 → 2 for about 1.2 to 1.9 s → 0. **No relock** after the line of sight clears (30 s and 75 s waited) | Prediction 1.5 s; no relock |
| While locked | The telescope follows the prism with no motion commands | Same |
| `9037` AUT_FineAdjust (`0.349066,0.174533,0`) | 1.5 to 1.6 s normally; 2.5 to 3.6 s; 7.1 s after a window search; 11.4 s after a search that ended far off; RC **8710** after **26 s** with no prism | 1.45 s + 27 s per rad off the line of sight; no prism: 26 s for this window |
| `9051` AUT_PS_SearchNext (`±1,0`) | No prism: RC 8710 after 5.9 to 6.9 s. Prism found: 4.4 to 4.7 s when just ahead, 12.1 to 13.1 s when further round | 6.4 ± 0.5 s; 4.3 s + sweep when within 0.5 rad, else 11.5 s + 0.2 s/rad |
| `9052` AUT_PS_SearchWindow | After `9043:<Hz>,<V>,1.570796,0.349066,1`, `9047:0,400`, `9048:1`: RC 0 after 9.3 s | 0.5 s + 5.6 s per rad of window width |
| `9028` AUT_ChangeFace (`0,1,0`, ATR on) | RC 0 after 3.7 to 4.1 s | 2.15 to 2.3 s turn + fine adjust |
| `5245` (undocumented) | RC **26** with `0`, after 1.07 s (nothing attached) | Same |
| `6043`, `9067` (undocumented) | `6043:1.0` and `9067:4` → RC 0 | RC 0 for any parameters |
| `1058` EDM_GetEglIntensity | `0` | Same |
| Settings accepted with RC 0 | `1004`, `9031`, `9043`, `9047`, `9048`, `9103`, `9129`, `17008`, `17021`, `18005`, `18007`, `23669` | Same |
| `9027` AUT_MakePositioning | RC 0 after the turn: 1.7 to 3.6 s over Bluetooth | 0.4 s + 0.5 s per radian of the larger axis, plus latency |
| Response times (Bluetooth, median) | Angles 54 to 74 ms, NullProc 40 to 58 ms, incline 35 to 40 ms, lock status 33 ms, laser 150 to 280 ms, others 15 to 50 ms | `--latency real` uses these medians with ±25 % jitter |

## From the manual (layout), simulated behaviour

Everything else in the RPC table of the README: station and heights, orientation, coordinates,
`TMC_GetFullMeas`, `TMC_QuickDist`, refraction and ppm settings, ATR and lock settings, search
areas and PowerSearch range, motor controller and velocity, date and time, user prisms, laser
plummet, beeps, display and the rest. Field order and types follow the manual; values come from the
simulated scene.

## Assumed (please verify)

| Item | Simulator | How to check |
|---|---|---|
| Unknown RPC | `%R1P,3081,<TrId>:3081` | VERIFY.md step 2 |
| Line that is not a request | Ignored, no reply | VERIFY.md step 2 |
| TrId in the request | Echoed in the reply | VERIFY.md step 1 |
| `110` COM_GetSWVersion | `3,50,0` | VERIFY.md step 3 |
| `5100` CSV_GetReflectorlessClass | `4` | VERIFY.md step 3 |
| `2108` before any measurement | RC 1285, angles, `0` | VERIFY.md step 4 |
| `2167`, `2082`, `2116` with a wait shorter than the measurement | RC 1293 (`GRC_TMC_BUSY`) after the wait (`2108` gives RC 6, observed) | Needs a measurement: human-operated |
| Several TCP clients at once | All accepted, one shared instrument | Connect two TCP terminals |
| Prism names and constants other than round and mini | Leica's published constants: tape +34.4 mm, 360° +23.1 mm, mini 360° +30.0 mm, GRZ121 +17.5 mm, MPR122 +28.0 mm | VERIFY.md step 3 (`17023`) |
| `9013` AUT_LockIn with lock mode off | RC 8725 (`GRC_AUT_NO_LOCK`) | Human-operated |
| `9013` AUT_LockIn with no prism in the ATR field of view | RC 8710 after 1 s | Human-operated |
| `9037` with no prism, other windows | Gives up after 2 s + 46 s per rad of window (capped at 26 s) | Human-operated |
| Where a search leaves the telescope | Within about 3 mrad of the prism (a fine adjust or lock-in follows) | Human-operated |
| ATR commands in reflectorless mode | RC 8714 (`GRC_AUT_NOT_ENABLED`) | Human-operated |
| `9027` while in velocity mode | RC 1795 (`GRC_MOT_NOT_CONFIG`) | Human-operated |
| ATR field of view, ranges | Half field 0.012 rad; ATR 1000 m; PowerSearch 300 m; reflectorless 1000 m; prism EDM 3500 m | Data sheet values |
| Distance noise | Prism 0.8 mm + 1 ppm, reflectorless 1.5 mm + 2 ppm (1 sigma) | Data sheet class |
| `AUT_Search` (9029, 17020) times | 1 s + area-dependent | Human-operated timing |
| `1284` outside lock | Not given: only seen while locked | Human-operated |
| Date and time | UTC | VERIFY.md step 3 (`5008`) |
| Power-on settings | Prism target, EDM mode 2, round prism, ATR and lock off | Read after a TS20 restart |
