# Changelog

## v0.1.0

Initial MPL-2.0 open-source release of `ts20-geocom-sim` (`ts20-sim`), an independent GeoCOM protocol simulator for Leica TS20 (Leica Captivate) robotic total stations.

- **GeoCOM Protocol Engine:** Simulates 159 GeoCOM procedures across prism tracking, ATR fine adjust, PowerSearch, lock/prediction, EDM single/continuous measurements, motors, and optional authentication handshakes.
- **Multiple Transports:** Serves GeoCOM simultaneously over TCP (`--wifi` / `--tcp` on port `1212`) and serial/Bluetooth SPP ports (`--serial`).
- **Interactive Scene & Endurance Tools:** Simulated moving/obstructed prism, reflectorless walls/ground, interactive console, `--fast` CI mode, JSONL logging, and simulator-guarded soak/comparison tools (`tools/`).
- **Rust Library & Cross-Platform Binaries:** Embeddable `ts20_sim` crate plus Windows x64, Linux x64, and Linux arm64 release binaries.
- **Full Protocol Details:** See `README.md` and `docs/FIDELITY.md` for complete RPC coverage and timing notes.
