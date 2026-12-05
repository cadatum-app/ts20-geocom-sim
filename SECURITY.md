# Security & Instrument Safety Policy

## Physical Instrument Safety

Leica robotic total stations are motorised instruments with lasers.

- **Never point automated test scripts or `tools/workload.py` at a physical instrument.**
- Keep `tools/workload.py`'s default simulator identity guard intact (`"TS20"` / serial `1000000`).
- Bind `ts20-sim` to localhost (`127.0.0.1`) unless explicitly testing over an isolated lab LAN.

## Reporting a Security Issue

Please do **not** open a public GitHub issue for security vulnerabilities (for example, network listener crashes, panic-on-malformed-frame bugs, or denial-of-service defects).

Instead:
1. Use **GitHub Private Vulnerability Reporting** (Security tab → *Report a vulnerability*) when enabled, **or**
2. Email **hello@cadatum.app** with steps to reproduce and the commit SHA or release tag tested.
