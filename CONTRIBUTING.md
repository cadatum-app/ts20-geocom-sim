# Contributing to ts20-geocom-sim

Thank you for helping improve `ts20-geocom-sim`! This project is licensed under **MPL-2.0** so surveying developers and robotics teams can share Leica Captivate / GeoCOM simulator improvements openly while using `ts20-sim` freely in commercial CI pipelines.

## Before Opening a Pull Request

Run all three checks locally (the same checks enforced in CI):

```bash
cargo fmt --check
cargo clippy --all-targets --locked -- -D warnings
cargo test --locked
```

## Contribution Rules

- **No proprietary manuals or real site data.** Never commit copyrighted vendor PDFs/manuals, firmware dumps, instrument serial numbers, or real client survey coordinates/captures.
- **Keep `docs/FIDELITY.md` honest.** Clearly label whether an RPC's reply format or timing was observed on a real TS20, referenced from public protocol behaviour, or approximated.
- **Preserve the `workload.py` simulator safety check.** `tools/workload.py` refuses to send motion commands unless the instrument reports the default simulator identity (`"TS20"`, serial `1000000`). Never weaken this guardrail.
- **Add unit tests** in `src/instrument.rs` or `tests/` covering any new or updated GeoCOM RPCs.

## Great Areas for Contributions

- Additional Leica Captivate GeoCOM RPC replies and return-code fidelity
- Timing, lock-loss, and relock realism
- Cross-platform serial / Bluetooth SPP / virtual COM test helpers

## License

All contributions to files in this repository are licensed under the **Mozilla Public License 2.0** (`LICENSE`).
