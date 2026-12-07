# Train IT — IEC 61375 TRDP Vehicle Diagnostics & Landside Remote Transmission

A **Linux C++17 + Python** rail-vehicle diagnostics and remote telemetry platform modeled after **IEC 61375-2-3 (TCN / TRDP Process Data)**, **IEC 50128 V-Model verification & defensive coding**, and **IEC 61131-style deterministic cyclic fault scanning**.

## Architecture

```text
[Vehicle Sensors: Traction Temp, Brake Pipe Pressure, Speed]
                        │
                        ▼  (IEC 61131-style cyclic debounce & fault latching)
         [VehicleDiagnosticsAgent (C++17 / Linux)]
           ├── Bounded 64-slot Store-and-Forward Ring Buffer (zero heap alloc; preserves CRITICAL faults)
           └── IEC 61375-2-3 TRDP PD Codec (40-byte big-endian header + IEEE 802.3 CRC32 FCS)
                        │
                        ▼  UDP TRDP Remote Transmission (Port 17224 / Loopback E2E)
         [Landside Diagnostics Collector (Python 3 + SQLite)]
           ├── Header CRC32 FCS & Protocol Version Validator
           ├── TCN Sequence-Gap & Packet-Loss Communication Debugger
           └── Fleet Maintenance SQLite Diagnostic Store
```

## V-Model Verification (`make test`)

Compiled with `-std=c++17 -Wall -Wextra -Werror -Wpedantic -fsanitize=address,undefined`:

- **TC-001 (`REQ-001`):** 40-byte big-endian IEC 61375-2-3 TRDP header encoding/decoding & IEEE CRC32 FCS verification.
- **TC-002 (`REQ-002`):** Single-bit header corruption & truncated-frame rejection.
- **TC-003 (`REQ-003`):** TCN sequence-gap & CRC error communication debugger validation.
- **TC-004 (`REQ-004`):** Cyclic fault-debounce state machine (suppresses transient glitches; latches persistent brake-pressure `0x2001` / traction over-temp `0x1002` faults).
- **TC-005 (`REQ-005`):** Bounded 64-slot store-and-forward tunnel blackout recovery preserving CRITICAL faults under overflow.
- **TC-006 (`REQ-006`):** Live loopback **C++17 Vehicle Agent → Python Landside Collector** UDP TRDP transmission verifying 12/12 valid frames persisted to SQLite + 1/1 injected corrupt-CRC frame caught.

## Documentation
- [`docs/REQUIREMENTS_TRACEABILITY_MATRIX.md`](./docs/REQUIREMENTS_TRACEABILITY_MATRIX.md) — Formal V-Model Requirements Traceability Matrix (`REQ-001`..`REQ-006`).
- [`docs/LEARN_TRAIN_IT_STANDARDS.md`](./docs/LEARN_TRAIN_IT_STANDARDS.md) — Concise engineering guide covering IEC 61375 (TCN/TRDP), IEC 50128, IEC 61131, and Train-to-Landside diagnostics.
