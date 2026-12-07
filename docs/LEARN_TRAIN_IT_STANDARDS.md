# Harseet's Train IT Engineering Guide (TCN, TRDP, IEC 61375, IEC 50128, IEC 61131 & V-Model)

Everything below maps directly to your `train-it-trdp-diagnostics` codebase AND to what Siemens Mobility Train IT interviewers ask.

---

## 1. IEC 61375 — Train Communication Network (TCN) & TRDP
Rail vehicles use standardized deterministic networks defined by **IEC 61375**:
- **Legacy TCN:** **MVB** (Multifunction Vehicle Bus inside a single coach) + **WTB** (Wire Train Bus connecting coupled coaches).
- **Modern Ethernet TCN (IEC 61375-2-5 / 3-4):**
  - **ECN** (Ethernet Consist Network — inside a consist/coach)
  - **ETB** (Ethernet Train Backbone — across coupled consists; tracks topology counter `etbTopoCnt` when cars couple/decouple!)
- **TRDP (Train Real-Time Data Protocol — IEC 61375-2-3):**
  - Runs over UDP/TCP on ECN/ETB.
  - **Process Data (PD, `'Pr'`, UDP port 17224):** Cyclic real-time telemetry (speed, brake pressure, traction temp) identified by a 32-bit **`comId`** with a **40-byte big-endian header** protected by an **IEEE 802.3 CRC32 (`headerFcs`)** — implemented in `cpp/src/trdp_protocol.cpp`!
  - **Message Data (MD, `'Mr'`/`'Mp'`):** Event-driven request/reply diagnostics & file/log transfers.
- **Debugging TCN/TRDP issues in the field:** Check `sequenceCounter` gaps (packet loss/switch congestion), `headerFcs` CRC mismatches (corrupt framing/EMI), `etbTopoCnt` / `opTrnTopoCnt` mismatches (train inauguration/coupling mismatch), and endianness (network byte order = big-endian).

## 2. IEC 50128 — Railway Software Safety & V-Model
**IEC 50128** governs software for railway control, protection, and Train IT systems across **SIL 0 (non-safety diagnostics/IT) through SIL 4 (vital interlocking/braking)**:
- **V-Model Lifecycle:**
  - *Left side (Specification & Design):* System Requirements -> Software Requirements -> Software Architecture & Interface Spec (SIS) -> Component Design -> Coding.
  - *Right side (Verification & Validation):* Component/Unit Testing -> Software Integration Testing -> System Integration / Vehicle Commissioning -> Validation.
  - Every requirement (`REQ-001..006`) traces 1:1 to a test (`TC-001..006`) in your **Requirements Traceability Matrix (`docs/REQUIREMENTS_TRACEABILITY_MATRIX.md`)**!
- **Defensive Coding Practices (Demonstrated in Your C++17 Code):**
  - Strict compiler warnings as errors (`-Wall -Wextra -Werror -Wpedantic`) + Sanitizers (`-fsanitize=address,undefined`).
  - **Bounded memory (`BoundedDiagQueue<64>`):** Fixed-size `std::array` ring buffer with zero runtime `new`/`malloc` in the cyclic loop—prevents OOM crashes on embedded Linux train computers.
  - Explicit bounds/null/CRC validation on every external byte before parsing.

## 3. IEC 61131-3 — Programmable Controllers & Cyclic Execution
- **IEC 61131-3** defines PLC programming languages (Structured Text `ST`, Ladder `LD`, Function Block Diagram `FBD`) and **deterministic cyclic scan execution** (Read Inputs -> Execute Logic/State Machine -> Write Outputs on a fixed period, e.g., 50–100 ms).
- Your `VehicleDiagnosticsAgent::step_cyclic_scan()` mirrors this exact pattern: deterministic threshold evaluation + **fault debouncing** (ignoring transient 1–2 cycle sensor noise) + **critical fault latching** (keeping a critical brake-pipe drop active until explicit maintenance reset).

## 4. Vehicle-to-Landside Diagnostics Architecture
- Locomotives travel through tunnels and rural areas with frequent LTE/5G blackouts.
- A reliable Train IT diagnostics stack uses **on-board store-and-forward buffering** (`BoundedDiagQueue` prioritizing `CRITICAL` faults over `INFO` heartbeat telemetry) -> **checksummed wire framing (TRDP)** -> **landside fleet ingestion (Python + SQLite/PostgreSQL)** for predictive maintenance!
