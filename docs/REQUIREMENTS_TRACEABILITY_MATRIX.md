# V-Model Requirements Traceability Matrix (RTM)

Structured following **IEC 50128** V-Model traceability practices linking System Requirements -> Software Interface / Design Modules -> Automated Verification Evidence.

| Req ID | Requirement Description | Design / Code Module | Verification Test | Verification Level |
| :--- | :--- | :--- | :--- | :--- |
| **REQ-001** | Encode/decode 40-byte big-endian IEC 61375-2-3 TRDP PD header (`v1.0`, `'Pr'`, ComID, ETB/OpTrn topo counts, IEEE CRC32 FCS) + 24-byte vehicle diagnostic dataset. | `cpp/src/trdp_protocol.cpp` (`encode_trdp_frame`, `decode_trdp_frame`) | `TC-001` (`test_req001_trdp_big_endian_roundtrip`) | Unit Test (ASan/UBSan) |
| **REQ-002** | Reject any TRDP frame with a corrupted header CRC32 FCS, bad protocol version/message type, or truncated length. | `cpp/src/trdp_protocol.cpp` (`compute_crc32_ieee`, `decode_trdp_frame`) | `TC-002` (`test_req002_corrupt_header_rejection`) | Unit / Negative Test |
| **REQ-003** | Detect TCN communication anomalies including sequence-counter gaps and header CRC errors for field debugging. | `cpp/src/diagnostics_agent.cpp` (`inspect_inbound_trdp`) | `TC-003` (`test_req003_tcn_sequence_gap_debugger`) | Unit / Comm Debug Test |
| **REQ-004** | Suppress transient sensor glitches via deterministic cyclic debouncing while latching persistent critical brake-pressure (`< 3.20 bar`) and traction over-temp (`>= 115 °C`) faults until maintenance reset. | `cpp/src/diagnostics_agent.cpp` (`step_cyclic_scan`) | `TC-004` (`test_req004_cyclic_debounce_and_critical_latch`) | State-Machine Test |
| **REQ-005** | Buffer diagnostics during tunnel/cellular blackout in fixed-capacity bounded memory (no unbounded heap growth), preserving `CRITICAL` faults over `INFO` telemetry if buffer saturates. | `cpp/include/diagnostics_agent.hpp` (`BoundedDiagQueue<64>`) | `TC-005` (`test_req005_bounded_ring_buffer_blackout_recovery`) | Fault-Injection Test |
| **REQ-006** | Transmit live TRDP PD frames over UDP from the Linux C++17 vehicle agent to the Python landside collector, flushing blackout buffers on reconnect, persisting valid records to SQLite, and catching corrupted frames. | `cpp/src/vehicle_sim_cli.cpp` + `python/landside_collector.py` | `TC-006` (`run_e2e_vmodel_test` -> `reports/e2e_vmodel_report.json`) | System / E2E Integration Test |
