#!/usr/bin/env python3
"""
Python Landside Diagnostics Telemetry Collector & E2E V-Model Verifier.
Receives live IEC 61375-2-3 TRDP PD UDP frames from the Linux C++17 vehicle agent,
validates header CRC32 FCS, tracks TCN sequence gaps / CRC faults, and persists
diagnostic records to SQLite for fleet maintenance analysis.
"""

import json
import socket
import sqlite3
import struct
import subprocess
import threading
import time
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TRDP_HEADER_FMT = ">IHHIIIIIIII"
TRDP_PAYLOAD_FMT = ">HBBHHhHIQ"
TRDP_HEADER_SIZE = 40
TRDP_PAYLOAD_SIZE = 24
TRDP_FRAME_SIZE = TRDP_HEADER_SIZE + TRDP_PAYLOAD_SIZE
TRDP_VERSION = 0x0100
TRDP_MSG_TYPE_PD = 0x5072  # 'Pr'


def decode_trdp_packet(raw: bytes):
    if len(raw) != TRDP_FRAME_SIZE:
        return None, "INVALID_LENGTH"
    fields = struct.unpack(TRDP_HEADER_FMT, raw[:TRDP_HEADER_SIZE])
    seq, ver, msg_type, com_id, etb_topo, op_topo, ds_len, _res, _rcid, _rip, rx_fcs = fields
    calc_fcs = zlib.crc32(raw[:36]) & 0xFFFFFFFF
    if calc_fcs != rx_fcs:
        return None, "CRC_MISMATCH"
    if ver != TRDP_VERSION or msg_type != TRDP_MSG_TYPE_PD or ds_len != TRDP_PAYLOAD_SIZE:
        return None, "BAD_HEADER"

    veh_id, subsys, sev, fault_code, spd_x10, temp_c, brake_x100, flags, ts_ms = struct.unpack(
        TRDP_PAYLOAD_FMT, raw[TRDP_HEADER_SIZE:]
    )
    return {
        "sequence": seq,
        "com_id": com_id,
        "etb_topo_cnt": etb_topo,
        "op_trn_topo_cnt": op_topo,
        "vehicle_id": veh_id,
        "subsystem": subsys,
        "severity": sev,
        "fault_code": fault_code,
        "speed_kmh": round(spd_x10 / 10.0, 1),
        "traction_temp_c": temp_c,
        "brake_bar": round(brake_x100 / 100.0, 2),
        "fault_state": flags,
        "timestamp_ms": ts_ms,
    }, "OK"


class LandsideCollector:
    def __init__(self, db_path: Path):
        self.db_path = db_path
        self.conn = sqlite3.connect(str(db_path), check_same_thread=False)
        self.conn.execute(
            """
            CREATE TABLE IF NOT EXISTS vehicle_diagnostics (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                sequence INTEGER,
                vehicle_id INTEGER,
                subsystem INTEGER,
                severity INTEGER,
                fault_code INTEGER,
                speed_kmh REAL,
                traction_temp_c INTEGER,
                brake_bar REAL,
                timestamp_ms INTEGER
            )
            """
        )
        self.conn.commit()
        self.valid_frames = 0
        self.crc_errors = 0
        self.seq_gaps = 0
        self.critical_faults = 0
        self._last_seq = None

    def ingest(self, raw: bytes):
        rec, status = decode_trdp_packet(raw)
        if status != "OK":
            if status == "CRC_MISMATCH":
                self.crc_errors += 1
            return status

        if self._last_seq is not None and rec["sequence"] > self._last_seq + 1:
            self.seq_gaps += rec["sequence"] - (self._last_seq + 1)
        self._last_seq = rec["sequence"]

        self.valid_frames += 1
        if rec["severity"] == 2:
            self.critical_faults += 1

        self.conn.execute(
            """
            INSERT INTO vehicle_diagnostics
            (sequence, vehicle_id, subsystem, severity, fault_code, speed_kmh, traction_temp_c, brake_bar, timestamp_ms)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                rec["sequence"],
                rec["vehicle_id"],
                rec["subsystem"],
                rec["severity"],
                rec["fault_code"],
                rec["speed_kmh"],
                rec["traction_temp_c"],
                rec["brake_bar"],
                rec["timestamp_ms"],
            ),
        )
        self.conn.commit()
        return "OK"

    def close(self):
        self.conn.close()


def run_e2e_vmodel_test():
    reports_dir = ROOT / "reports"
    reports_dir.mkdir(exist_ok=True)
    db_path = reports_dir / "landside_fleet.sqlite"
    if db_path.exists():
        db_path.unlink()

    collector = LandsideCollector(db_path)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.settimeout(0.5)

    stop_evt = threading.Event()

    def serve():
        while not stop_evt.is_set():
            try:
                data, _addr = sock.recvfrom(2048)
                collector.ingest(data)
            except socket.timeout:
                continue

    t = threading.Thread(target=serve, daemon=True)
    t.start()

    sim_bin = ROOT / "build" / "vehicle_sim_cli"
    proc = subprocess.run(
        [str(sim_bin), "--host", "127.0.0.1", "--port", str(port), "--vehicle", "4012", "--inject-corrupt"],
        text=True,
        capture_output=True,
        check=True,
    )
    print(proc.stdout.strip())

    # Allow UDP packets to flush
    time.sleep(0.3)
    stop_evt.set()
    t.join(timeout=2.0)
    sock.close()

    rows = collector.conn.execute("SELECT COUNT(*) FROM vehicle_diagnostics").fetchone()[0]
    crit_rows = collector.conn.execute(
        "SELECT COUNT(*) FROM vehicle_diagnostics WHERE severity = 2 AND fault_code = ?", (0x2001,)
    ).fetchone()[0]

    summary = {
        "req_id": "REQ-006",
        "test_id": "TC-006",
        "udp_port": port,
        "valid_frames_received": collector.valid_frames,
        "sqlite_rows_persisted": rows,
        "critical_brake_faults_stored": crit_rows,
        "corrupt_crc_frames_caught": collector.crc_errors,
        "sequence_gaps_detected": collector.seq_gaps,
    }
    collector.close()

    assert summary["valid_frames_received"] == 12, f"Expected 12 valid frames, got {summary}"
    assert summary["sqlite_rows_persisted"] == 12
    assert summary["critical_brake_faults_stored"] >= 3
    assert summary["corrupt_crc_frames_caught"] == 1
    assert summary["sequence_gaps_detected"] == 0

    out_json = reports_dir / "e2e_vmodel_report.json"
    out_json.write_text(json.dumps(summary, indent=2) + "\n")
    print("[PASS] TC-006 (REQ-006): Live C++17 -> Python UDP TRDP E2E & SQLite Landside Verification")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    run_e2e_vmodel_test()
