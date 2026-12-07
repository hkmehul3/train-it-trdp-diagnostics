#include <cassert>
#include <iostream>
#include <vector>

#include "diagnostics_agent.hpp"
#include "trdp_protocol.hpp"

using namespace train_it;

static void test_req001_trdp_big_endian_roundtrip() {
    TrdpFrame in{};
    in.header.sequence_counter = 42;
    in.header.com_id           = 2048;
    in.header.etb_topo_cnt     = 7;
    in.header.op_trn_topo_cnt  = 3;
    in.payload.vehicle_id      = 4012;
    in.payload.subsystem       = static_cast<uint8_t>(Subsystem::Brakes);
    in.payload.severity        = static_cast<uint8_t>(Severity::Critical);
    in.payload.fault_code      = 0x2001;
    in.payload.speed_kmh_x10   = 1425;
    in.payload.traction_temp_c = -12; // Cold winter test (signed int16)
    in.payload.brake_bar_x100  = 285;
    in.payload.timestamp_ms    = 1765001234567ULL;

    auto wire = encode_trdp_frame(in);
    assert(wire.size() == kTrdpFrameSize);
    // Verify big-endian 'Pr' msgType at bytes 6..7
    assert(wire[6] == 'P' && wire[7] == 'r');

    TrdpFrame out{};
    DecodeError err = decode_trdp_frame(wire.data(), wire.size(), out);
    assert(err == DecodeError::Ok);
    assert(out.header.sequence_counter == 42);
    assert(out.header.com_id == 2048);
    assert(out.payload.vehicle_id == 4012);
    assert(out.payload.fault_code == 0x2001);
    assert(out.payload.traction_temp_c == -12);
    assert(out.payload.timestamp_ms == 1765001234567ULL);
    std::cout << "[PASS] TC-001 (REQ-001): TRDP 40-byte big-endian framing & IEEE CRC32 round-trip\n";
}

static void test_req002_corrupt_header_rejection() {
    TrdpFrame f{};
    f.header.sequence_counter = 1;
    auto wire = encode_trdp_frame(f);

    // Flip 1 bit in header ComID -> must fail CRC32 FCS check
    wire[11] ^= 0x01u;
    TrdpFrame out{};
    assert(decode_trdp_frame(wire.data(), wire.size(), out) == DecodeError::HeaderCrcMismatch);

    // Truncated packet -> InvalidLength
    assert(decode_trdp_frame(wire.data(), wire.size() - 4, out) == DecodeError::InvalidLength);
    std::cout << "[PASS] TC-002 (REQ-002): Corrupted TRDP header CRC32 & truncated frame rejection\n";
}

static void test_req003_tcn_sequence_gap_debugger() {
    VehicleDiagnosticsAgent dbg(4012);
    TrdpFrame f{};
    TrdpFrame out{};

    f.header.sequence_counter = 10;
    auto w10 = encode_trdp_frame(f);
    assert(dbg.inspect_inbound_trdp(w10.data(), w10.size(), out) == DecodeError::Ok);

    // Skip sequences 11, 12, 13 -> gap of 3 packets
    f.header.sequence_counter = 14;
    auto w14 = encode_trdp_frame(f);
    assert(dbg.inspect_inbound_trdp(w14.data(), w14.size(), out) == DecodeError::Ok);

    // Corrupt packet -> increments rx_crc_errors
    w14[2] ^= 0x80u;
    assert(dbg.inspect_inbound_trdp(w14.data(), w14.size(), out) == DecodeError::HeaderCrcMismatch);

    auto s = dbg.stats();
    assert(s.rx_valid_frames == 2);
    assert(s.rx_seq_gaps == 3);
    assert(s.rx_crc_errors == 1);
    std::cout << "[PASS] TC-003 (REQ-003): TCN sequence-gap & CRC communication fault debugger\n";
}

static void test_req004_cyclic_debounce_and_critical_latch() {
    VehicleDiagnosticsAgent agent(4012, 1001, 3);
    auto noop = [](const std::array<uint8_t, kTrdpFrameSize>&) { return true; };

    // Transient 2-cycle spike below debounce threshold (3) must NOT latch ActiveFault
    agent.step_cyclic_scan({1000, 100, 500, 1}, true, noop);
    agent.step_cyclic_scan({1000, 100, 500, 2}, true, noop);
    assert(agent.fault_state() == FaultState::Debouncing);

    // Recovery resets debounce cleanly
    agent.step_cyclic_scan({1000, 70, 500, 3}, true, noop);
    assert(agent.fault_state() == FaultState::Normal);

    // 3 consecutive critical brake pressure drops -> LatchedCritical (0x2001)
    DiagnosticDataset ds{};
    for (uint64_t t = 4; t <= 6; ++t) {
        ds = agent.step_cyclic_scan({900, 70, 280, t}, true, noop);
    }
    assert(agent.fault_state() == FaultState::LatchedCritical);
    assert(ds.fault_code == 0x2001);
    assert(ds.severity == static_cast<uint8_t>(Severity::Critical));

    // Remains latched even after pressure returns until explicit maintenance reset
    agent.step_cyclic_scan({0, 60, 500, 7}, true, noop);
    assert(agent.fault_state() == FaultState::LatchedCritical);
    agent.reset_latched_fault();
    assert(agent.fault_state() == FaultState::Normal);
    std::cout << "[PASS] TC-004 (REQ-004): IEC 61131-style cyclic fault debounce & critical latching\n";
}

static void test_req005_bounded_ring_buffer_blackout_recovery() {
    VehicleDiagnosticsAgent agent(4012, 1001, 2);
    std::vector<TrdpFrame> received;
    auto capture = [&](const std::array<uint8_t, kTrdpFrameSize>& wire) {
        TrdpFrame dec{};
        assert(decode_trdp_frame(wire.data(), wire.size(), dec) == DecodeError::Ok);
        received.push_back(dec);
        return true;
    };

    // Simulate long tunnel blackout exceeding 64-slot ring buffer (70 INFO + 3 CRITICAL frames)
    for (uint64_t t = 1; t <= 70; ++t) {
        agent.step_cyclic_scan({1100, 65, 500, t}, false, capture);
    }
    for (uint64_t t = 71; t <= 73; ++t) {
        agent.step_cyclic_scan({900, 125, 500, t}, false, capture);
    }
    assert(agent.buffered_count() == 64);
    assert(received.empty());

    // Link returns -> flush must deliver bounded buffer with critical faults preserved
    std::size_t flushed = agent.flush_offline_buffer(capture);
    assert(flushed == 64);
    assert(agent.buffered_count() == 0);

    int critical_preserved = 0;
    for (const auto& f : received) {
        if (f.payload.severity == static_cast<uint8_t>(Severity::Critical)) {
            ++critical_preserved;
        }
    }
    assert(critical_preserved >= 2);
    std::cout << "[PASS] TC-005 (REQ-005): Bounded store-and-forward ring buffer preserves CRITICAL faults across overflow\n";
}

int main() {
    test_req001_trdp_big_endian_roundtrip();
    test_req002_corrupt_header_rejection();
    test_req003_tcn_sequence_gap_debugger();
    test_req004_cyclic_debounce_and_critical_latch();
    test_req005_bounded_ring_buffer_blackout_recovery();
    std::cout << "ALL 5 C++17 V-MODEL UNIT & FAULT-INJECTION TESTS PASSED.\n";
    return 0;
}
