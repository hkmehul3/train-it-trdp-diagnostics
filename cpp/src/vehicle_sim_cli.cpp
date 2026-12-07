#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include "diagnostics_agent.hpp"
#include "trdp_protocol.hpp"

int main(int argc, char** argv) {
    std::string host = "127.0.0.1";
    uint16_t port = 17224; // Standard IEC 61375-2-3 TRDP PD UDP port
    uint16_t vehicle_id = 4012;
    bool inject_corrupt = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--host" && i + 1 < argc) host = argv[++i];
        else if (arg == "--port" && i + 1 < argc) port = static_cast<uint16_t>(std::stoi(argv[++i]));
        else if (arg == "--vehicle" && i + 1 < argc) vehicle_id = static_cast<uint16_t>(std::stoi(argv[++i]));
        else if (arg == "--inject-corrupt") inject_corrupt = true;
    }

    train_it::VehicleDiagnosticsAgent agent(vehicle_id, 1001, 3);
    auto udp_sender = [&](const std::array<uint8_t, train_it::kTrdpFrameSize>& wire) {
        return train_it::send_udp_trdp(host, port, wire);
    };

    uint64_t ts = 1765000000000ULL;

    // Phase 1: Nominal cruise (5 cycles, link UP)
    for (int i = 0; i < 5; ++i) {
        agent.step_cyclic_scan({1200, 62, 500, ts += 100}, true, udp_sender);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Phase 2: Tunnel blackout (link DOWN) + brake pipe pressure drop -> LatchedCritical fault buffered
    for (int i = 0; i < 5; ++i) {
        agent.step_cyclic_scan({850, 74, 290, ts += 100}, false, udp_sender);
    }

    // Optional corrupted-CRC frame injection to test landside TCN communication debugger
    if (inject_corrupt) {
        train_it::TrdpFrame bad{};
        bad.header.sequence_counter = 999;
        bad.payload.vehicle_id = vehicle_id;
        auto wire = train_it::encode_trdp_frame(bad);
        wire[10] ^= 0xFFu; // Flip bits inside ComID -> breaks header FCS CRC32
        train_it::send_udp_trdp(host, port, wire);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Phase 3: Tunnel exit (link UP) -> flushes all buffered offline frames + live telemetry
    for (int i = 0; i < 2; ++i) {
        agent.step_cyclic_scan({0, 68, 495, ts += 100}, true, udp_sender);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    auto s = agent.stats();
    std::cout << "[VEHICLE_AGENT] vehicle=" << vehicle_id
              << " sent=" << s.frames_sent
              << " buffered_during_blackout=" << s.frames_buffered
              << " remaining_buf=" << agent.buffered_count()
              << " fault_state=" << static_cast<int>(agent.fault_state()) << "\n";
    return 0;
}
