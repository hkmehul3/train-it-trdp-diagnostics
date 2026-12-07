#include "diagnostics_agent.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>

namespace train_it {

namespace {
constexpr int16_t  kTractionWarnTempC  = 95;
constexpr int16_t  kTractionCritTempC  = 115;
constexpr uint16_t kBrakeMinSafeBar100 = 320; // 3.20 bar minimum safe brake pipe pressure
} // namespace

VehicleDiagnosticsAgent::VehicleDiagnosticsAgent(uint16_t vehicle_id, uint32_t com_id, uint8_t debounce_cycles)
    : vehicle_id_(vehicle_id), com_id_(com_id), debounce_threshold_(debounce_cycles) {}

DiagnosticDataset VehicleDiagnosticsAgent::step_cyclic_scan(
    const SensorSnapshot& snap,
    bool link_up,
    const SendFn& send_fn
) {
    // Evaluate critical brake pressure drop & traction thermal faults
    bool critical_cond = (snap.brake_bar_x100 < kBrakeMinSafeBar100) ||
                         (snap.traction_temp_c >= kTractionCritTempC);
    bool warn_cond     = (snap.traction_temp_c >= kTractionWarnTempC);

    uint16_t fault_code = 0;
    Subsystem sub = Subsystem::Traction;
    Severity sev = Severity::Info;

    if (critical_cond || warn_cond) {
        if (debounce_counter_ < 255) {
            ++debounce_counter_;
        }
        if (state_ == FaultState::Normal) {
            state_ = FaultState::Debouncing;
        }
        if (debounce_counter_ >= debounce_threshold_) {
            if (critical_cond) {
                state_ = FaultState::LatchedCritical;
            } else if (state_ != FaultState::LatchedCritical) {
                state_ = FaultState::ActiveFault;
            }
        }
    } else {
        debounce_counter_ = 0;
        if (state_ != FaultState::LatchedCritical) {
            state_ = FaultState::Normal;
        }
    }

    if (state_ == FaultState::LatchedCritical) {
        sev = Severity::Critical;
        if (snap.brake_bar_x100 < kBrakeMinSafeBar100) {
            sub = Subsystem::Brakes;
            fault_code = 0x2001; // Main brake pipe pressure below safety threshold
        } else {
            sub = Subsystem::Traction;
            fault_code = 0x1002; // Traction inverter critical over-temperature
        }
    } else if (state_ == FaultState::ActiveFault) {
        sev = Severity::Warning;
        sub = Subsystem::Traction;
        fault_code = 0x1001; // Traction inverter elevated temperature warning
    }

    DiagnosticDataset ds{};
    ds.vehicle_id      = vehicle_id_;
    ds.subsystem       = static_cast<uint8_t>(sub);
    ds.severity        = static_cast<uint8_t>(sev);
    ds.fault_code      = fault_code;
    ds.speed_kmh_x10   = snap.speed_kmh_x10;
    ds.traction_temp_c = snap.traction_temp_c;
    ds.brake_bar_x100  = snap.brake_bar_x100;
    ds.reserved_flags  = static_cast<uint32_t>(state_);
    ds.timestamp_ms    = snap.timestamp_ms;

    TrdpFrame frame{};
    frame.header.sequence_counter = ++tx_seq_;
    frame.header.com_id           = com_id_;
    frame.payload                 = ds;

    if (link_up && send_fn) {
        // Flush any queued offline diagnostics first to preserve chronological order
        flush_offline_buffer(send_fn);
        auto wire = encode_trdp_frame(frame);
        if (send_fn(wire)) {
            ++stats_.frames_sent;
        } else {
            queue_.push(frame);
            ++stats_.frames_buffered;
        }
    } else {
        queue_.push(frame);
        ++stats_.frames_buffered;
    }

    return ds;
}

std::size_t VehicleDiagnosticsAgent::flush_offline_buffer(const SendFn& send_fn) {
    if (!send_fn) {
        return 0;
    }
    std::size_t flushed = 0;
    while (!queue_.empty()) {
        auto next = queue_.pop();
        if (!next.has_value()) {
            break;
        }
        auto wire = encode_trdp_frame(*next);
        if (send_fn(wire)) {
            ++stats_.frames_sent;
            ++flushed;
        } else {
            queue_.push(*next);
            break;
        }
    }
    return flushed;
}

DecodeError VehicleDiagnosticsAgent::inspect_inbound_trdp(
    const uint8_t* raw,
    std::size_t len,
    TrdpFrame& decoded
) {
    DecodeError err = decode_trdp_frame(raw, len, decoded);
    if (err != DecodeError::Ok) {
        if (err == DecodeError::HeaderCrcMismatch) {
            ++stats_.rx_crc_errors;
        }
        return err;
    }

    if (has_last_rx_seq_) {
        uint32_t expected = last_rx_seq_ + 1;
        if (decoded.header.sequence_counter > expected) {
            stats_.rx_seq_gaps += (decoded.header.sequence_counter - expected);
        }
    }
    last_rx_seq_ = decoded.header.sequence_counter;
    has_last_rx_seq_ = true;
    ++stats_.rx_valid_frames;
    return DecodeError::Ok;
}

void VehicleDiagnosticsAgent::reset_latched_fault() {
    debounce_counter_ = 0;
    state_ = FaultState::Normal;
}

CommHealthStats VehicleDiagnosticsAgent::stats() const {
    CommHealthStats s = stats_;
    s.buffer_drops_info = queue_.dropped_low_priority();
    return s;
}

bool send_udp_trdp(const std::string& host, uint16_t port, const std::array<uint8_t, kTrdpFrameSize>& frame) {
    int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return false;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
        ::close(fd);
        return false;
    }
    ssize_t sent = ::sendto(
        fd,
        frame.data(),
        frame.size(),
        0,
        reinterpret_cast<const sockaddr*>(&addr),
        sizeof(addr)
    );
    ::close(fd);
    return sent == static_cast<ssize_t>(frame.size());
}

} // namespace train_it
