#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>

#include "trdp_protocol.hpp"

namespace train_it {

// IEC 61131-style deterministic cyclic fault-debounce state machine
enum class FaultState : uint8_t {
    Normal = 0,
    Debouncing,
    ActiveFault,
    LatchedCritical
};

struct SensorSnapshot {
    uint16_t speed_kmh_x10   = 0;
    int16_t  traction_temp_c = 45;
    uint16_t brake_bar_x100  = 500; // 5.00 bar nominal main brake pipe pressure
    uint64_t timestamp_ms    = 0;
};

struct CommHealthStats {
    uint64_t frames_sent       = 0;
    uint64_t frames_buffered   = 0;
    uint64_t buffer_drops_info = 0;
    uint64_t rx_valid_frames   = 0;
    uint64_t rx_crc_errors     = 0;
    uint64_t rx_seq_gaps       = 0;
};

// Fixed-capacity store-and-forward ring buffer (IEC 50128 bounded-memory style; zero dynamic alloc)
// Under tunnel blackout overflow, evicts lowest-severity telemetry first to preserve CRITICAL faults.
template <std::size_t Capacity>
class BoundedDiagQueue {
public:
    bool push(const TrdpFrame& frame) {
        if (count_ < Capacity) {
            slots_[tail_] = frame;
            tail_ = (tail_ + 1) % Capacity;
            ++count_;
            return true;
        }
        // Buffer full: if incoming is CRITICAL, evict oldest non-critical entry
        if (frame.payload.severity == static_cast<uint8_t>(Severity::Critical)) {
            for (std::size_t i = 0; i < count_; ++i) {
                std::size_t idx = (head_ + i) % Capacity;
                if (slots_[idx].payload.severity < static_cast<uint8_t>(Severity::Critical)) {
                    slots_[idx] = frame;
                    ++dropped_low_prio_;
                    return true;
                }
            }
        }
        ++dropped_low_prio_;
        return false;
    }

    std::optional<TrdpFrame> pop() {
        if (count_ == 0) {
            return std::nullopt;
        }
        TrdpFrame f = slots_[head_];
        head_ = (head_ + 1) % Capacity;
        --count_;
        return f;
    }

    std::size_t size() const { return count_; }
    bool empty() const { return count_ == 0; }
    uint64_t dropped_low_priority() const { return dropped_low_prio_; }

private:
    std::array<TrdpFrame, Capacity> slots_{};
    std::size_t head_             = 0;
    std::size_t tail_             = 0;
    std::size_t count_            = 0;
    uint64_t    dropped_low_prio_ = 0;
};

// On-board Linux Vehicle Diagnostics Agent (cyclic scan + store-and-forward + TCN monitor)
class VehicleDiagnosticsAgent {
public:
    using SendFn = std::function<bool(const std::array<uint8_t, kTrdpFrameSize>&)>;

    explicit VehicleDiagnosticsAgent(uint16_t vehicle_id, uint32_t com_id = 1001, uint8_t debounce_cycles = 3);

    // Cyclic scan step (evaluates thresholds, debounces faults, emits/buffers TRDP PD frames)
    DiagnosticDataset step_cyclic_scan(const SensorSnapshot& snap, bool link_up, const SendFn& send_fn);

    // Flushes buffered offline frames once landside LTE/Wi-Fi link recovers
    std::size_t flush_offline_buffer(const SendFn& send_fn);

    // TCN / TRDP communication debugger: validates inbound frame & detects CRC / sequence gaps
    DecodeError inspect_inbound_trdp(const uint8_t* raw, std::size_t len, TrdpFrame& decoded);

    void reset_latched_fault();

    FaultState      fault_state() const { return state_; }
    std::size_t     buffered_count() const { return queue_.size(); }
    CommHealthStats stats() const;

private:
    uint16_t                 vehicle_id_;
    uint32_t                 com_id_;
    uint8_t                  debounce_threshold_;
    uint8_t                  debounce_counter_ = 0;
    uint32_t                 tx_seq_           = 0;
    bool                     has_last_rx_seq_  = false;
    uint32_t                 last_rx_seq_      = 0;
    FaultState               state_            = FaultState::Normal;
    BoundedDiagQueue<64>     queue_{};
    CommHealthStats          stats_{};
};

// POSIX UDP helper to transmit encoded TRDP PD frames over Linux/macOS sockets
bool send_udp_trdp(const std::string& host, uint16_t port, const std::array<uint8_t, kTrdpFrameSize>& frame);

} // namespace train_it
