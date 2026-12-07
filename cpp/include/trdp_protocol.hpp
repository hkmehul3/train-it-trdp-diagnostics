#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace train_it {

// IEC 61375-2-3 TRDP (Train Real-Time Data Protocol) Process Data (PD) constants
constexpr std::size_t kTrdpHeaderSize = 40;
constexpr std::size_t kDiagPayloadSize = 24;
constexpr std::size_t kTrdpFrameSize = kTrdpHeaderSize + kDiagPayloadSize;
constexpr uint16_t kTrdpProtocolVersion = 0x0100; // v1.0
constexpr uint16_t kTrdpMsgTypePd = 0x5072;       // 'Pr' = Process Data

enum class Subsystem : uint8_t {
    Traction = 1,
    Brakes   = 2,
    Hvac     = 3,
    Doors    = 4,
    AuxPower = 5
};

enum class Severity : uint8_t {
    Info     = 0,
    Warning  = 1,
    Critical = 2
};

struct TrdpHeader {
    uint32_t sequence_counter = 0;
    uint16_t protocol_version = kTrdpProtocolVersion;
    uint16_t msg_type         = kTrdpMsgTypePd;
    uint32_t com_id           = 1001;
    uint32_t etb_topo_cnt     = 1;
    uint32_t op_trn_topo_cnt  = 1;
    uint32_t dataset_length   = kDiagPayloadSize;
    uint32_t reserved         = 0;
    uint32_t reply_com_id     = 0;
    uint32_t reply_ip_addr    = 0;
    uint32_t header_fcs       = 0; // IEEE 802.3 CRC32 over first 36 bytes
};

struct DiagnosticDataset {
    uint16_t vehicle_id        = 0;
    uint8_t  subsystem         = static_cast<uint8_t>(Subsystem::Traction);
    uint8_t  severity          = static_cast<uint8_t>(Severity::Info);
    uint16_t fault_code        = 0;
    uint16_t speed_kmh_x10     = 0; // 0.1 km/h resolution
    int16_t  traction_temp_c   = 0;
    uint16_t brake_bar_x100    = 0; // 0.01 bar resolution
    uint32_t reserved_flags    = 0;
    uint64_t timestamp_ms      = 0;
};

struct TrdpFrame {
    TrdpHeader        header;
    DiagnosticDataset payload;
};

enum class DecodeError {
    Ok = 0,
    InvalidLength,
    BadProtocolVersion,
    BadMsgType,
    HeaderCrcMismatch,
    DatasetLengthMismatch
};

uint32_t compute_crc32_ieee(const uint8_t* data, std::size_t len);

// Encodes TRDP PD frame into network byte order (big-endian) with computed FCS CRC32
std::array<uint8_t, kTrdpFrameSize> encode_trdp_frame(const TrdpFrame& frame);

// Decodes and validates TRDP PD frame, rejecting bad versions, lengths, or CRC mismatches
DecodeError decode_trdp_frame(const uint8_t* bytes, std::size_t len, TrdpFrame& out_frame);

} // namespace train_it
