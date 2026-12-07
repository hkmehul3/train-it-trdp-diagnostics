#include "trdp_protocol.hpp"

namespace train_it {

namespace {

inline void put_be16(uint8_t* dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[1] = static_cast<uint8_t>(v & 0xFFu);
}

inline void put_be32(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[3] = static_cast<uint8_t>(v & 0xFFu);
}

inline void put_be64(uint8_t* dst, uint64_t v) {
    put_be32(dst, static_cast<uint32_t>((v >> 32) & 0xFFFFFFFFu));
    put_be32(dst + 4, static_cast<uint32_t>(v & 0xFFFFFFFFu));
}

inline uint16_t get_be16(const uint8_t* src) {
    return static_cast<uint16_t>((static_cast<uint16_t>(src[0]) << 8) | src[1]);
}

inline uint32_t get_be32(const uint8_t* src) {
    return (static_cast<uint32_t>(src[0]) << 24) |
           (static_cast<uint32_t>(src[1]) << 16) |
           (static_cast<uint32_t>(src[2]) << 8)  |
            static_cast<uint32_t>(src[3]);
}

inline uint64_t get_be64(const uint8_t* src) {
    return (static_cast<uint64_t>(get_be32(src)) << 32) | get_be32(src + 4);
}

} // namespace

uint32_t compute_crc32_ieee(const uint8_t* data, std::size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

std::array<uint8_t, kTrdpFrameSize> encode_trdp_frame(const TrdpFrame& frame) {
    std::array<uint8_t, kTrdpFrameSize> buf{};
    uint8_t* p = buf.data();

    // 40-byte IEC 61375-2-3 TRDP Process Data Header (big-endian)
    put_be32(p + 0,  frame.header.sequence_counter);
    put_be16(p + 4,  frame.header.protocol_version);
    put_be16(p + 6,  frame.header.msg_type);
    put_be32(p + 8,  frame.header.com_id);
    put_be32(p + 12, frame.header.etb_topo_cnt);
    put_be32(p + 16, frame.header.op_trn_topo_cnt);
    put_be32(p + 20, kDiagPayloadSize);
    put_be32(p + 24, frame.header.reserved);
    put_be32(p + 28, frame.header.reply_com_id);
    put_be32(p + 32, frame.header.reply_ip_addr);

    uint32_t fcs = compute_crc32_ieee(p, 36);
    put_be32(p + 36, fcs);

    // 24-byte Locomotive Diagnostic Dataset
    uint8_t* d = p + kTrdpHeaderSize;
    put_be16(d + 0,  frame.payload.vehicle_id);
    d[2] = frame.payload.subsystem;
    d[3] = frame.payload.severity;
    put_be16(d + 4,  frame.payload.fault_code);
    put_be16(d + 6,  frame.payload.speed_kmh_x10);
    put_be16(d + 8,  static_cast<uint16_t>(frame.payload.traction_temp_c));
    put_be16(d + 10, frame.payload.brake_bar_x100);
    put_be32(d + 12, frame.payload.reserved_flags);
    put_be64(d + 16, frame.payload.timestamp_ms);

    return buf;
}

DecodeError decode_trdp_frame(const uint8_t* bytes, std::size_t len, TrdpFrame& out_frame) {
    if (bytes == nullptr || len != kTrdpFrameSize) {
        return DecodeError::InvalidLength;
    }

    uint32_t expected_fcs = compute_crc32_ieee(bytes, 36);
    uint32_t received_fcs = get_be32(bytes + 36);
    if (expected_fcs != received_fcs) {
        return DecodeError::HeaderCrcMismatch;
    }

    TrdpHeader h{};
    h.sequence_counter = get_be32(bytes + 0);
    h.protocol_version = get_be16(bytes + 4);
    h.msg_type         = get_be16(bytes + 6);
    h.com_id           = get_be32(bytes + 8);
    h.etb_topo_cnt     = get_be32(bytes + 12);
    h.op_trn_topo_cnt  = get_be32(bytes + 16);
    h.dataset_length   = get_be32(bytes + 20);
    h.reserved         = get_be32(bytes + 24);
    h.reply_com_id     = get_be32(bytes + 28);
    h.reply_ip_addr    = get_be32(bytes + 32);
    h.header_fcs       = received_fcs;

    if (h.protocol_version != kTrdpProtocolVersion) {
        return DecodeError::BadProtocolVersion;
    }
    if (h.msg_type != kTrdpMsgTypePd) {
        return DecodeError::BadMsgType;
    }
    if (h.dataset_length != kDiagPayloadSize) {
        return DecodeError::DatasetLengthMismatch;
    }

    const uint8_t* d = bytes + kTrdpHeaderSize;
    DiagnosticDataset ds{};
    ds.vehicle_id      = get_be16(d + 0);
    ds.subsystem       = d[2];
    ds.severity        = d[3];
    ds.fault_code      = get_be16(d + 4);
    ds.speed_kmh_x10   = get_be16(d + 6);
    ds.traction_temp_c = static_cast<int16_t>(get_be16(d + 8));
    ds.brake_bar_x100  = get_be16(d + 10);
    ds.reserved_flags  = get_be32(d + 12);
    ds.timestamp_ms    = get_be64(d + 16);

    out_frame.header  = h;
    out_frame.payload = ds;
    return DecodeError::Ok;
}

} // namespace train_it
