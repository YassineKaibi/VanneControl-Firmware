#include "vc_protocol.h"

#include <cmath>
#include <string.h>

namespace vc {
namespace {

size_t putLe(uint8_t* p, uint64_t value, size_t bytes) {
    for (size_t k = 0; k < bytes; k++) {
        p[k] = (uint8_t)(value >> (8 * k));
    }
    return bytes;
}

size_t putHeader(uint8_t* out, uint8_t type, const uint8_t uuid[16]) {
    out[0] = type;
    memcpy(&out[1], uuid, 16);
    return 17;
}

// Appends the CRC of out[0..length), low byte first, and returns the final size.
size_t finish(uint8_t* out, size_t length) {
    const uint16_t crc = crc16(out, length);
    out[length]     = (uint8_t)(crc & 0xFF);
    out[length + 1] = (uint8_t)(crc >> 8);
    return length + 2;
}

int hexValue(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

bool validValve(uint8_t valve) { return valve >= 1 && valve <= 8; }

}  // namespace

uint16_t crc16(const uint8_t* data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x0001) ? (uint16_t)((crc >> 1) ^ 0x8005) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

bool parseUuid(const char* text, uint8_t out[16]) {
    size_t n = 0;
    int high = -1;
    for (const char* p = text; *p != '\0'; ++p) {
        if (*p == '-') continue;
        const int v = hexValue(*p);
        if (v < 0 || n >= 16) return false;
        if (high < 0) {
            high = v;
        } else {
            out[n++] = (uint8_t)((high << 4) | v);
            high = -1;
        }
    }
    return n == 16 && high < 0;
}

size_t encodeStateFrame(uint8_t out[STATE_FRAME_SIZE], const uint8_t uuid[16],
                        uint8_t valve, bool open, uint64_t timestampMs) {
    if (!validValve(valve)) return 0;
    size_t i = putHeader(out, MSG_PISTON_STATE, uuid);
    out[i++] = valve;
    out[i++] = open ? 0x01 : 0x00;
    i += putLe(&out[i], timestampMs, 8);
    return finish(out, i);
}

size_t encodeStatusFrame(uint8_t out[STATUS_FRAME_SIZE], const uint8_t uuid[16],
                         uint8_t status, uint8_t battery, uint8_t signal) {
    size_t i = putHeader(out, MSG_STATUS_UPDATE, uuid);
    out[i++] = status;
    out[i++] = battery;
    out[i++] = signal;
    return finish(out, i);
}

size_t encodeFlowFrame(uint8_t out[FLOW_FRAME_SIZE], const uint8_t uuid[16],
                       uint8_t valve, float flowLpm, uint64_t timestampMs) {
    if (!validValve(valve) || !std::isfinite(flowLpm) || flowLpm < 0.0f) return 0;
    size_t i = putHeader(out, MSG_FLOW_READING, uuid);
    out[i++] = valve;
    uint32_t bits;
    memcpy(&bits, &flowLpm, sizeof(bits));  // IEEE 754 bit pattern, no numeric conversion
    i += putLe(&out[i], bits, 4);
    i += putLe(&out[i], timestampMs, 8);
    return finish(out, i);
}

}  // namespace vc
