#pragma once
// VanneControl binary MQTT frames: type, 16-byte device UUID, payload, CRC-16.
// Multi-byte fields are little-endian; the UUID keeps the byte order of its text form.
// Portable C++ (no Arduino), so the PC test build can check it against the backend's vectors.

#include <stddef.h>
#include <stdint.h>

namespace vc {

const uint8_t MSG_PISTON_STATE   = 0x01;
const uint8_t MSG_STATUS_UPDATE  = 0x02;
const uint8_t MSG_FLOW_READING   = 0x05;
const uint8_t MSG_PISTON_COMMAND = 0x10;

const size_t STATE_FRAME_SIZE  = 29;
const size_t STATUS_FRAME_SIZE = 22;
const size_t FLOW_FRAME_SIZE   = 32;

// Project-specific CRC-16 (XORs 0x8005 while shifting right). Not CRC-16/MODBUS.
uint16_t crc16(const uint8_t* data, size_t length);

// "3f2b8c1e-9d4a-..." -> 0x3f, 0x2b, 0x8c, 0x1e, ... Returns false on malformed input.
bool parseUuid(const char* text, uint8_t out[16]);

// Each encoder returns the frame size, or 0 if an argument is out of range.
size_t encodeStateFrame(uint8_t out[STATE_FRAME_SIZE], const uint8_t uuid[16],
                        uint8_t valve, bool open, uint64_t timestampMs);

size_t encodeStatusFrame(uint8_t out[STATUS_FRAME_SIZE], const uint8_t uuid[16],
                         uint8_t status, uint8_t battery, uint8_t signal);

// Rejects negative, NaN and infinite flow: the backend drops those frames anyway.
size_t encodeFlowFrame(uint8_t out[FLOW_FRAME_SIZE], const uint8_t uuid[16],
                       uint8_t valve, float flowLpm, uint64_t timestampMs);

}  // namespace vc
