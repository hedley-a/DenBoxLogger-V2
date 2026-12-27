#pragma once

#include <stdint.h>
#include <stddef.h>

constexpr uint16_t LOG_BLOCK_BYTES = 128;
constexpr uint16_t LOG_BLOCK_HEADER_BYTES = 8;
constexpr uint16_t LOG_SAMPLES_PER_BLOCK = 60;
constexpr uint16_t LOG_SUPERFRAMES_PER_BLOCK = 15;
constexpr uint32_t LOG_FLASH_BYTES = 2UL * 1024UL * 1024UL;
constexpr uint16_t LOG_BLOCK_CAPACITY = LOG_FLASH_BYTES / LOG_BLOCK_BYTES;

struct LogBlock1Hr {
  uint8_t bytes[LOG_BLOCK_BYTES];
};

static_assert(sizeof(LogBlock1Hr) == LOG_BLOCK_BYTES,
              "Hourly log block must remain exactly 128 bytes");

inline uint16_t logReadU16(const uint8_t *bytes, size_t offset) {
  return static_cast<uint16_t>(bytes[offset]) |
         (static_cast<uint16_t>(bytes[offset + 1]) << 8);
}

inline uint32_t logReadU32(const uint8_t *bytes, size_t offset) {
  return static_cast<uint32_t>(bytes[offset]) |
         (static_cast<uint32_t>(bytes[offset + 1]) << 8) |
         (static_cast<uint32_t>(bytes[offset + 2]) << 16) |
         (static_cast<uint32_t>(bytes[offset + 3]) << 24);
}

inline void logWriteU16(uint8_t *bytes, size_t offset, uint16_t value) {
  bytes[offset] = static_cast<uint8_t>(value);
  bytes[offset + 1] = static_cast<uint8_t>(value >> 8);
}

inline void logWriteU32(uint8_t *bytes, size_t offset, uint32_t value) {
  bytes[offset] = static_cast<uint8_t>(value);
  bytes[offset + 1] = static_cast<uint8_t>(value >> 8);
  bytes[offset + 2] = static_cast<uint8_t>(value >> 16);
  bytes[offset + 3] = static_cast<uint8_t>(value >> 24);
}

inline uint16_t logPackMinute0(uint16_t rawDbp, int8_t occupancy) {
  return static_cast<uint16_t>(
      0x0080U | (rawDbp & 0x007FU) | ((rawDbp & 0x0380U) << 1) |
      ((static_cast<uint16_t>(static_cast<uint8_t>(occupancy)) & 0x1FU) << 11));
}

inline uint16_t logPackDeltaWord(int16_t dbpDelta, int8_t sensorDelta) {
  if (dbpDelta < -64 || dbpDelta > 63) return 0xFFFFU;
  return static_cast<uint16_t>(
      (static_cast<uint8_t>(dbpDelta) & 0x7FU) |
      (static_cast<uint16_t>(static_cast<uint8_t>(sensorDelta)) << 8));
}

inline uint16_t logPackMinute3(uint8_t frame, uint8_t flags,
                               int16_t dbpDelta) {
  if (frame > 14 || dbpDelta < -64 || dbpDelta > 63) return 0xFFFFU;
  return static_cast<uint16_t>(
      (static_cast<uint8_t>(dbpDelta) & 0x7FU) |
      (static_cast<uint16_t>(flags & 0x0FU) << 8) |
      (static_cast<uint16_t>(frame & 0x0FU) << 12));
}

inline bool logBlockHasValidFrame(const uint8_t *bytes) {
  if ((bytes[0] & 0xF8U) != 0xA0U) return false;

  for (uint8_t frame = 0; frame < LOG_SUPERFRAMES_PER_BLOCK; frame++) {
    const uint16_t word = logReadU16(bytes, LOG_BLOCK_HEADER_BYTES + frame * 8U);
    if (word == 0xFFFFU) return frame != 0;
    if ((word & 0x0080U) == 0) return false;
  }
  return true;
}
