#pragma once

#include <stdint.h>
#include <stddef.h>

constexpr uint16_t LOG_BLOCK_BYTES = 128;
constexpr uint16_t LOG_BLOCK_HEADER_BYTES = 8;
constexpr uint16_t LOG_V1_SAMPLES_PER_BLOCK = 60;
constexpr uint16_t LOG_V1_SUPERFRAMES_PER_BLOCK = 15;
constexpr uint16_t LOG_SAMPLES_PER_BLOCK = 48;
constexpr uint16_t LOG_SUPERFRAMES_PER_BLOCK = 12;
constexpr uint8_t LOG_V1_MAGIC = 0xA0;
constexpr uint8_t LOG_V2_MAGIC = 0xA8;
constexpr uint8_t LOG_MAGIC_MASK = 0xF8;
constexpr uint16_t LOG_V2_SUPERFRAME_BYTES = 10;
constexpr uint16_t LOG_V2_TIME_OFFSET_MASK = 0x0FFF;
constexpr uint16_t LOG_V2_TIME_ANCHOR_MASK = 0x1000;
constexpr uint16_t LOG_V2_SAMPLE_COUNT_SHIFT = 13;
constexpr uint16_t LOG_V2_SAMPLE_COUNT_MASK = 0xE000;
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

enum class LogBlockFormat : uint8_t {
  INVALID = 0,
  V1 = 1,
  V2 = 2
};

inline LogBlockFormat logBlockFormat(const uint8_t *bytes) {
  const uint8_t magic = bytes[0] & LOG_MAGIC_MASK;
  if (magic == LOG_V1_MAGIC) return LogBlockFormat::V1;
  if (magic == LOG_V2_MAGIC) return LogBlockFormat::V2;
  return LogBlockFormat::INVALID;
}

inline uint16_t logV2TimeWord(uint16_t elapsedSeconds, uint8_t sampleCount,
                              bool pwaAnchor) {
  if (elapsedSeconds > LOG_V2_TIME_OFFSET_MASK || sampleCount > 4) {
    return 0xFFFFU;
  }
  return static_cast<uint16_t>(
      elapsedSeconds |
      (pwaAnchor ? LOG_V2_TIME_ANCHOR_MASK : 0U) |
      (static_cast<uint16_t>(sampleCount) << LOG_V2_SAMPLE_COUNT_SHIFT));
}

inline uint16_t logV2ElapsedSeconds(uint16_t timeWord) {
  return timeWord & LOG_V2_TIME_OFFSET_MASK;
}

inline uint8_t logV2SampleCount(uint16_t timeWord) {
  return static_cast<uint8_t>(
      (timeWord & LOG_V2_SAMPLE_COUNT_MASK) >> LOG_V2_SAMPLE_COUNT_SHIFT);
}

inline bool logV2HasPwaAnchor(uint16_t timeWord) {
  return (timeWord & LOG_V2_TIME_ANCHOR_MASK) != 0;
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
  const LogBlockFormat format = logBlockFormat(bytes);
  if (format == LogBlockFormat::INVALID) return false;

  if (format == LogBlockFormat::V1) {
    for (uint8_t frame = 0; frame < LOG_V1_SUPERFRAMES_PER_BLOCK; frame++) {
      const uint16_t word =
          logReadU16(bytes, LOG_BLOCK_HEADER_BYTES + frame * 8U);
      if (word == 0xFFFFU) return frame != 0;
      if ((word & 0x0080U) == 0) return false;
    }
    return true;
  }

  uint16_t previousElapsed = 0;
  for (uint8_t frame = 0; frame < LOG_SUPERFRAMES_PER_BLOCK; frame++) {
    const size_t offset =
        LOG_BLOCK_HEADER_BYTES + frame * LOG_V2_SUPERFRAME_BYTES;
    const uint16_t timeWord = logReadU16(bytes, offset + 8U);
    if (timeWord == 0xFFFFU) return frame != 0;

    const uint8_t sampleCount = logV2SampleCount(timeWord);
    const uint16_t elapsed = logV2ElapsedSeconds(timeWord);
    if (sampleCount == 0 || (frame > 0 && elapsed <= previousElapsed)) {
      return false;
    }
    if (frame > 0 && logV2HasPwaAnchor(timeWord)) return false;

    const uint16_t minute0 = logReadU16(bytes, offset);
    if ((minute0 & 0x0080U) == 0) return false;
    for (uint8_t minute = 1; minute < sampleCount; minute++) {
      const uint16_t word = logReadU16(bytes, offset + minute * 2U);
      if (word != 0xFFFFU && (word & 0x0080U) != 0) return false;
    }

    const uint16_t minute3 = logReadU16(bytes, offset + 6U);
    if (sampleCount == 4 && minute3 != 0xFFFFU &&
        ((minute3 >> 12) & 0x0FU) != frame) {
      return false;
    }
    previousElapsed = elapsed;
  }
  return true;
}
