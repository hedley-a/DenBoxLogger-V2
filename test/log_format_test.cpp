#include <assert.h>
#include <string.h>

#include "../src/log_format.h"

int main() {
  assert(sizeof(LogBlock1Hr) == 128);

  const uint16_t absolute = logPackMinute0(1000, -10);
  assert((absolute & 0x0080U) != 0);
  assert((absolute & 0x007FU) == (1000U & 0x007FU));
  assert(((absolute >> 8) & 0x07U) == ((1000U >> 7) & 0x07U));
  assert(((absolute >> 11) & 0x1FU) == (static_cast<uint8_t>(-10) & 0x1FU));

  const uint16_t minDelta = logPackDeltaWord(-64, -127);
  assert((minDelta & 0x0080U) == 0);
  assert((minDelta & 0x007FU) == 0x40U);
  assert((minDelta >> 8) == 0x81U);
  assert((logPackDeltaWord(64, 0)) == 0xFFFFU);
  const uint16_t sensorFault = logPackDeltaWord(1, INT8_MIN);
  assert(sensorFault != 0xFFFFU);
  assert((sensorFault & 0x007FU) == 1);
  assert((sensorFault >> 8) == 0x80U);

  const uint16_t lastFrame = logPackMinute3(14, 0x0A, 63);
  assert((lastFrame & 0x0080U) == 0);
  assert(((lastFrame >> 12) & 0x0FU) == 14);
  assert(((lastFrame >> 8) & 0x0FU) == 0x0A);
  assert((lastFrame & 0x007FU) == 63);

  uint8_t bytes[LOG_BLOCK_BYTES];
  memset(bytes, 0xFF, sizeof(bytes));
  bytes[0] = 0xA6;
  logWriteU16(bytes, LOG_BLOCK_HEADER_BYTES, absolute);
  assert(logBlockHasValidFrame(bytes));
  assert(logReadU16(bytes, LOG_BLOCK_HEADER_BYTES) == absolute);
  assert(logReadU32(bytes, 4) == 0xFFFFFFFFUL);

  bytes[LOG_BLOCK_HEADER_BYTES] &= static_cast<uint8_t>(~0x80U);
  assert(!logBlockHasValidFrame(bytes));

  memset(bytes, 0xFF, sizeof(bytes));
  bytes[0] = static_cast<uint8_t>(LOG_V2_MAGIC | 0x06U);
  logWriteU16(bytes, LOG_BLOCK_HEADER_BYTES, absolute);
  logWriteU16(bytes, LOG_BLOCK_HEADER_BYTES + 2, minDelta);
  logWriteU16(bytes, LOG_BLOCK_HEADER_BYTES + 4, sensorFault);
  logWriteU16(bytes, LOG_BLOCK_HEADER_BYTES + 6,
              logPackMinute3(0, 0x02, 63));
  logWriteU16(bytes, LOG_BLOCK_HEADER_BYTES + 8,
              logV2TimeWord(0, 4, true));
  assert(logBlockFormat(bytes) == LogBlockFormat::V2);
  assert(logBlockHasValidFrame(bytes));
  const uint16_t timeWord =
      logReadU16(bytes, LOG_BLOCK_HEADER_BYTES + 8);
  assert(logV2ElapsedSeconds(timeWord) == 0);
  assert(logV2SampleCount(timeWord) == 4);
  assert(logV2HasPwaAnchor(timeWord));

  const uint16_t finalOffset = logV2TimeWord(2879, 4, false);
  assert(logV2ElapsedSeconds(finalOffset) == 2879);
  assert(logV2SampleCount(finalOffset) == 4);
  assert(!logV2HasPwaAnchor(finalOffset));
  assert(logV2TimeWord(4096, 4, false) == 0xFFFFU);
  assert(logV2TimeWord(1, 5, false) == 0xFFFFU);

  logWriteU16(bytes, LOG_BLOCK_HEADER_BYTES + 10 + 8,
              logV2TimeWord(240, 1, false));
  logWriteU16(bytes, LOG_BLOCK_HEADER_BYTES + 10,
              logPackMinute0(500, 0));
  assert(logBlockHasValidFrame(bytes));
  logWriteU16(bytes, LOG_BLOCK_HEADER_BYTES + 10 + 8,
              logV2TimeWord(0, 1, false));
  assert(!logBlockHasValidFrame(bytes));
  return 0;
}
