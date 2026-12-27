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
  return 0;
}
