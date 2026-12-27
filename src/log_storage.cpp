#include <Adafruit_SPIFlash.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "config.h"
#include "log_format.h"

static constexpr uint32_t LOG_META_MAGIC = 0x324C4244UL;
static constexpr uint16_t LOG_META_VERSION = 1;
static constexpr uint32_t LOG_SECTOR_BYTES = 4096;
static constexpr uint8_t LOG_META_ERASE_PENDING = 0x01;
static constexpr uint8_t LOG_META_WRITE_PENDING = 0x02;
static constexpr uint8_t LOG_BATTERY_INDEX[7] = {7, 6, 3, 2, 1, 0, 0};
static constexpr const char *LOG_META_PATHS[] = {
    "/log_state_a.bin", "/log_state_b.bin"};

struct __attribute__((packed)) LogStoreMetadata {
  uint32_t magic;
  uint16_t version;
  uint32_t generation;
  uint16_t nextSlot;
  uint16_t blockCount;
  uint16_t runtimeHours;
  uint32_t runtimeRemainderMs;
  uint8_t sessionId;
  uint8_t flags;
  uint16_t pendingSlot;
  uint16_t pendingHours;
  uint32_t pendingRemainderMs;
  uint8_t pendingSession;
  uint8_t reserved;
  uint32_t crc;
};

static Adafruit_FlashTransport_QSPI logTransport;
static Adafruit_SPIFlash logFlash(&logTransport, false);
static LogStoreMetadata metadata = {};
static LogBlock1Hr activeBlock;
static uint8_t activeSampleCount = 0;
static uint8_t activeSummaryFlags = 0;
static uint8_t activeBatteryLevel = 0;
static uint32_t activeStartMs = 0;
static uint32_t activeEpoch = 0xFFFFFFFFUL;
static uint32_t runtimeCheckpointMs = 0;
static uint16_t previousDbpRaw = 0xFFFFU;
static uint16_t frameDbpRaw = 0xFFFFU;
static float frameDbpTemp = NAN;
static uint8_t bootErrorFlags = 0;
static bool metadataReady = false;
static bool storageHealthy = false;
static bool flashReading = false;

static uint32_t crc32(const uint8_t *data, size_t length) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
    }
  }
  return ~crc;
}

static bool metadataValid(const LogStoreMetadata &candidate) {
  return candidate.magic == LOG_META_MAGIC &&
         candidate.version == LOG_META_VERSION &&
         candidate.nextSlot < LOG_BLOCK_CAPACITY &&
         candidate.blockCount <= LOG_BLOCK_CAPACITY &&
         candidate.crc ==
             crc32(reinterpret_cast<const uint8_t *>(&candidate),
                   offsetof(LogStoreMetadata, crc));
}

static bool readMetadataFile(const char *path, LogStoreMetadata &out,
                             bool &exists) {
  Adafruit_LittleFS_Namespace::File file =
      InternalFS.open(path, Adafruit_LittleFS_Namespace::FILE_O_READ);
  exists = static_cast<bool>(file);
  if (!exists) return false;

  const int bytesRead =
      file.read(reinterpret_cast<uint8_t *>(&out), sizeof(out));
  file.close();
  return bytesRead == static_cast<int>(sizeof(out)) && metadataValid(out);
}

static bool writeMetadata(LogStoreMetadata candidate) {
  candidate.magic = LOG_META_MAGIC;
  candidate.version = LOG_META_VERSION;
  candidate.generation = metadata.generation + 1;
  candidate.crc =
      crc32(reinterpret_cast<const uint8_t *>(&candidate),
            offsetof(LogStoreMetadata, crc));

  const char *path = LOG_META_PATHS[candidate.generation & 1U];
  InternalFS.remove(path);
  Adafruit_LittleFS_Namespace::File file =
      InternalFS.open(path, Adafruit_LittleFS_Namespace::FILE_O_WRITE);
  if (!file) return false;

  const size_t written =
      file.write(reinterpret_cast<const uint8_t *>(&candidate),
                 sizeof(candidate));
  file.close();
  if (written != sizeof(candidate)) return false;

  metadata = candidate;
  return true;
}

static bool openFlash() {
  if (logFlash.begin() && logFlash.size() >= LOG_FLASH_BYTES) return true;
  logFlash.end();
  logTransport.begin();
  logTransport.runCommand(0xB9);
  logTransport.end();
  pinMode(PIN_QSPI_CS, OUTPUT);
  digitalWrite(PIN_QSPI_CS, HIGH);
  return false;
}

static void closeFlash() {
  logFlash.end();
  logTransport.begin();
  logTransport.runCommand(0xB9);
  logTransport.end();
  pinMode(PIN_QSPI_CS, OUTPUT);
  digitalWrite(PIN_QSPI_CS, HIGH);
}

static bool advancePastPendingWrite() {
  uint8_t bytes[LOG_BLOCK_BYTES];
  const uint32_t address =
      static_cast<uint32_t>(metadata.pendingSlot) * LOG_BLOCK_BYTES;

  if (!openFlash()) return false;
  const bool readOk =
      logFlash.readBuffer(address, bytes, sizeof(bytes)) == sizeof(bytes);
  closeFlash();
  if (!readOk) return false;

  const bool completed =
      logBlockHasValidFrame(bytes) &&
      logReadU16(bytes, 2) == metadata.pendingHours &&
      (bytes[1] >> 4) == metadata.pendingSession;

  LogStoreMetadata next = metadata;
  next.nextSlot = static_cast<uint16_t>(
      (metadata.pendingSlot + 1U) % LOG_BLOCK_CAPACITY);
  if (next.blockCount < LOG_BLOCK_CAPACITY) next.blockCount++;
  if (completed) {
    next.runtimeHours = metadata.pendingHours;
    next.runtimeRemainderMs = metadata.pendingRemainderMs;
  }
  next.flags &= static_cast<uint8_t>(~LOG_META_WRITE_PENDING);
  return writeMetadata(next);
}

static bool recoverInterruptedOperation() {
  if (metadata.flags & LOG_META_ERASE_PENDING) {
    const uint16_t slot = metadata.nextSlot;
    if (!openFlash()) return false;
    const bool erased = logFlash.eraseSector(
        (static_cast<uint32_t>(slot) * LOG_BLOCK_BYTES) / LOG_SECTOR_BYTES);
    closeFlash();
    if (!erased) return false;

    LogStoreMetadata next = metadata;
    next.flags &= static_cast<uint8_t>(~LOG_META_ERASE_PENDING);
    if (!writeMetadata(next)) return false;
  }

  if (metadata.flags & LOG_META_WRITE_PENDING) {
    return advancePastPendingWrite();
  }
  return true;
}

static uint16_t rawDbp(float temperatureC) {
  if (!isfinite(temperatureC) || temperatureC < -40.0f ||
      temperatureC > 60.0f) {
    return 1023;
  }
  const long value = lroundf((temperatureC + 40.0f) * 10.0f);
  return static_cast<uint16_t>(value < 0 ? 0 : (value > 1000 ? 1000 : value));
}

static int8_t delta02(float valueC, float referenceC) {
  if (!isfinite(valueC) || !isfinite(referenceC) ||
      valueC <= -90.0f || referenceC <= -90.0f) {
    return INT8_MIN;
  }
  const long delta = lroundf((valueC - referenceC) * 5.0f);
  if (delta < -127 || delta > 127) return INT8_MIN;
  return static_cast<int8_t>(delta);
}

static uint8_t sampleErrorFlags(uint32_t epoch) {
  // 0x01=clock unavailable; 0x02=flash; 0x04=watchdog; 0x08=brownout.
  return static_cast<uint8_t>((epoch == 0 ? 0x01U : 0U) | bootErrorFlags);
}

static bool commitActiveBlock() {
  if (!activeSampleCount) return true;
  if (!metadataReady || !storageHealthy) return false;
  if (!recoverInterruptedOperation()) {
    storageHealthy = false;
    return false;
  }

  LogBlock1Hr block = activeBlock;
  block.bytes[0] = static_cast<uint8_t>(0xA0U | (activeBatteryLevel & 0x07U));
  block.bytes[1] = static_cast<uint8_t>(
      ((metadata.sessionId & 0x0FU) << 4) | (activeSummaryFlags & 0x0FU));
  const uint32_t elapsedMs =
      metadata.runtimeRemainderMs + (millis() - runtimeCheckpointMs);
  const uint16_t runtimeHours = static_cast<uint16_t>(
      metadata.runtimeHours + elapsedMs / 3600000UL);
  const uint32_t runtimeRemainderMs = elapsedMs % 3600000UL;
  logWriteU16(block.bytes, 2, runtimeHours);
  logWriteU32(block.bytes, 4, activeEpoch);

  const uint16_t slot = metadata.nextSlot;
  if ((slot % (LOG_SECTOR_BYTES / LOG_BLOCK_BYTES)) == 0) {
    LogStoreMetadata pendingErase = metadata;
    pendingErase.flags |= LOG_META_ERASE_PENDING;
    if (!writeMetadata(pendingErase)) {
      storageHealthy = false;
      return false;
    }

    if (!openFlash()) {
      storageHealthy = false;
      return false;
    }
    const bool erased = logFlash.eraseSector(
        (static_cast<uint32_t>(slot) * LOG_BLOCK_BYTES) / LOG_SECTOR_BYTES);
    closeFlash();
    if (!erased) {
      storageHealthy = false;
      return false;
    }

    LogStoreMetadata eraseComplete = metadata;
    eraseComplete.flags &= static_cast<uint8_t>(~LOG_META_ERASE_PENDING);
    if (!writeMetadata(eraseComplete)) {
      storageHealthy = false;
      return false;
    }
  }

  LogStoreMetadata pendingWrite = metadata;
  pendingWrite.flags |= LOG_META_WRITE_PENDING;
  pendingWrite.pendingSlot = slot;
  pendingWrite.pendingHours = runtimeHours;
  pendingWrite.pendingRemainderMs = runtimeRemainderMs;
  pendingWrite.pendingSession = metadata.sessionId;
  if (!writeMetadata(pendingWrite)) {
    storageHealthy = false;
    return false;
  }

  uint8_t verify[LOG_BLOCK_BYTES];
  const uint32_t address = static_cast<uint32_t>(slot) * LOG_BLOCK_BYTES;
  const uint8_t committedMagic = block.bytes[0];
  block.bytes[0] = 0xFFU;
  if (!openFlash()) {
    storageHealthy = false;
    return false;
  }
  const bool writeOk =
      logFlash.writeBuffer(address, block.bytes, sizeof(block.bytes)) ==
          sizeof(block.bytes) &&
      logFlash.writeBuffer(address, &committedMagic, 1) == 1 &&
      logFlash.readBuffer(address, verify, sizeof(verify)) == sizeof(verify) &&
      verify[0] == committedMagic &&
      memcmp(block.bytes + 1, verify + 1, sizeof(verify) - 1) == 0;
  closeFlash();
  if (!writeOk) {
    storageHealthy = false;
    return false;
  }

  if (!advancePastPendingWrite()) {
    storageHealthy = false;
    return false;
  }

  runtimeCheckpointMs = millis();
  activeSampleCount = 0;
  activeSummaryFlags = 0;
  bootErrorFlags = 0;
  previousDbpRaw = 0xFFFFU;
  frameDbpRaw = 0xFFFFU;
  frameDbpTemp = NAN;
  memset(activeBlock.bytes, 0xFF, sizeof(activeBlock.bytes));
  return true;
}

bool logStorageInit() {
  metadata = {};
  if (!InternalFS.begin()) {
    storageHealthy = false;
    return false;
  }

  LogStoreMetadata first = {};
  LogStoreMetadata second = {};
  bool firstExists = false;
  bool secondExists = false;
  const bool firstValid =
      readMetadataFile(LOG_META_PATHS[0], first, firstExists);
  const bool secondValid =
      readMetadataFile(LOG_META_PATHS[1], second, secondExists);
  const bool hadMetadata = firstValid || secondValid;

  if (firstValid && secondValid) {
    metadata = static_cast<int32_t>(first.generation - second.generation) > 0
                   ? first
                   : second;
  } else if (firstValid) {
    metadata = first;
  } else if (secondValid) {
    metadata = second;
  } else {
    if (firstExists || secondExists) {
      storageHealthy = false;
      return false;
    }
    metadata.magic = LOG_META_MAGIC;
    metadata.version = LOG_META_VERSION;
    metadata.sessionId = 0;
    if (!writeMetadata(metadata)) {
      storageHealthy = false;
      return false;
    }
  }

  if (hadMetadata) {
    const uint32_t resetReason = NRF_POWER->RESETREAS;
    const uint32_t hardResetMask =
        POWER_RESETREAS_RESETPIN_Msk | POWER_RESETREAS_OFF_Msk |
        POWER_RESETREAS_DIF_Msk;
    if (resetReason == 0 || (resetReason & hardResetMask) != 0) {
      LogStoreMetadata next = metadata;
      next.sessionId = static_cast<uint8_t>((metadata.sessionId + 1U) & 0x0FU);
      if (!writeMetadata(next)) {
        storageHealthy = false;
        return false;
      }
    }
    if (resetReason & POWER_RESETREAS_DOG_Msk) bootErrorFlags |= 0x04U;
  }

  metadataReady = true;
  runtimeCheckpointMs = millis();
  activeSampleCount = 0;
  activeSummaryFlags = 0;
  previousDbpRaw = 0xFFFFU;
  frameDbpRaw = 0xFFFFU;
  frameDbpTemp = NAN;
  memset(activeBlock.bytes, 0xFF, sizeof(activeBlock.bytes));
  storageHealthy = recoverInterruptedOperation();
  return storageHealthy;
}

bool logStorageAppend(const SensorPayload &sample, uint32_t sampleMs) {
  if (!metadataReady || !storageHealthy) return false;
  if (activeSampleCount == LOG_SAMPLES_PER_BLOCK && !commitActiveBlock())
    return false;

  const uint32_t epoch = getCurrentEpochSec();
  if (activeSampleCount == 0) {
    memset(activeBlock.bytes, 0xFF, sizeof(activeBlock.bytes));
    activeStartMs = sampleMs;
    activeEpoch = epoch ? epoch : 0xFFFFFFFFUL;
    activeSummaryFlags = sampleErrorFlags(epoch);
  } else {
    activeSummaryFlags |= sampleErrorFlags(epoch);
  }

  activeBatteryLevel = LOG_BATTERY_INDEX[
      sample.batteryLevel < 7 ? sample.batteryLevel : 0];
  const uint16_t currentDbp = rawDbp(sample.dbpTemp);
  const uint8_t frame = activeSampleCount / 4U;
  const uint8_t minute = activeSampleCount % 4U;
  const size_t wordOffset =
      LOG_BLOCK_HEADER_BYTES + static_cast<size_t>(frame) * 8U + minute * 2U;
  uint16_t word = 0xFFFFU;

  if (minute == 0) {
    word = logPackMinute0(currentDbp, 0); // Joyce confidence score not implemented
    frameDbpRaw = currentDbp;
    frameDbpTemp = sample.dbpTemp;
    previousDbpRaw = currentDbp;
  } else if (currentDbp != 1023U && frameDbpRaw != 1023U &&
             frameDbpRaw != 0xFFFFU && previousDbpRaw != 0xFFFFU &&
             previousDbpRaw != 1023U) {
    const int16_t delta = static_cast<int16_t>(currentDbp) - previousDbpRaw;
    if (minute == 1) {
      word = logPackDeltaWord(
          delta, delta02(sample.tmp102Temp, frameDbpTemp));
    } else if (minute == 2) {
      word = logPackDeltaWord(
          delta, delta02(sample.topTemp, frameDbpTemp));
    } else {
      word = logPackMinute3(frame, sampleErrorFlags(epoch), delta);
    }
    previousDbpRaw = currentDbp;
  } else {
    previousDbpRaw = currentDbp;
  }

  logWriteU16(activeBlock.bytes, wordOffset, word);
  activeSampleCount++;
  if (activeSampleCount == LOG_SAMPLES_PER_BLOCK) return commitActiveBlock();
  return true;
}

void logStorageOnTimeSync(uint32_t epochSec, uint32_t syncMs) {
  if (activeSampleCount && activeEpoch == 0xFFFFFFFFUL) {
    activeEpoch = epochSec - ((uint32_t)(syncMs - activeStartMs) / 1000UL);
    activeSummaryFlags &= static_cast<uint8_t>(~0x01U);
  }
}

bool logStorageFlushPartial() {
  return commitActiveBlock();
}

uint16_t logStorageBlockCount() {
  return metadataReady ? metadata.blockCount : 0;
}

bool logStorageBeginRead() {
  if (!metadataReady || !storageHealthy) return false;
  if (metadata.blockCount == 0) return true;
  if (flashReading) return true;
  flashReading = openFlash();
  return flashReading;
}

bool logStorageReadBlock(uint16_t ordinal, LogBlock1Hr &block) {
  if (!flashReading || ordinal >= metadata.blockCount) return false;
  const uint16_t oldest = static_cast<uint16_t>(
      (metadata.nextSlot + LOG_BLOCK_CAPACITY - metadata.blockCount) %
      LOG_BLOCK_CAPACITY);
  const uint16_t slot = static_cast<uint16_t>(
      (oldest + ordinal) % LOG_BLOCK_CAPACITY);
  return logFlash.readBuffer(static_cast<uint32_t>(slot) * LOG_BLOCK_BYTES,
                             block.bytes, sizeof(block.bytes)) ==
         sizeof(block.bytes);
}

void logStorageEndRead() {
  if (flashReading) {
    flashReading = false;
    closeFlash();
  }
}

bool logStorageIsHealthy() {
  return storageHealthy;
}

void shutdownOnboardFlash() {
  if (flashReading) logStorageEndRead();
  logTransport.begin();
  logTransport.runCommand(0xB9);
  logTransport.end();
  pinMode(PIN_QSPI_CS, OUTPUT);
  digitalWrite(PIN_QSPI_CS, HIGH);
}
