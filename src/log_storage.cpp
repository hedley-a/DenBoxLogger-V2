#include <Adafruit_SPIFlash.h>
#include <flash_devices.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <math.h>
#include <nrfx_qspi.h>
#include <stddef.h>
#include <string.h>

#include "config.h"
#include "log_format.h"

static constexpr uint32_t LOG_META_MAGIC = 0x324C4244UL;
static constexpr uint16_t LOG_META_VERSION = 1;
static constexpr uint32_t LOG_SYNC_MAGIC = 0x31414E53UL;
static constexpr uint16_t LOG_SYNC_VERSION = 1;
static constexpr uint64_t LOG_LFCLK_HZ = 32768ULL;
static constexpr uint32_t LOG_SECTOR_BYTES = 4096;
static constexpr uint32_t LOG_QSPI_DPM_ENTRY_DELAY_US = 50UL;
static constexpr uint8_t LOG_META_ERASE_PENDING = 0x01;
static constexpr uint8_t LOG_META_WRITE_PENDING = 0x02;
static constexpr uint8_t LOG_BATTERY_INDEX[7] = {7, 6, 3, 2, 1, 0, 0};
static constexpr const char *LOG_META_PATHS[] = {
    "/log_state_a.bin", "/log_state_b.bin"};
static constexpr const char *LOG_SYNC_PATHS[] = {
    "/sync_anchor_a.bin", "/sync_anchor_b.bin"};
static const SPIFlash_Device_t logFlashDevice = P25Q16H;

#ifdef DEBUG
static uint32_t startupQspiInitResult = 0xFFFFFFFFUL;
static uint32_t startupQspiWakeResult = 0xFFFFFFFFUL;
static uint32_t startupQspiSleepResult = 0xFFFFFFFFUL;
static uint8_t startupRecoveryFlags = 0;
static bool startupDiagnosticsPrinted = false;
#endif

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

struct __attribute__((packed)) LogSyncAnchor {
  uint32_t magic;
  uint16_t version;
  uint32_t generation;
  uint32_t epochSec;
  uint64_t monotonicTicks;
  uint16_t ringSlot;
  uint16_t blockCount;
  uint8_t activeSampleCount;
  uint8_t sessionId;
  uint16_t reserved;
  uint32_t crc;
};

static bool storageDebugSerial();

static void qspiSendWakeByte(uint8_t value) {
  for (uint8_t mask = 0x80U; mask != 0; mask >>= 1) {
    digitalWrite(PIN_QSPI_IO0, (value & mask) ? HIGH : LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_QSPI_SCK, HIGH);
    delayMicroseconds(2);
    digitalWrite(PIN_QSPI_SCK, LOW);
  }
}

static void qspiReleaseFromDeepPowerDown() {
  pinMode(PIN_QSPI_CS, OUTPUT);
  pinMode(PIN_QSPI_SCK, OUTPUT);
  pinMode(PIN_QSPI_IO0, OUTPUT);
  pinMode(PIN_QSPI_IO1, INPUT);
  pinMode(PIN_QSPI_IO2, OUTPUT);
  pinMode(PIN_QSPI_IO3, OUTPUT);
  digitalWrite(PIN_QSPI_CS, HIGH);
  digitalWrite(PIN_QSPI_SCK, LOW);
  digitalWrite(PIN_QSPI_IO0, HIGH);
  digitalWrite(PIN_QSPI_IO2, HIGH);
  digitalWrite(PIN_QSPI_IO3, HIGH);
  delayMicroseconds(2);

  digitalWrite(PIN_QSPI_CS, LOW);
  delayMicroseconds(2);
  qspiSendWakeByte(0xAB);
  qspiSendWakeByte(0);
  qspiSendWakeByte(0);
  qspiSendWakeByte(0);
  qspiSendWakeByte(0);
  digitalWrite(PIN_QSPI_CS, HIGH);
  digitalWrite(PIN_QSPI_IO0, HIGH);
  delayMicroseconds(logFlashDevice.start_up_time_us);
}

class LogQspiTransport final : public Adafruit_FlashTransport_QSPI {
public:
  void begin() override {
    qspiActive = false;
    qspiReleaseFromDeepPowerDown();

    const nrfx_qspi_config_t config = {
        .xip_offset = 0,
        .pins =
            {
                .sck_pin = static_cast<uint8_t>(g_ADigitalPinMap[PIN_QSPI_SCK]),
                .csn_pin = static_cast<uint8_t>(g_ADigitalPinMap[PIN_QSPI_CS]),
                .io0_pin = static_cast<uint8_t>(g_ADigitalPinMap[PIN_QSPI_IO0]),
                .io1_pin = static_cast<uint8_t>(g_ADigitalPinMap[PIN_QSPI_IO1]),
                .io2_pin = static_cast<uint8_t>(g_ADigitalPinMap[PIN_QSPI_IO2]),
                .io3_pin = static_cast<uint8_t>(g_ADigitalPinMap[PIN_QSPI_IO3]),
            },
        .prot_if =
            {
                .readoc = NRF_QSPI_READOC_READ4O,
                .writeoc = NRF_QSPI_WRITEOC_PP4O,
                .addrmode = NRF_QSPI_ADDRMODE_24BIT,
                .dpmconfig = false,
            },
        .phy_if =
            {
                .sck_delay = 10,
                .dpmen = false,
                .spi_mode = NRF_QSPI_MODE_0,
                .sck_freq = NRF_QSPI_FREQ_32MDIV16,
            },
        .irq_priority = 7,
    };

    const nrfx_err_t initResult = nrfx_qspi_init(&config, nullptr, nullptr);
#ifdef DEBUG
    if (startupQspiInitResult == 0xFFFFFFFFUL) {
      startupQspiInitResult = static_cast<uint32_t>(initResult);
    }
#endif
    if (initResult != NRFX_SUCCESS) {
      if (storageDebugSerial()) {
        Serial.printf("Log storage: QSPI init failed (%lu).\n",
                      static_cast<unsigned long>(initResult));
      }
      if (initResult == NRFX_ERROR_TIMEOUT) nrfx_qspi_uninit();
      return;
    }

    qspiActive = true;
    nrf_qspi_cinstr_conf_t wakeConfig = {
        .opcode = 0xAB,
        .length = NRF_QSPI_CINSTR_LEN_5B,
        .io2_level = true,
        .io3_level = true,
        .wipwait = false,
        .wren = false,
    };
    NRF_QSPI->CINSTRDAT0 = 0;
    const nrfx_err_t wakeResult =
        nrfx_qspi_cinstr_xfer(&wakeConfig, nullptr, nullptr);
#ifdef DEBUG
    if (startupQspiWakeResult == 0xFFFFFFFFUL) {
      startupQspiWakeResult = static_cast<uint32_t>(wakeResult);
    }
#endif
    if (wakeResult != NRFX_SUCCESS) {
      if (storageDebugSerial()) {
        Serial.printf("Log storage: QSPI DPM release failed (%lu).\n",
                      static_cast<unsigned long>(wakeResult));
      }
      nrfx_qspi_uninit();
      qspiActive = false;
      return;
    }
    delayMicroseconds(logFlashDevice.start_up_time_us);
  }

  void end() override {
    if (!qspiActive) return;
    const bool sleepSent = Adafruit_FlashTransport_QSPI::runCommand(0xB9);
#ifdef DEBUG
    if (startupQspiSleepResult == 0xFFFFFFFFUL) {
      startupQspiSleepResult = sleepSent ? NRFX_SUCCESS : NRFX_ERROR_INTERNAL;
    }
#endif
    if (storageDebugSerial() && !sleepSent) {
      Serial.println("Log storage: QSPI DPM entry command failed.");
    }
    if (sleepSent) delayMicroseconds(LOG_QSPI_DPM_ENTRY_DELAY_US);
    Adafruit_FlashTransport_QSPI::end();
    qspiActive = false;
  }

private:
  bool qspiActive = false;
};

static LogQspiTransport logTransport;
static Adafruit_SPIFlash logFlash(&logTransport, false);
static LogStoreMetadata metadata = {};
static LogBlock1Hr activeBlock;
static uint8_t activeSampleCount = 0;
static uint8_t activeSummaryFlags = 0;
static uint8_t activeBatteryLevel = 0;
static uint64_t activeStartTicks = 0;
static uint32_t activeEpoch = 0xFFFFFFFFUL;
static bool activePwaAnchor = false;
static bool nextBlockPwaAnchor = false;
static uint32_t runtimeCheckpointMs = 0;
static uint16_t previousDbpRaw = 0xFFFFU;
static uint16_t frameDbpRaw = 0xFFFFU;
static float frameDbpTemp = NAN;
static uint16_t frameStartElapsedSeconds = 0;
static float frameTopSum = 0.0f;
static uint8_t frameTopValidCount = 0;
static uint8_t bootErrorFlags = 0;
static bool metadataReady = false;
static bool storageHealthy = false;
static bool flashReading = false;
static uint8_t syncAnchorCount = 0;
static LogSyncAnchor latestSyncAnchor = {};

static bool storageDebugSerial() {
  return debugSerialAvailable();
}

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
  if (!file) {
    if (storageDebugSerial()) {
      Serial.printf("Log storage: metadata open failed (%s).\n", path);
    }
    return false;
  }

  const size_t written =
      file.write(reinterpret_cast<const uint8_t *>(&candidate),
                 sizeof(candidate));
  file.close();
  if (written != sizeof(candidate)) {
    if (storageDebugSerial()) {
      Serial.printf("Log storage: metadata short write (%s, %u/%u bytes).\n",
                    path, static_cast<unsigned>(written),
                    static_cast<unsigned>(sizeof(candidate)));
    }
    return false;
  }

  metadata = candidate;
  return true;
}

static bool syncAnchorValid(const LogSyncAnchor &candidate) {
  return candidate.magic == LOG_SYNC_MAGIC &&
         candidate.version == LOG_SYNC_VERSION &&
         candidate.ringSlot < LOG_BLOCK_CAPACITY &&
         candidate.blockCount <= LOG_BLOCK_CAPACITY &&
         candidate.activeSampleCount <= LOG_SAMPLES_PER_BLOCK &&
         candidate.crc ==
             crc32(reinterpret_cast<const uint8_t *>(&candidate),
                   offsetof(LogSyncAnchor, crc));
}

static bool readSyncAnchorFile(const char *path, LogSyncAnchor &out,
                              bool &exists) {
  Adafruit_LittleFS_Namespace::File file =
      InternalFS.open(path, Adafruit_LittleFS_Namespace::FILE_O_READ);
  exists = static_cast<bool>(file);
  if (!exists) return false;

  const int bytesRead =
      file.read(reinterpret_cast<uint8_t *>(&out), sizeof(out));
  file.close();
  return bytesRead == static_cast<int>(sizeof(out)) && syncAnchorValid(out);
}

static void loadSyncAnchors() {
  LogSyncAnchor first = {};
  LogSyncAnchor second = {};
  bool firstExists = false;
  bool secondExists = false;
  const bool firstValid =
      readSyncAnchorFile(LOG_SYNC_PATHS[0], first, firstExists);
  const bool secondValid =
      readSyncAnchorFile(LOG_SYNC_PATHS[1], second, secondExists);

  if (firstValid && secondValid) {
    if (static_cast<int32_t>(first.generation - second.generation) > 0) {
      latestSyncAnchor = first;
    } else {
      latestSyncAnchor = second;
    }
    syncAnchorCount = 2;
  } else if (firstValid || secondValid) {
    latestSyncAnchor = firstValid ? first : second;
    syncAnchorCount = 1;
  } else {
    latestSyncAnchor = {};
    syncAnchorCount = 0;
  }

  if ((firstExists || secondExists) && syncAnchorCount == 0 &&
      storageDebugSerial()) {
    Serial.println("Log storage: no valid LittleFS time-sync anchor found.");
  }
}

static bool writeSyncAnchor(LogSyncAnchor candidate) {
  candidate.magic = LOG_SYNC_MAGIC;
  candidate.version = LOG_SYNC_VERSION;
  candidate.generation =
      syncAnchorCount ? latestSyncAnchor.generation + 1U : 1U;
  candidate.crc =
      crc32(reinterpret_cast<const uint8_t *>(&candidate),
            offsetof(LogSyncAnchor, crc));

  const char *path = LOG_SYNC_PATHS[candidate.generation & 1U];
  InternalFS.remove(path);
  Adafruit_LittleFS_Namespace::File file =
      InternalFS.open(path, Adafruit_LittleFS_Namespace::FILE_O_WRITE);
  if (!file) {
    if (storageDebugSerial()) {
      Serial.printf("Log storage: time-sync anchor open failed (%s).\n",
                    path);
    }
    return false;
  }

  const size_t written =
      file.write(reinterpret_cast<const uint8_t *>(&candidate),
                 sizeof(candidate));
  file.close();
  if (written != sizeof(candidate)) {
    if (storageDebugSerial()) {
      Serial.printf("Log storage: time-sync anchor short write (%u/%u bytes).\n",
                    static_cast<unsigned>(written),
                    static_cast<unsigned>(sizeof(candidate)));
    }
    return false;
  }

  latestSyncAnchor = candidate;
  if (syncAnchorCount < 2) syncAnchorCount++;
  return true;
}

static bool openFlash() {
  const bool beginOk = logFlash.begin(&logFlashDevice, 1);
  const uint32_t flashSize = beginOk ? logFlash.size() : 0;
  if (beginOk && flashSize >= LOG_FLASH_BYTES) return true;
  if (storageDebugSerial()) {
    Serial.printf(
        "Log storage: QSPI open failed (begin=%u size=%lu expected=%lu).\n",
        static_cast<unsigned>(beginOk),
        static_cast<unsigned long>(flashSize),
        static_cast<unsigned long>(LOG_FLASH_BYTES));
  }
  logFlash.end();
  pinMode(PIN_QSPI_CS, OUTPUT);
  digitalWrite(PIN_QSPI_CS, HIGH);
  return false;
}

static void closeFlash() {
  logFlash.end();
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
  if (!readOk) {
    if (storageDebugSerial()) {
      Serial.println("Log storage: pending-write recovery read failed.");
    }
    return false;
  }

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
  const bool metadataWritten = writeMetadata(next);
  if (!metadataWritten && storageDebugSerial()) {
    Serial.println("Log storage: pending-write recovery metadata update failed.");
  }
  return metadataWritten;
}

static bool recoverInterruptedOperation() {
  if (storageDebugSerial()) {
    Serial.printf("Log storage: recovery flags=0x%02X.\n",
                  static_cast<unsigned>(metadata.flags));
  }
  if (metadata.flags & LOG_META_ERASE_PENDING) {
    const uint16_t slot = metadata.nextSlot;
    if (!openFlash()) return false;
    const bool erased = logFlash.eraseSector(
        (static_cast<uint32_t>(slot) * LOG_BLOCK_BYTES) / LOG_SECTOR_BYTES);
    closeFlash();
    if (!erased) {
      if (storageDebugSerial()) {
        Serial.println("Log storage: pending-sector erase recovery failed.");
      }
      return false;
    }

    LogStoreMetadata next = metadata;
    next.flags &= static_cast<uint8_t>(~LOG_META_ERASE_PENDING);
    if (!writeMetadata(next)) {
      if (storageDebugSerial()) {
        Serial.println("Log storage: erase recovery metadata update failed.");
      }
      return false;
    }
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

  alignas(4) LogBlock1Hr block = activeBlock;
  block.bytes[0] =
      static_cast<uint8_t>(LOG_V2_MAGIC | (activeBatteryLevel & 0x07U));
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
    const uint32_t sector =
        (static_cast<uint32_t>(slot) * LOG_BLOCK_BYTES) / LOG_SECTOR_BYTES;
    const bool erased = logFlash.eraseSector(sector);
    closeFlash();
    if (!erased) {
      if (storageDebugSerial()) {
        Serial.printf("Log storage: commit failed erasing sector %lu.\n",
                      static_cast<unsigned long>(sector));
      }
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

  alignas(4) uint8_t verify[LOG_BLOCK_BYTES];
  const uint32_t address = static_cast<uint32_t>(slot) * LOG_BLOCK_BYTES;
  const uint8_t committedMagic = block.bytes[0];
  block.bytes[0] = 0xFFU;
  if (!openFlash()) {
    storageHealthy = false;
    return false;
  }
  const uint32_t bodyBytes =
      logFlash.writeBuffer(address, block.bytes, sizeof(block.bytes));
  alignas(4) uint8_t stagedHeader[4] = {};
  const uint32_t stagedHeaderBytes =
      bodyBytes == sizeof(block.bytes)
          ? logFlash.readBuffer(address, stagedHeader, sizeof(stagedHeader))
          : 0;
  alignas(4) uint8_t commitHeader[4] = {
      committedMagic, block.bytes[1], block.bytes[2], block.bytes[3]};
  const uint32_t commitHeaderBytes =
      bodyBytes == sizeof(block.bytes)
          ? logFlash.writeBuffer(address, commitHeader, sizeof(commitHeader))
          : 0;
  const uint32_t verifyBytes =
      commitHeaderBytes == sizeof(commitHeader)
          ? logFlash.readBuffer(address, verify, sizeof(verify))
          : 0;
  const bool magicMatches =
      verifyBytes == sizeof(verify) && verify[0] == committedMagic;
  const bool payloadMatches =
      magicMatches &&
      memcmp(block.bytes + 1, verify + 1, sizeof(verify) - 1) == 0;
  const bool writeOk =
      bodyBytes == sizeof(block.bytes) &&
      commitHeaderBytes == sizeof(commitHeader) &&
      verifyBytes == sizeof(verify) && magicMatches && payloadMatches;
  uint16_t firstMismatch = sizeof(block.bytes);
  if (!payloadMatches && verifyBytes == sizeof(verify)) {
    for (uint16_t i = 1; i < sizeof(block.bytes); i++) {
      if (block.bytes[i] != verify[i]) {
        firstMismatch = i;
        break;
      }
    }
  }
  closeFlash();
  if (!writeOk) {
    if (storageDebugSerial()) {
      Serial.printf(
          "Log storage: commit write/verify failed (slot=%u body=%lu "
          "bodyRead=%lu header=%lu read=%lu magicMatch=%u payloadMatch=%u "
          "firstDiff=%u expected=%02X actual=%02X bodyHead=%02X-%02X-%02X-%02X).\n",
          static_cast<unsigned>(slot),
          static_cast<unsigned long>(bodyBytes),
          static_cast<unsigned long>(stagedHeaderBytes),
          static_cast<unsigned long>(commitHeaderBytes),
          static_cast<unsigned long>(verifyBytes),
          static_cast<unsigned>(magicMatches),
          static_cast<unsigned>(payloadMatches),
          static_cast<unsigned>(firstMismatch),
          firstMismatch < sizeof(block.bytes)
              ? static_cast<unsigned>(block.bytes[firstMismatch])
              : 0U,
          firstMismatch < sizeof(verify)
              ? static_cast<unsigned>(verify[firstMismatch])
              : 0U,
          static_cast<unsigned>(stagedHeaderBytes > 0 ? stagedHeader[0] : 0U),
          static_cast<unsigned>(stagedHeaderBytes > 1 ? stagedHeader[1] : 0U),
          static_cast<unsigned>(stagedHeaderBytes > 2 ? stagedHeader[2] : 0U),
          static_cast<unsigned>(stagedHeaderBytes > 3 ? stagedHeader[3] : 0U));
    }
    storageHealthy = false;
    return false;
  }

  if (!advancePastPendingWrite()) {
    if (storageDebugSerial()) {
      Serial.println("Log storage: commit failed advancing block metadata.");
    }
    storageHealthy = false;
    return false;
  }

  runtimeCheckpointMs = millis();
  activeSampleCount = 0;
  activeSummaryFlags = 0;
  activeStartTicks = 0;
  activePwaAnchor = false;
  bootErrorFlags = 0;
  previousDbpRaw = 0xFFFFU;
  frameDbpRaw = 0xFFFFU;
  frameDbpTemp = NAN;
  frameStartElapsedSeconds = 0;
  frameTopSum = 0.0f;
  frameTopValidCount = 0;
  memset(activeBlock.bytes, 0xFF, sizeof(activeBlock.bytes));
  return true;
}

bool logStorageInit() {
  metadata = {};
  if (!InternalFS.begin()) {
    if (storageDebugSerial()) {
      Serial.println("Log storage init failed: InternalFS.begin().");
    }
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
  loadSyncAnchors();
  const bool hadMetadata = firstValid || secondValid;
  if (storageDebugSerial()) {
    Serial.printf("Log storage metadata: A exists=%u valid=%u; B exists=%u valid=%u.\n",
                  static_cast<unsigned>(firstExists),
                  static_cast<unsigned>(firstValid),
                  static_cast<unsigned>(secondExists),
                  static_cast<unsigned>(secondValid));
  }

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
      if (storageDebugSerial()) {
        Serial.println("Log storage init failed: metadata exists but neither copy is valid.");
      }
      storageHealthy = false;
      return false;
    }
    metadata.magic = LOG_META_MAGIC;
    metadata.version = LOG_META_VERSION;
    metadata.sessionId = 0;
    if (!writeMetadata(metadata)) {
      if (storageDebugSerial()) {
        Serial.println("Log storage init failed: could not create initial metadata.");
      }
      storageHealthy = false;
      return false;
    }
  }

  if (hadMetadata) {
    const uint32_t resetReason = NRF_POWER->RESETREAS;
    LogStoreMetadata next = metadata;
    next.sessionId = static_cast<uint8_t>((metadata.sessionId + 1U) & 0x0FU);
    if (!writeMetadata(next)) {
      if (storageDebugSerial()) {
        Serial.println("Log storage init failed: could not persist new session.");
      }
      storageHealthy = false;
      return false;
    }
    if (resetReason & POWER_RESETREAS_DOG_Msk) bootErrorFlags |= 0x04U;
  }

  metadataReady = true;
  runtimeCheckpointMs = millis();
  activeSampleCount = 0;
  activeSummaryFlags = 0;
  activeStartTicks = 0;
  activePwaAnchor = false;
  nextBlockPwaAnchor = false;
  previousDbpRaw = 0xFFFFU;
  frameDbpRaw = 0xFFFFU;
  frameDbpTemp = NAN;
  memset(activeBlock.bytes, 0xFF, sizeof(activeBlock.bytes));
#ifdef DEBUG
  startupRecoveryFlags = metadata.flags;
#endif
  if (!openFlash()) {
    storageHealthy = false;
    if (storageDebugSerial()) {
      Serial.println("Log storage init failed: QSPI probe.");
    }
    return false;
  }
  closeFlash();
  if (!openFlash()) {
    storageHealthy = false;
    if (storageDebugSerial()) {
      Serial.println("Log storage init failed: QSPI DPM wake probe.");
    }
    return false;
  }
  closeFlash();

  storageHealthy = recoverInterruptedOperation();
  if (storageDebugSerial()) {
    Serial.printf("Log storage init %s: blocks=%u nextSlot=%u session=%u.\n",
                  storageHealthy ? "healthy" : "unhealthy",
                  static_cast<unsigned>(metadata.blockCount),
                  static_cast<unsigned>(metadata.nextSlot),
                  static_cast<unsigned>(metadata.sessionId));
  }
  return storageHealthy;
}

bool logStorageAppend(const SensorPayload &sample) {
  if (!metadataReady || !storageHealthy) return false;
  if (activeSampleCount == LOG_SAMPLES_PER_BLOCK && !commitActiveBlock())
    return false;

  const uint64_t sampleTicks = loggerMonotonicTicks();
  const uint32_t epoch = getCurrentEpochSec();
  if (activeSampleCount == 0) {
    memset(activeBlock.bytes, 0xFF, sizeof(activeBlock.bytes));
    activeStartTicks = sampleTicks;
    activeEpoch = epoch ? epoch : 0xFFFFFFFFUL;
    activeSummaryFlags = sampleErrorFlags(epoch);
    activePwaAnchor = nextBlockPwaAnchor;
    nextBlockPwaAnchor = false;
    frameStartElapsedSeconds = 0;
  } else {
    activeSummaryFlags |= sampleErrorFlags(epoch);
  }

  activeBatteryLevel = LOG_BATTERY_INDEX[
      sample.batteryLevel < 7 ? sample.batteryLevel : 0];
  const uint16_t currentDbp = rawDbp(sample.dbpTemp);
  const uint8_t frame = activeSampleCount / 4U;
  const uint8_t minute = activeSampleCount % 4U;
  const size_t frameOffset =
      LOG_BLOCK_HEADER_BYTES +
      static_cast<size_t>(frame) * LOG_V2_SUPERFRAME_BYTES;
  const size_t wordOffset = frameOffset + minute * 2U;
  uint16_t word = 0xFFFFU;

  if (minute == 0) {
    word = logPackMinute0(currentDbp, 0); // Joyce confidence score not implemented
    frameDbpRaw = currentDbp;
    frameDbpTemp = sample.dbpTemp;
    previousDbpRaw = currentDbp;
    frameTopSum = 0.0f;
    frameTopValidCount = 0;
  } else if (currentDbp != 1023U && frameDbpRaw != 1023U &&
             frameDbpRaw != 0xFFFFU && previousDbpRaw != 0xFFFFU &&
             previousDbpRaw != 1023U) {
    const int16_t delta = static_cast<int16_t>(currentDbp) - previousDbpRaw;
    if (minute == 1) {
      word = logPackDeltaWord(
          delta, delta02(sample.tmp102Temp, frameDbpTemp));
    } else if (minute == 2) {
      word = logPackDeltaWord(delta, INT8_MIN);
    } else {
      word = logPackMinute3(frame, sampleErrorFlags(epoch), delta);
    }
    previousDbpRaw = currentDbp;
  } else {
    previousDbpRaw = currentDbp;
  }

  if (isfinite(sample.topTemp) && sample.topTemp > -90.0f) {
    frameTopSum += sample.topTemp;
    frameTopValidCount++;
  }

  logWriteU16(activeBlock.bytes, wordOffset, word);
  if (sampleTicks < activeStartTicks) {
    storageHealthy = false;
    if (storageDebugSerial()) {
      Serial.println("Log storage: LF-clock moved backwards within a block.");
    }
    return false;
  }
  const uint64_t elapsedSeconds =
      (sampleTicks - activeStartTicks) / LOG_LFCLK_HZ;
  if (elapsedSeconds > LOG_V2_TIME_OFFSET_MASK) {
    storageHealthy = false;
    if (storageDebugSerial()) {
      Serial.println("Log storage: block exceeded the 12-bit elapsed-time range.");
    }
    return false;
  }
  if (minute == 0) {
    frameStartElapsedSeconds = static_cast<uint16_t>(elapsedSeconds);
  }

  const size_t topWordOffset = frameOffset + 4U;
  const uint16_t topWord = logReadU16(activeBlock.bytes, topWordOffset);
  if (minute < 2 || topWord != 0xFFFFU) {
    const int8_t averageDelta =
        frameTopValidCount == minute + 1U
            ? delta02(frameTopSum / frameTopValidCount, frameDbpTemp)
            : INT8_MIN;
    const uint8_t dbpWord =
        topWord == 0xFFFFU ? 0U : static_cast<uint8_t>(topWord);
    logWriteU16(
        activeBlock.bytes, topWordOffset,
        static_cast<uint16_t>(dbpWord) |
            (static_cast<uint16_t>(static_cast<uint8_t>(averageDelta)) << 8));
  }

  const uint16_t timeWord = logV2TimeWord(
      frameStartElapsedSeconds, minute + 1U,
      activePwaAnchor && frame == 0);
  if (timeWord == 0xFFFFU) {
    storageHealthy = false;
    return false;
  }
  logWriteU16(activeBlock.bytes, frameOffset + 8U, timeWord);
  activeSampleCount++;
  if (activeSampleCount == LOG_SAMPLES_PER_BLOCK) return commitActiveBlock();
  return true;
}

bool logStorageOnTimeSync(uint32_t epochSec, uint64_t syncTicks) {
  if (!metadataReady || !storageHealthy || epochSec == 0 ||
      epochSec == 0xFFFFFFFFUL) {
    return false;
  }

  uint64_t elapsedSeconds = 0;
  uint16_t firstFrameTime = 0xFFFFU;
  if (activeSampleCount) {
    if (syncTicks < activeStartTicks) return false;
    elapsedSeconds = (syncTicks - activeStartTicks) / LOG_LFCLK_HZ;
    if (elapsedSeconds > LOG_V2_TIME_OFFSET_MASK ||
        epochSec <= elapsedSeconds) {
      return false;
    }
    firstFrameTime =
        logReadU16(activeBlock.bytes, LOG_BLOCK_HEADER_BYTES + 8U);
    if (firstFrameTime == 0xFFFFU) return false;
  }

  LogSyncAnchor anchor = {};
  anchor.epochSec = epochSec;
  anchor.monotonicTicks = syncTicks;
  anchor.ringSlot = metadata.nextSlot;
  anchor.blockCount = metadata.blockCount;
  anchor.activeSampleCount = activeSampleCount;
  anchor.sessionId = metadata.sessionId;
  if (!writeSyncAnchor(anchor)) return false;

  if (activeSampleCount) {
    activeEpoch = epochSec - static_cast<uint32_t>(elapsedSeconds);
    activePwaAnchor = true;
    const size_t firstFrameTimeOffset = LOG_BLOCK_HEADER_BYTES + 8U;
    logWriteU16(activeBlock.bytes, firstFrameTimeOffset,
                logV2TimeWord(logV2ElapsedSeconds(firstFrameTime),
                              logV2SampleCount(firstFrameTime), true));
    if (!commitActiveBlock()) return false;
  } else {
    nextBlockPwaAnchor = true;
  }
  return true;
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

#ifdef DEBUG
bool logStorageClearHistory() {
  if (!metadataReady || !storageHealthy || flashReading) {
    if (storageDebugSerial()) {
      Serial.printf(
          "Log history reset rejected: metadata=%u healthy=%u reading=%u.\n",
          static_cast<unsigned>(metadataReady),
          static_cast<unsigned>(storageHealthy),
          static_cast<unsigned>(flashReading));
    }
    return false;
  }

  LogStoreMetadata cleared = metadata;
  cleared.nextSlot = 0;
  cleared.blockCount = 0;
  cleared.sessionId = static_cast<uint8_t>((metadata.sessionId + 1U) & 0x0FU);
  cleared.flags = 0;
  cleared.pendingSlot = 0;
  cleared.pendingHours = 0;
  cleared.pendingRemainderMs = 0;
  cleared.pendingSession = 0;
  if (!writeMetadata(cleared)) return false;

  activeSampleCount = 0;
  activeSummaryFlags = 0;
  activeStartTicks = 0;
  activeEpoch = 0xFFFFFFFFUL;
  activePwaAnchor = false;
  nextBlockPwaAnchor = false;
  previousDbpRaw = 0xFFFFU;
  frameDbpRaw = 0xFFFFU;
  frameDbpTemp = NAN;
  memset(activeBlock.bytes, 0xFF, sizeof(activeBlock.bytes));
  return true;
}

void logStoragePrintStartupDiagnostics() {
  if (!debugSerialAvailable() || startupDiagnosticsPrinted) return;
  startupDiagnosticsPrinted = true;
  Serial.printf(
      "Storage startup: healthy=%u metadata=%u blocks=%u next=%u session=%u "
      "recovery=0x%02X qspiInit=0x%08lX qspiWake=0x%08lX qspiSleep=0x%08lX\n",
      static_cast<unsigned>(storageHealthy),
      static_cast<unsigned>(metadataReady),
      static_cast<unsigned>(metadata.blockCount),
      static_cast<unsigned>(metadata.nextSlot),
      static_cast<unsigned>(metadata.sessionId),
      static_cast<unsigned>(startupRecoveryFlags),
      static_cast<unsigned long>(startupQspiInitResult),
      static_cast<unsigned long>(startupQspiWakeResult),
      static_cast<unsigned long>(startupQspiSleepResult));
}
#endif

void shutdownOnboardFlash() {
  if (flashReading) logStorageEndRead();
  pinMode(PIN_QSPI_CS, OUTPUT);
  digitalWrite(PIN_QSPI_CS, HIGH);
}
