// ble_manager.cpp
#include "config.h"
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>

// ============================================================================
// BLE GATT SERVICE & CHARACTERISTICS (BLEDfu intentionally omitted = hidden)
// ============================================================================
static BLEService loggerService = BLEService(0x1234);
static BLECharacteristic dataChar =
    BLECharacteristic(0x5678); // Read + Notify (SensorPayload)
static BLECharacteristic authChar =
    BLECharacteristic(0x5679); // Read (8B Nonce) + Write (8B Hash)
static BLECharacteristic controlChar =
    BLECharacteristic(0x567A); // Write + Notify (Opcodes)
static BLECharacteristic historyChar =
    BLECharacteristic(0x567B); // Write block requests + Notify block chunks

static char deviceName[20] = "Logger-0000";
static uint8_t currentNonce[AUTH_NONCE_LEN] = {0};
static bool historyTransferActive = false;
static bool historyRequestPending = false;
static bool historySendingBlock = false;
static bool historyAwaitingAck = false;
static bool historyAckPending = false;
static uint16_t historyBlockCount = 0;
static uint16_t historyBlockOrdinal = 0;
static uint16_t historyRequestedOrdinal = 0;
static uint8_t historyChunkIndex = 0;
static uint8_t historyNotifyRetries = 0;
static uint32_t historyLastActionMs = 0;
static LogBlock1Hr historyBlock;
static volatile bool downloadRequestLogPending = false;
static volatile uint8_t downloadRequestState = 0;
static volatile uint8_t downloadRequestMode = 0;
static volatile uint8_t downloadRequestLength = 0;
static uint32_t lastFieldBurstMs = 0;
static uint32_t fieldBurstStartMs = 0;
static bool hasFieldBurst = false;
static bool fieldBurstActive = false;

static const char *loggerStateName(LoggerState state) {
  switch (state) {
  case LoggerState::BOOT: return "BOOT";
  case LoggerState::LOG: return "LOG";
  case LoggerState::DUMP: return "DUMP";
  case LoggerState::READ: return "READ";
  case LoggerState::DWNLD: return "DWNLD";
  case LoggerState::SETUP: return "SETUP";
  case LoggerState::ERROR: return "ERROR";
  default: return "UNKNOWN";
  }
}

// ============================================================================
// LRU BOND TRACKER (6-SLOT IRK/BOND EVICTION MANAGER)
// ============================================================================
static constexpr const char *BOND_DIR = "/adafruit/bond_prph";
static constexpr const char *BOND_LRU_FILE = "/bond_lru.bin";
static constexpr uint8_t BOND_NAME_LEN = 24;

struct BondLruTable {
  uint8_t count;
  char names[MAX_ALLOWED_CLIENTS][BOND_NAME_LEN];
};

static BondLruTable lruTable = {0};

static void saveLruTable() {
  InternalFS.begin();
  InternalFS.remove(BOND_LRU_FILE);
  Adafruit_LittleFS_Namespace::File f =
      InternalFS.open(BOND_LRU_FILE, Adafruit_LittleFS_Namespace::FILE_O_WRITE);
  if (f) {
    f.write((uint8_t *)&lruTable, sizeof(lruTable));
    f.close();
  }
}

static void loadLruTable() {
  memset(&lruTable, 0, sizeof(lruTable));
  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File f =
      InternalFS.open(BOND_LRU_FILE, Adafruit_LittleFS_Namespace::FILE_O_READ);
  if (f) {
    f.read((uint8_t *)&lruTable, sizeof(lruTable));
    f.close();
  }
  if (lruTable.count > MAX_ALLOWED_CLIENTS)
    lruTable.count = 0;
}

// Reconciles the persisted LRU table against the bond files and appends any
// newly discovered bonds as most recently used.
static void syncAndTouchLatestBond() {
  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File dir = InternalFS.open(BOND_DIR);
  if (!dir || !dir.isDirectory())
    return;

  char diskFiles[MAX_ALLOWED_CLIENTS + 2][BOND_NAME_LEN];
  uint8_t diskCount = 0;

  Adafruit_LittleFS_Namespace::File entry = dir.openNextFile();
  while (entry && diskCount < (MAX_ALLOWED_CLIENTS + 2)) {
    if (!entry.isDirectory()) {
      strncpy(diskFiles[diskCount], entry.name(), BOND_NAME_LEN - 1);
      diskFiles[diskCount][BOND_NAME_LEN - 1] = '\0';
      diskCount++;
    }
    entry.close();
    entry = dir.openNextFile();
  }
  dir.close();

  // 1. Remove any entries from lruTable that no longer exist on disk
  uint8_t validCount = 0;
  for (uint8_t i = 0; i < lruTable.count; i++) {
    bool exists = false;
    for (uint8_t d = 0; d < diskCount; d++) {
      if (strcmp(lruTable.names[i], diskFiles[d]) == 0) {
        exists = true;
        break;
      }
    }
    if (exists && validCount < MAX_ALLOWED_CLIENTS) {
      if (validCount != i) {
        memcpy(lruTable.names[validCount], lruTable.names[i], BOND_NAME_LEN);
      }
      validCount++;
    }
  }
  lruTable.count = validCount;

  // 2. Append any newly created bond file on disk as the Most-Recently-Used
  // (MRU)
  for (uint8_t d = 0; d < diskCount; d++) {
    bool tracked = false;
    for (uint8_t i = 0; i < lruTable.count; i++) {
      if (strcmp(diskFiles[d], lruTable.names[i]) == 0) {
        tracked = true;
        break;
      }
    }
    if (!tracked && lruTable.count < MAX_ALLOWED_CLIENTS) {
      memcpy(lruTable.names[lruTable.count], diskFiles[d], BOND_NAME_LEN);
      lruTable.count++;
    }
  }
  saveLruTable();
}

static bool touchBondForConnection(uint16_t conn_handle) {
  BLEConnection *conn = Bluefruit.Connection(conn_handle);
  if (conn == nullptr || !conn->bonded()) return false;

  ble_gap_addr_t peer = conn->getPeerAddr();
  char bondName[BOND_NAME_LEN];
  snprintf(bondName, sizeof(bondName), "%02X%02X%02X%02X%02X%02X",
           peer.addr[0], peer.addr[1], peer.addr[2],
           peer.addr[3], peer.addr[4], peer.addr[5]);

  syncAndTouchLatestBond();
  for (uint8_t i = 0; i < lruTable.count; i++) {
    if (strcmp(lruTable.names[i], bondName) != 0) continue;
    if (i + 1 < lruTable.count) {
      char touchedName[BOND_NAME_LEN];
      memcpy(touchedName, lruTable.names[i], BOND_NAME_LEN);
      memmove(lruTable.names[i], lruTable.names[i + 1],
              (lruTable.count - i - 1) * BOND_NAME_LEN);
      memcpy(lruTable.names[lruTable.count - 1], touchedName, BOND_NAME_LEN);
      saveLruTable();
    }
    return true;
  }
  return false;
}

// Deletes the oldest bond file (index 0) from InternalFS to make room for Phone
// #7
static void evictOldestBondIfFull() {
  syncAndTouchLatestBond();
  if (lruTable.count < MAX_ALLOWED_CLIENTS)
    return;

  char path[48];
  snprintf(path, sizeof(path), "%s/%s", BOND_DIR, lruTable.names[0]);
  InternalFS.remove(path);

  if (sys.dumpEnabled) {
    Serial.printf("Bond table full (6/6) -> Evicted LRU bond: %s\n",
                  lruTable.names[0]);
  }

  for (uint8_t i = 1; i < lruTable.count; i++) {
    memcpy(lruTable.names[i - 1], lruTable.names[i], BOND_NAME_LEN);
  }
  lruTable.count--;
  saveLruTable();
}

// ============================================================================
// DEVICE IDENTITY & CRYPTO CHALLENGE HELPERS
// ============================================================================
static void loadDeviceName() {
  uint16_t shortId = (uint16_t)(NRF_FICR->DEVICEID[0] & 0xFFFF);
  snprintf(deviceName, sizeof(deviceName), "Logger-%04X", shortId);

  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File f =
      InternalFS.open("/name.txt", Adafruit_LittleFS_Namespace::FILE_O_READ);
  if (f) {
    size_t len = f.readBytes(deviceName, sizeof(deviceName) - 1);
    if (len > 0)
      deviceName[len] = '\0';
    f.close();
  }
}

// Generates 8 hardware-RNG bytes via SoftDevice and loads them into authChar
static void generateAndPublishNonce() {
  uint8_t bytesAvailable = 0;
  uint32_t waitStart = millis();

  while (bytesAvailable < AUTH_NONCE_LEN && (millis() - waitStart < 50)) {
    sd_rand_application_bytes_available_get(&bytesAvailable);
  }

  if (bytesAvailable >= AUTH_NONCE_LEN) {
    sd_rand_application_vector_get(currentNonce, AUTH_NONCE_LEN);
  } else {
    uint32_t t = micros() ^ NRF_FICR->DEVICEID[1];
    memcpy(currentNonce, &t, 4);
    t = millis() ^ NRF_FICR->DEVICEID[0];
    memcpy(currentNonce + 4, &t, 4);
  }

  authChar.write(currentNonce, AUTH_NONCE_LEN);
}

// ============================================================================
// STANDALONE SHA-256 (FIPS 180-4) FOR 8-BYTE CHALLENGE-RESPONSE
// ============================================================================
static void computeSha256(const uint8_t *data, size_t len,
                          uint8_t outHash[32]) {
  static constexpr uint32_t K[64] = {
      0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
      0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
      0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
      0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
      0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
      0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
      0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
      0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
      0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
      0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
      0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
  auto rotr = [](uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); };

  uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                   0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};

  uint8_t block[128] = {0};
  memcpy(block, data, len);
  block[len] = 0x80;
  size_t totalBytes = ((len + 8) / 64 + 1) * 64;
  uint64_t bitLen = (uint64_t)len * 8;
  for (int i = 0; i < 8; i++) {
    block[totalBytes - 1 - i] = (uint8_t)(bitLen >> (i * 8));
  }

  for (size_t offset = 0; offset < totalBytes; offset += 64) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++) {
      w[i] = ((uint32_t)block[offset + i * 4] << 24) |
             ((uint32_t)block[offset + i * 4 + 1] << 16) |
             ((uint32_t)block[offset + i * 4 + 2] << 8) |
             (uint32_t)block[offset + i * 4 + 3];
    }
    for (int i = 16; i < 64; i++) {
      uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5],
             g = h[6], hh = h[7];
    for (int i = 0; i < 64; i++) {
      uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      uint32_t ch = (e & f) ^ ((~e) & g);
      uint32_t temp1 = hh + S1 + ch + K[i] + w[i];
      uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      uint32_t temp2 = S0 + maj;
      hh = g;
      g = f;
      f = e;
      e = d + temp1;
      d = c;
      c = b;
      b = a;
      a = temp1 + temp2;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
    h[5] += f;
    h[6] += g;
    h[7] += hh;
  }

  for (int i = 0; i < 8; i++) {
    outHash[i * 4] = (uint8_t)(h[i] >> 24);
    outHash[i * 4 + 1] = (uint8_t)(h[i] >> 16);
    outHash[i * 4 + 2] = (uint8_t)(h[i] >> 8);
    outHash[i * 4 + 3] = (uint8_t)(h[i]);
  }
}

static bool verifyChallengeResponse(const uint8_t *clientResp, uint16_t len) {
  if (len != AUTH_RESP_LEN)
    return false;

  uint8_t msg[AUTH_NONCE_LEN + FLEET_SECRET_LEN];
  memcpy(msg, currentNonce, AUTH_NONCE_LEN);
  memcpy(msg + AUTH_NONCE_LEN, FLEET_SECRET, FLEET_SECRET_LEN);

  uint8_t fullHash[32];
  computeSha256(msg, sizeof(msg), fullHash);

  uint8_t diff = 0;
  for (uint8_t i = 0; i < AUTH_RESP_LEN; i++) {
    diff |= (fullHash[i] ^ clientResp[i]);
  }
  return (diff == 0);
}

// ============================================================================
// GATED NORDIC DFU TRIGGER (REBOOTS INTO 0xFE59 BOOTLOADER)
// ============================================================================
static void triggerDfuReset() {
  if (sys.dumpEnabled) {
    Serial.println(
        "DFU Command Received -> Setting GPREGRET=0xB1 & Resetting...");
    Serial.flush();
  }
  // Register 0 = GPREGRET (0xB1 tells Adafruit bootloader to enter BLE OTA DFU)
  // Register 1 = GPREGRET2 (untouched, preserves battery retention state)
  sd_power_gpregret_clr(0, 0xFF);
  sd_power_gpregret_set(0, 0xB1);
  delay(50);
  NVIC_SystemReset();
}

// ============================================================================
// SOFTDEVICE SECURITY, GAP & GATT CALLBACKS

// ============================================================================

/*
static bool pairing_passkey_cb(uint16_t conn_handle, uint8_t const passkey[6], bool match_request) {
  (void)match_request;

  // Reject unbonded pairing attempts immediately if magnet/jumper (D7 == LOW) is not active
  if (!sys.dumpEnabled) {
    Bluefruit.disconnect(conn_handle);
    return false;
  }

  // In Provisioning Mode (D7 == LOW), evict oldest bond if 6 slots are full
  evictOldestBondIfFull();

  if (sys.dumpEnabled) {
    Serial.printf("Provisioning Passkey for new phone: %.6s\n", passkey);
  }
  return true;
}

static void pairing_complete_cb(uint16_t conn_handle, uint8_t auth_status) {
  if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS) {
    syncAndTouchLatestBond();
    if (!sys.dumpEnabled) {
      // Field Mode (D7 == HIGH): Pre-bonded phone matched IRK ->
      // auto-authenticate!
      ble.authenticated = true;
      updateBlePayloadAndNotify(payload);
    }
  } else {
    Bluefruit.disconnect(conn_handle);
  }
}

static void connect_callback(uint16_t conn_handle) {
  ble.connected = true;
  ble.authenticated = false;
  ble.oneMinWarnSent = false;
  ble.connHandle = conn_handle;
  ble.connectMs = millis();
  ble.timeoutMs = LOG_TIMEOUT_MS;
  BLEConnection *conn = Bluefruit.Connection(conn_handle);
  sd_ble_gap_rssi_start(conn_handle, 2, 0);
  // Trigger link encryption/pairing immediately (IRK resolves Phones #1..#6
  // automatically)
  if (conn != nullptr) {
    conn->requestPairing();
  }
  generateAndPublishNonce();
  if (loopTaskHandle != NULL)
    xTaskNotifyGive(loopTaskHandle);
}
    */
static void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  (void)conn_handle;
  (void)reason;
  ble.connected = false;
  ble.authenticated = false;
  ble.connHandle = BLE_CONN_HANDLE_INVALID;
  memset(currentNonce, 0, AUTH_NONCE_LEN);
  if (loopTaskHandle != NULL)
    xTaskNotifyGive(loopTaskHandle);
}
/*
// Blocks GATT reads of sensor data until authenticated
static void data_read_authorize_cb(uint16_t conn_hdl, BLECharacteristic *chr,
                                   ble_gatts_evt_read_t *req) {
  (void)chr;
  (void)req;
  ble_gatts_rw_authorize_reply_params_t reply = {
      .type = BLE_GATTS_AUTHORIZE_TYPE_READ};
  reply.params.read.gatt_status =
      ble.authenticated ? BLE_GATT_STATUS_SUCCESS
                        : BLE_GATT_STATUS_ATTERR_READ_NOT_PERMITTED;
  sd_ble_gatts_rw_authorize_reply(conn_hdl, &reply);
}
*/
// Verifies 8-byte SHA-256 response written by client during Provisioning Mode
static void auth_write_cb(uint16_t conn_hdl, BLECharacteristic *chr,
                          uint8_t *data, uint16_t len) {
  (void)chr;
  if (verifyChallengeResponse(data, len)) {
    ble.authenticated = true;
    if (!ble.bondTouched) {
      ble.bondTouched = touchBondForConnection(conn_hdl);
    }
    updateBlePayloadAndNotify(payload);
    generateAndPublishNonce();
    if (sys.dumpEnabled)
      Serial.println("BLE Challenge-Response Authenticated.");
  } else {
    if (sys.dumpEnabled)
      Serial.println("BLE Auth Failed -> Disconnecting.");
    Bluefruit.disconnect(conn_hdl);
  }
}

static void history_write_cb(uint16_t conn_hdl, BLECharacteristic *chr,
                             uint8_t *data, uint16_t len) {
  (void)conn_hdl;
  (void)chr;
  if (!ble.authenticated || sys.state != LoggerState::DWNLD || len != 3 ||
      data[0] != HISTORY_CMD_READ_BLOCK || !historyTransferActive ||
      historyAwaitingAck || historySendingBlock || historyRequestPending) {
    return;
  }

  const uint16_t ordinal =
      static_cast<uint16_t>(data[1]) |
      (static_cast<uint16_t>(data[2]) << 8);
  if (ordinal != historyBlockOrdinal || ordinal >= historyBlockCount) return;

  historyRequestedOrdinal = ordinal;
  historyRequestPending = true;
  historyLastActionMs = millis();
}

void printPendingBleDebugLog() {
  if ((!sys.dumpEnabled && !sys.serialDebugEnabled) || !Serial ||
      !downloadRequestLogPending) {
    return;
  }

  const LoggerState requestState =
      static_cast<LoggerState>(downloadRequestState);
  const uint8_t requestMode = downloadRequestMode;
  const uint8_t requestLength = downloadRequestLength;
  downloadRequestLogPending = false;

  Serial.printf(
                "BLE download request received: state=%s, connected=%u "
                "authenticated=%u mode=%u len=%u\n",
                loggerStateName(requestState),
                static_cast<unsigned>(ble.connected),
                static_cast<unsigned>(ble.authenticated),
                static_cast<unsigned>(requestMode),
                static_cast<unsigned>(requestLength));
  if (requestState != LoggerState::READ) {
    Serial.println("BLE download request ignored: logger must be in READ state.");
  } else {
    Serial.println("BLE download request accepted; waiting for READ loop.");
  }
}

// Handles authenticated control commands from the mobile app
static void control_write_cb(uint16_t conn_hdl, BLECharacteristic *chr,
                             uint8_t *data, uint16_t len) {
  (void)chr;
  if (!ble.authenticated || len < 1) {
    if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
      Serial.printf("BLE control write ignored: authenticated=%u len=%u\n",
                    static_cast<unsigned>(ble.authenticated),
                    static_cast<unsigned>(len));
    }
    return;
  }
  switch (data[0]) {
  case CTRL_CMD_EXTEND_5MIN:
    ble.timeoutMs += 300000UL;
    ble.oneMinWarnSent = false;
    if (sys.dumpEnabled)
      Serial.println("BLE Session extended by +5 minutes.");
    break;
  case CTRL_CMD_DISCONNECT:
    Bluefruit.disconnect(conn_hdl);
    break;
  case CTRL_CMD_SYNC_TIME:
    if (len >= 5) {
      uint32_t syncedEpoch;
      memcpy(&syncedEpoch, &data[1], sizeof(uint32_t));
      baseEpochSec = syncedEpoch;
      baseSyncMs = millis();
      logStorageOnTimeSync(syncedEpoch, baseSyncMs);
      lastDayIndex = baseEpochSec / 86400UL;
      if (sys.dumpEnabled) {
        Serial.print("Wall-clock synced to epoch: ");
        Serial.println(baseEpochSec);
      }
    }
    break;
  case CTRL_CMD_DWNLD_ACK:
    if (len >= 3 && sys.state == LoggerState::DWNLD &&
        historyTransferActive && historyAwaitingAck) {
      const uint16_t ordinal =
          static_cast<uint16_t>(data[1]) |
          (static_cast<uint16_t>(data[2]) << 8);
      if (ordinal == historyBlockOrdinal) {
        historyAckPending = true;
        historyAwaitingAck = false;
        historyBlockOrdinal++;
        historyLastActionMs = millis();
      }
    }
    break;
  case CTRL_CMD_START_DWNLD:
    if (sys.dumpEnabled || sys.serialDebugEnabled) {
      downloadRequestState = static_cast<uint8_t>(sys.state);
      downloadRequestMode = (len >= 2) ? data[1] : 0xFF;
      downloadRequestLength = static_cast<uint8_t>(len);
      downloadRequestLogPending = true;
    }
    if (sys.state == LoggerState::READ) {
      sys.downloadMode = (len >= 2) ? data[1] : 0;
      sys.reqDownload = true;
      if (loopTaskHandle != NULL)
        xTaskNotifyGive(loopTaskHandle);
    }
    break;
  case CTRL_CMD_START_SETUP:
    if (sys.state == LoggerState::READ) {
      sys.reqSetup = true;
      if (loopTaskHandle != NULL)
        xTaskNotifyGive(loopTaskHandle);
    }
    break;
  case CTRL_CMD_ENTER_DFU:
    triggerDfuReset();
    break;
  default:
    break;
  }
}
// ============================================================================
// FIXED SECURITY & CONNECTION CALLBACKS (NO SMP COLLISION)
// ============================================================================
static bool pairing_passkey_cb(uint16_t conn_handle, uint8_t const passkey[6], bool match_request) {
  (void)match_request;

  // Reject unbonded pairing attempts immediately if magnet/jumper (D7 == LOW) is not active
  if (!sys.dumpEnabled) {
    Bluefruit.disconnect(conn_handle);
    return false;
  }

  // In Provisioning Mode (D7 == LOW), evict oldest bond if 6 slots are full
  evictOldestBondIfFull();

  if (sys.dumpEnabled) {
    Serial.printf("Provisioning Passkey for new phone: %.6s\n", passkey);
  }
  return true;
}

static void pairing_complete_cb(uint16_t conn_handle, uint8_t auth_status) {
  if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS) {
    ble.bondTouched = touchBondForConnection(conn_handle);
    if (!sys.dumpEnabled) {
      ble.authenticated = true;
      updateBlePayloadAndNotify(payload);
    }
  } else {
    Bluefruit.disconnect(conn_handle);
  }
}

static void connect_callback(uint16_t conn_handle) {
  ble.connected      = true;
  ble.authenticated  = false;
  ble.bondTouched    = false;
  ble.oneMinWarnSent = false;
  ble.connHandle     = conn_handle;
  ble.connectMs      = millis();
  ble.timeoutMs      = LOG_TIMEOUT_MS;

  sd_ble_gap_rssi_start(conn_handle, 2, 0);

  // DO NOT call conn->requestPairing() here!
  // Let the bonded phone initiate LL_ENC_REQ when reading dataChar (SECMODE_ENC_WITH_MITM)
  // to avoid SMP collision.

  generateAndPublishNonce();
  if (loopTaskHandle != NULL) xTaskNotifyGive(loopTaskHandle);
}

// 2. In data_read_authorize_cb() inside src/ble_manager.cpp:
static void data_read_authorize_cb(uint16_t conn_hdl, BLECharacteristic* chr, ble_gatts_evt_read_t* req) {
  (void)chr;
  (void)req;

  BLEConnection* conn = Bluefruit.Connection(conn_hdl);
  if (!sys.dumpEnabled && conn != nullptr && conn->secured()) {
    ble.authenticated = true;
    if (!ble.bondTouched) {
      ble.bondTouched = touchBondForConnection(conn_hdl);
    }
  }

  ble_gatts_rw_authorize_reply_params_t reply = { .type = BLE_GATTS_AUTHORIZE_TYPE_READ };
  reply.params.read.gatt_status = ble.authenticated
                                    ? BLE_GATT_STATUS_SUCCESS
                                    : BLE_GATT_STATUS_ATTERR_READ_NOT_PERMITTED;
  sd_ble_gatts_rw_authorize_reply(conn_hdl, &reply);
}




// ============================================================================
// PUBLIC BLE API
// ============================================================================
void setupBLE() {
  if (sys.dumpEnabled) {
    Serial.println("BLE 1: config...");
    Serial.flush();
  }
  Bluefruit.autoConnLed(false);
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.configAttrTableSize(1024);
  if (sys.dumpEnabled) {
    Serial.println("BLE 2: begin...");
    Serial.flush();
  }
  Bluefruit.begin();
  loadLruTable(); // Load 6-slot LRU bond list from InternalFS (do NOT clear
                  // bonds!)
  Bluefruit.setTxPower(0);
  loadDeviceName();
  Bluefruit.setName(deviceName);
  // Configure LE Secure Connections + MITM Protection
  Bluefruit.Security.setIOCaps(true, false, false); // DisplayOnly
  Bluefruit.Security.setMITM(true);
#ifdef BLE_PAIRING_PIN
  Bluefruit.Security.setPIN(BLE_PAIRING_PIN);
#endif
  Bluefruit.Security.setPairPasskeyCallback(pairing_passkey_cb);
  Bluefruit.Security.setPairCompleteCallback(pairing_complete_cb);
  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);
  if (sys.dumpEnabled) {
    Serial.println("BLE 3: service...");
    Serial.flush();
  }
  loggerService.begin();
  if (sys.dumpEnabled) {
    Serial.println("BLE 4: dataChar...");
    Serial.flush();
  }
  dataChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  dataChar.setPermission(SECMODE_ENC_WITH_MITM, SECMODE_NO_ACCESS);
  dataChar.setFixedLen(sizeof(SensorPayload));
  dataChar.setReadAuthorizeCallback(data_read_authorize_cb);
  dataChar.begin();
  if (sys.dumpEnabled) {
    Serial.println("BLE 5: authChar & controlChar...");
    Serial.flush();
  }
  authChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_READ);
  authChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  authChar.setFixedLen(AUTH_NONCE_LEN);
  authChar.setWriteCallback(auth_write_cb);
  authChar.begin();
  generateAndPublishNonce();
  controlChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_NOTIFY);
  controlChar.setPermission(SECMODE_ENC_WITH_MITM, SECMODE_ENC_WITH_MITM);
  controlChar.setMaxLen(64);
  controlChar.setWriteCallback(control_write_cb);
  controlChar.begin();
  historyChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_NOTIFY);
  historyChar.setPermission(SECMODE_ENC_WITH_MITM, SECMODE_ENC_WITH_MITM);
  historyChar.setMaxLen(3 + HISTORY_CHUNK_DATA_BYTES);
  historyChar.setWriteCallback(history_write_cb);
  historyChar.begin();
  // Configure primary advertising packet
  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(loggerService);
  Bluefruit.Advertising.addName();
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.setFastTimeout(0);
  ble.initialized = true;
}
void updateBlePayloadAndNotify(SensorPayload &p) {
  if (ble.connected) {
    int8_t liveRssi = 0;
    uint8_t chIndex = 0;
    if (sd_ble_gap_rssi_get(ble.connHandle, &liveRssi, &chIndex) ==
        NRF_SUCCESS) {
      p.rssi = liveRssi;
    }
  } else {
    p.rssi = 0;
  }
  p.uptimeSec = millis() / 1000UL;
  p.verMajor = FW_VER_MAJOR;
  p.verMinor = FW_VER_MINOR;
  p.verPatch = FW_VER_PATCH;
  p.packetSeq++;
  dataChar.write(&p, sizeof(p));
  if (ble.connected && ble.authenticated) {
    if (dataChar.notifyEnabled(ble.connHandle)) {
      if (!dataChar.notify(&p, sizeof(p))) {
        p.errorFlags |= (1 << 3);
        if (p.txDropCount < 0xFFFF)
          p.txDropCount++;
      }
    }
  }
}
void notifyBleCommandDone() {
  uint8_t doneByte = CTRL_STATUS_CMD_DONE;
  if (ble.connected && controlChar.notifyEnabled(ble.connHandle)) {
    controlChar.notify(&doneByte, sizeof(doneByte));
  }
}

static void finishHistoryTransfer(bool failed, uint8_t errorCode = 0) {
  logStorageEndRead();
  historyTransferActive = false;
  historyRequestPending = false;
  historySendingBlock = false;
  historyAwaitingAck = false;
  historyAckPending = false;
  ble.connectMs = millis();
  ble.oneMinWarnSent = false;
  if (failed) {
    if (sys.dumpEnabled || sys.serialDebugEnabled) {
      Serial.printf("BLE history transfer failed: error=%u\n",
                    static_cast<unsigned>(errorCode));
    }
    const uint8_t status[2] = {CTRL_STATUS_DWNLD_ERROR, errorCode};
    if (ble.connected && controlChar.notifyEnabled(ble.connHandle)) {
      controlChar.notify(status, sizeof(status));
    }
    sys.transferFailed = true;
  } else if (sys.dumpEnabled || sys.serialDebugEnabled) {
    Serial.println("BLE history transfer completed.");
  }
  sys.transferDone = true;
}

void beginBleLogDownload() {
  sys.transferDone = false;
  sys.transferFailed = false;
  historyTransferActive = false;
  historyRequestPending = false;
  historySendingBlock = false;
  historyAwaitingAck = false;
  historyAckPending = false;

  if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
    Serial.printf("BLE download preparing: connected=%u authenticated=%u mode=%u\n",
                  static_cast<unsigned>(ble.connected),
                  static_cast<unsigned>(ble.authenticated),
                  static_cast<unsigned>(sys.downloadMode));
  }
  if (!ble.connected || !ble.authenticated) {
    if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
      Serial.printf(
                    "BLE download rejected: session not ready "
                    "(connected=%u authenticated=%u).\n",
                    static_cast<unsigned>(ble.connected),
                    static_cast<unsigned>(ble.authenticated));
    }
    finishHistoryTransfer(true, HISTORY_ERR_AUTH);
    return;
  }
  if (sys.downloadMode != 0) {
    if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
      Serial.printf("BLE download rejected: unsupported mode=%u.\n",
                    static_cast<unsigned>(sys.downloadMode));
    }
    finishHistoryTransfer(true, HISTORY_ERR_MODE);
    return;
  }
  const bool flushOk = logStorageFlushPartial();
  const bool storageHealthy = logStorageIsHealthy();
  if (!flushOk || !storageHealthy) {
    if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
      Serial.printf("BLE download failed: flush=%u storageHealthy=%u\n",
                    static_cast<unsigned>(flushOk),
                    static_cast<unsigned>(storageHealthy));
    }
    finishHistoryTransfer(true, HISTORY_ERR_STORAGE);
    return;
  }

  historyBlockCount = logStorageBlockCount();
  if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
    Serial.printf("BLE download: %u stored blocks; opening storage read.\n",
                  static_cast<unsigned>(historyBlockCount));
  }
  if (!logStorageBeginRead()) {
    if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
      Serial.println("BLE download failed: could not open storage read.");
    }
    finishHistoryTransfer(true, HISTORY_ERR_STORAGE);
    return;
  }

  const uint8_t status[3] = {
      CTRL_STATUS_DWNLD_COUNT,
      static_cast<uint8_t>(historyBlockCount),
      static_cast<uint8_t>(historyBlockCount >> 8)};
  const bool controlNotifyEnabled = controlChar.notifyEnabled(ble.connHandle);
  const bool blockCountSent =
      controlNotifyEnabled && controlChar.notify(status, sizeof(status));
  if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
    Serial.printf("BLE download: block-count notification enabled=%u sent=%u\n",
                  static_cast<unsigned>(controlNotifyEnabled),
                  static_cast<unsigned>(blockCountSent));
  }
  if (!blockCountSent) {
    finishHistoryTransfer(true, HISTORY_ERR_NOTIFY);
    return;
  }

  if (historyBlockCount == 0) {
    finishHistoryTransfer(false);
    return;
  }

  historyBlockOrdinal = 0;
  historyChunkIndex = 0;
  historyNotifyRetries = 0;
  historyLastActionMs = millis();
  historyTransferActive = true;
}

void processBleLogDownload() {
  if (!historyTransferActive) return;
  if (!ble.connected || !ble.authenticated) {
    if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
      Serial.printf(
          "BLE history transfer stopped: connection/authentication lost "
          "(connected=%u authenticated=%u block=%u).\n",
          static_cast<unsigned>(ble.connected),
          static_cast<unsigned>(ble.authenticated),
          static_cast<unsigned>(historyBlockOrdinal));
    }
    finishHistoryTransfer(true, HISTORY_ERR_NOTIFY);
    return;
  }
  if ((uint32_t)(millis() - historyLastActionMs) > 20000UL) {
    if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
      Serial.printf(
          "BLE history transfer timed out: waiting for request/ACK "
          "(block=%u chunk=%u).\n",
          static_cast<unsigned>(historyBlockOrdinal),
          static_cast<unsigned>(historyChunkIndex));
    }
    finishHistoryTransfer(true, HISTORY_ERR_NOTIFY);
    return;
  }

  if (historyAckPending) {
    historyAckPending = false;
    if (historyBlockOrdinal >= historyBlockCount) {
      finishHistoryTransfer(false);
      return;
    }
    historyLastActionMs = millis();
  }

  if (historyRequestPending) {
    historyRequestPending = false;
    const bool ordinalMatches = historyRequestedOrdinal == historyBlockOrdinal;
    const bool readOk = ordinalMatches &&
                        logStorageReadBlock(historyBlockOrdinal, historyBlock);
    if (!readOk) {
      if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
        Serial.printf(
            "BLE history block read failed: requested=%u expected=%u "
            "ordinalMatch=%u.\n",
            static_cast<unsigned>(historyRequestedOrdinal),
            static_cast<unsigned>(historyBlockOrdinal),
            static_cast<unsigned>(ordinalMatches));
      }
      finishHistoryTransfer(true, HISTORY_ERR_READ);
      return;
    }
    historyChunkIndex = 0;
    historyNotifyRetries = 0;
    historySendingBlock = true;
  }

  if (!historySendingBlock ||
      (uint32_t)(millis() - historyLastActionMs) < 10UL) {
    return;
  }

  uint8_t chunk[3 + HISTORY_CHUNK_DATA_BYTES];
  chunk[0] = static_cast<uint8_t>(historyBlockOrdinal);
  chunk[1] = static_cast<uint8_t>(historyBlockOrdinal >> 8);
  chunk[2] = historyChunkIndex;
  memcpy(chunk + 3,
         historyBlock.bytes +
             static_cast<size_t>(historyChunkIndex) * HISTORY_CHUNK_DATA_BYTES,
         HISTORY_CHUNK_DATA_BYTES);

  if (!historyChar.notifyEnabled(ble.connHandle) ||
      !historyChar.notify(chunk, sizeof(chunk))) {
    if (++historyNotifyRetries >= 8) {
      if ((sys.dumpEnabled || sys.serialDebugEnabled) && Serial) {
        Serial.printf(
            "BLE history notify failed after retries: block=%u chunk=%u.\n",
            static_cast<unsigned>(historyBlockOrdinal),
            static_cast<unsigned>(historyChunkIndex));
      }
      finishHistoryTransfer(true, HISTORY_ERR_NOTIFY);
    }
    return;
  }

  historyNotifyRetries = 0;
  historyLastActionMs = millis();
  historyChunkIndex++;
  if (historyChunkIndex >= HISTORY_CHUNK_COUNT) {
    historySendingBlock = false;
    historyAwaitingAck = true;
  }
}

void cancelBleLogDownload() {
  if (historyTransferActive || historyAwaitingAck || historySendingBlock) {
    logStorageEndRead();
  }
  historyTransferActive = false;
  historyRequestPending = false;
  historySendingBlock = false;
  historyAwaitingAck = false;
  historyAckPending = false;
}

// ============================================================================
// FIXED TWO-MODE ADVERTISING MANAGER (ZERO DRIFT & TRUE ~3uA SLEEP)
// ============================================================================
void manageBleAdvertisingAndSession() {
  static bool wasProvisioningMode = false;

  // --------------------------------------------------------------------------
  // BRANCH A: DISCONNECTED
  // --------------------------------------------------------------------------
  if (!ble.connected) {
#ifdef DEBUG
    setLed(BLUE_LED);
#endif
    if (sys.dumpEnabled != wasProvisioningMode) {
      if (Bluefruit.Advertising.isRunning()) Bluefruit.Advertising.stop();
      fieldBurstActive = false;
      wasProvisioningMode = sys.dumpEnabled;
      if (!sys.dumpEnabled) {
        lastFieldBurstMs = millis() - FIELD_ADV_PERIOD_MS;
        hasFieldBurst = true;
      }
    }

    if (sys.dumpEnabled) {
      fieldBurstActive = false;
      if (!Bluefruit.Advertising.isRunning()) {
        Bluefruit.Advertising.setInterval(ADV_INT_PROVISIONING, ADV_INT_PROVISIONING);
        Bluefruit.Advertising.setFastTimeout(0);
        ble.lastAdvOk = Bluefruit.Advertising.start(0);
      }
      return;
    }

    const uint32_t nowMs = millis();
    if (Bluefruit.Advertising.isRunning()) {
      if (fieldBurstActive &&
          (uint32_t)(nowMs - fieldBurstStartMs) >=
              FIELD_ADV_TIMEOUT_SEC * 1000UL) {
        if (Bluefruit.Advertising.stop()) {
          fieldBurstActive = false;
        } else {
          fieldBurstStartMs = nowMs;
        }
      }
      return;
    }
    fieldBurstActive = false;

    if (ble.skipCycles > 0) {
      ble.skipCycles--;
      return;
    }

    if (!hasFieldBurst ||
        (uint32_t)(nowMs - lastFieldBurstMs) >= FIELD_ADV_PERIOD_MS) {
      Bluefruit.Advertising.setInterval(ADV_INT_FIELD_BURST, ADV_INT_FIELD_BURST);
      Bluefruit.Advertising.setFastTimeout(FIELD_ADV_TIMEOUT_SEC);
      ble.lastAdvOk = Bluefruit.Advertising.start(FIELD_ADV_TIMEOUT_SEC);
      lastFieldBurstMs = nowMs;
      hasFieldBurst = true;
      fieldBurstStartMs = nowMs;
      fieldBurstActive = ble.lastAdvOk;
    }
    return;
  }

  setLed(ALL_OFF);

  // --------------------------------------------------------------------------
  // BRANCH B: CONNECTED -> Auto-auth check (Field Mode) & Session Timeouts
  // --------------------------------------------------------------------------
  if (!sys.dumpEnabled && !ble.authenticated) {
    BLEConnection* conn = Bluefruit.Connection(ble.connHandle);
    if (conn != nullptr && conn->secured()) {
      if (!ble.bondTouched) {
        ble.bondTouched = touchBondForConnection(ble.connHandle);
      }
      ble.authenticated = true;
      updateBlePayloadAndNotify(payload);
    }
  }

  if (sys.dumpEnabled) return; // No timeout while magnet holds D7 == LOW
  if (historyTransferActive) {
    ble.connectMs = millis();
    ble.oneMinWarnSent = false;
    return;
  }

  uint32_t elapsed = millis() - ble.connectMs;

  if (!ble.authenticated) {
    if (elapsed > AUTH_TIMEOUT_MS) {
      Bluefruit.disconnect(ble.connHandle);
      ble.skipCycles = BLE_COOLDOWN;
    }
    return;
  }

  if (!ble.oneMinWarnSent && ble.timeoutMs > 60000UL && elapsed >= (ble.timeoutMs - 60000UL)) {
    uint8_t warnByte = CTRL_STATUS_WARN_1MIN;
    if (controlChar.notifyEnabled(ble.connHandle)) {
      controlChar.notify(&warnByte, sizeof(warnByte));
    }
    ble.oneMinWarnSent = true;
  }

  if (elapsed >= ble.timeoutMs) {
    Bluefruit.disconnect(ble.connHandle);
    ble.skipCycles = BLE_COOLDOWN;
  }
}

uint32_t bleAdvertisingNextEventDelayMs() {
  if (sys.dumpEnabled || ble.connected) {
    return 0;
  }

  if (fieldBurstActive && Bluefruit.Advertising.isRunning()) {
    const uint32_t durationMs = FIELD_ADV_TIMEOUT_SEC * 1000UL;
    const uint32_t elapsedMs = millis() - fieldBurstStartMs;
    return elapsedMs < durationMs ? durationMs - elapsedMs : 1UL;
  }

  if (Bluefruit.Advertising.isRunning() || !hasFieldBurst) return 0;

  const uint32_t elapsedMs = millis() - lastFieldBurstMs;
  if (elapsedMs < FIELD_ADV_PERIOD_MS) {
    return FIELD_ADV_PERIOD_MS - elapsedMs;
  }
  return ble.skipCycles > 0 ? 1UL : 0UL;
}

