// config.h

#pragma once
#include <Arduino.h>
#include <bluefruit.h>
#include <cstdint> // Ensures uint8_t is recognized
#include "secrets.h"  // Contains BLE passcode & fleet secret key (not in GitHub)
#include "log_format.h"


// ============================================================================
// BUILD MODES
// ============================================================================
//#define DEBUG // Comment out for production firmware

// ============================================================================
// FIRMWARE VERSION (Single source of truth)
// ============================================================================
constexpr uint8_t FW_VER_MAJOR = 0;
constexpr uint8_t FW_VER_MINOR = 3;
constexpr uint8_t FW_VER_PATCH = 0;

// 22.12.2026 : TMP102 subsitute for SHT41 -  
// poll the OS ready bit in register 0x01 for conversion complete
// Add: 3 users for BLE connection - advertise - allows connection setup share
// D7 / P1.12 controls provisioning advertising

// ============================================================================
// 1. TIMING & PROTOCOL CONSTANTS
// ============================================================================
#ifdef DEBUG
  constexpr uint32_t SLOW_SENSOR_INTERVAL_MS = 30000UL;  // 30s VBAT + TMP102 cadence (debug)
  constexpr uint32_t AUTH_TIMEOUT_MS         = 20000UL;  // 20s auth window for manual testing
#else
  constexpr uint32_t SLOW_SENSOR_INTERVAL_MS = 240000UL; // 4m AMB reference cadence (field)
  constexpr uint32_t AUTH_TIMEOUT_MS         = 15000UL;  // 15s auth window for mobile app
#endif

constexpr uint32_t FIELD_ADV_PERIOD_MS = 20000UL; // Repeat short field advertising every 20s

#ifdef DEBUG
constexpr uint32_t CONNECTED_INTERVAL_MS   = 1000UL;   // 1s debug console cadence
constexpr uint32_t LOG_LOOP_INTERVAL_MS    = 500UL;
#else
constexpr uint32_t CONNECTED_INTERVAL_MS   = 5000UL;   // 5s live GATT notification cadence
constexpr uint32_t LOG_LOOP_INTERVAL_MS    = FIELD_ADV_PERIOD_MS;
#endif
constexpr uint32_t FAST_SENSOR_INTERVAL_MS = 60000UL;  // 60s NTC burst cadence (field)
constexpr uint32_t LOG_TIMEOUT_MS          = 180000UL; // 180s (3m) max BLE session timeout before disconnect
constexpr uint8_t  BLE_COOLDOWN            = 1;        // Number of loops to skip after disconnect
constexpr uint8_t  MAX_ALLOWED_CLIENTS     = 6;        // Max bonded phones allowed (LRU evicted)

constexpr uint32_t PROVISIONING_SWITCH_HOLD_MS = 1000UL; // Require a deliberate >1s magnet hold
constexpr uint16_t ADV_INT_PROVISIONING    = 160;      // 100 ms continuous while D7 is held LOW
constexpr uint16_t ADV_INT_FIELD_BURST     = 320;      // 200 ms interval during field burst
constexpr uint16_t FIELD_ADV_TIMEOUT_SEC   = 1;        // Firmware-enforced field burst length

// Fleet Challenge-Response Authentication Constants (0x5679)
constexpr uint8_t FLEET_SECRET_LEN = sizeof(FLEET_SECRET) - 1;
constexpr uint8_t AUTH_NONCE_LEN   = 8; // 8-byte hardware RNG challenge
constexpr uint8_t AUTH_RESP_LEN    = 8; // Truncated 8-byte SHA-256 response

// Control Characteristic Protocol Opcodes (UUID: 0x567A)
enum CtrlCmd : uint8_t {
  CTRL_CMD_EXTEND_5MIN  = 0x01, // App -> Logger: Extend session timeout by +5 mins (1 byte)
  CTRL_STATUS_WARN_1MIN = 0x02, // Logger -> App: Warning that 1 min remains (1 byte)
  CTRL_CMD_DISCONNECT  = 0x03, // App -> Logger: End the authenticated BLE session
  CTRL_CMD_SYNC_TIME    = 0x04, // App -> Logger: 0x04 + uint32_t Unix epoch (5 bytes)
  CTRL_CMD_START_DWNLD  = 0x05, // App -> Logger: Enter DWNLD (0x00=All, 0x01=Since Sync)
  CTRL_CMD_START_SETUP  = 0x06, // App -> Logger: Enter SETUP with config payload
  CTRL_STATUS_CMD_DONE  = 0x07, // Logger -> App: Acknowledge DWNLD or SETUP complete
  CTRL_CMD_ENTER_DFU    = 0x08, // App -> Logger: Reboot into Nordic OTA DFU Bootloader
  CTRL_CMD_DWNLD_ACK    = 0x09, // App -> Logger: Acknowledge a 128-byte history block
  CTRL_STATUS_DWNLD_COUNT = 0x0A, // Logger -> App: Opcode + uint16 block count
  CTRL_STATUS_DWNLD_ERROR = 0x0B, // Logger -> App: Download/storage error
  CTRL_STATUS_TIME_SYNCED = 0x0C, // Logger -> App: PWA epoch anchor persisted
  CTRL_STATUS_TIME_SYNC_ERROR = 0x0D // Logger -> App: Epoch anchor persistence failed
};

constexpr uint8_t HISTORY_CMD_READ_BLOCK = 0x01;
constexpr uint8_t HISTORY_CHUNK_DATA_BYTES = 16;
constexpr uint8_t HISTORY_CHUNK_COUNT =
    LOG_BLOCK_BYTES / HISTORY_CHUNK_DATA_BYTES;
enum HistoryError : uint8_t {
  HISTORY_ERR_STORAGE = 1,
  HISTORY_ERR_MODE = 2,
  HISTORY_ERR_READ = 3,
  HISTORY_ERR_NOTIFY = 4,
  HISTORY_ERR_AUTH = 5
};

// ============================================================================
// 2. PIN & HARDWARE DEFINITIONS (Seeed XIAO nRF52840)
// ============================================================================
constexpr int     PROVISIONING_PIN      = D7; // P1.12: Active-low pairing advertisement switch
constexpr uint8_t PROVISIONING_PORT_PIN = 12; // Raw nRF1.12 pin number for SENSE interrupt
constexpr uint8_t TMP102_ADDR     = 0x48;

constexpr int PIN_EXCITATION = D9; // Switched 3V3 bias rail for NTC voltage dividers
constexpr int PIN_DBP        = D0; // A0 / D0: Deep-body / core NTC thermistor probe
constexpr int PIN_TOP        = D1; // A1 / D1: Top extreme NTC thermistor probe
constexpr int PIN_HALF_BIAS  = D2; // A2 / D2: 18k/18k midpoint ratiometric reference

// ============================================================================
// 3. DATA STRUCTURES & ENUMS
// ============================================================================

// Finite State Machine states (used as indices into STATE_TABLE in main.cpp)
enum class LoggerState : uint8_t {
  BOOT = 0, // Hardware & BLE stack initialization
  LOG,      // Ultra-low-power periodic sampling + short BLE beacon bursts
  READ,     // Phone connected: 5s live updates & command gateway
  DWNLD,    // Streaming stored flash logs over BLE (sub-state of READ)
  SETUP,    // Receiving & saving configuration over BLE (sub-state of READ)
  ERROR     // Unrecoverable fault -> triggers hardware reset
};

// Active-low RGB LED bitmask (Bit 0 = Red, Bit 1 = Green, Bit 2 = Blue)
enum LedColor : uint8_t {
  ALL_OFF     = 0b000,
  RED_LED     = 0b001,
  GREEN_LED   = 0b010,
  BLUE_LED    = 0b100,
  YELLOW_LED  = RED_LED | GREEN_LED,
  MAGENTA_LED = RED_LED | BLUE_LED,
  CYAN_LED    = GREEN_LED | BLUE_LED,
  WHITE_LED   = RED_LED | GREEN_LED | BLUE_LED
};

// 36-byte naturally aligned BLE payload
struct SensorPayload {
  float    topTemp;        // Bytes 0..3:   A1 / D1 TOP NTC (°C)
  float    dbpTemp;        // Bytes 4..7:   A0 / D0 DBP NTC (°C)
  float    rDev;           // Bytes 8..11:  First derivative dT/dt (°C/min)
  float    batteryVoltage; // Bytes 12..15: Raw VBAT (V)
  float    tmp102Temp;      // Bytes 16..19: Enclosure TMP102 Temp (°C)
  // Bytes 20..23 are uptimeSec in the current payload (reserved for future SHT41 data)
  uint32_t uptimeSec;      // Bytes 20..23: Seconds since boot (millis() / 1000)
  uint16_t txDropCount;    // Bytes 24..25: Cumulative failed BLE notify() count
  uint8_t  batteryLevel;   // Byte 26:      Bits 0..2 = 3-bit battery state (0..6)
  int8_t   rssi;           // Byte 27:      Live RX RSSI in dBm (0 if disconnected)
  uint8_t  errorFlags;     // Byte 28:      Bit 0=TopErr, Bit 1=DbpErr, Bit 2=Tmp102Err, Bit 3=TxDrop
  uint8_t  packetSeq;      // Byte 29:      Rolling 0..255 packet counter
  uint8_t  verMajor;       // Byte 30:      Firmware Major version
  uint8_t  verMinor;       // Byte 31:      Firmware Minor version
  uint8_t  verPatch;       // Byte 32:      Firmware Patch version
  uint8_t  reserved[3];    // Bytes 33..35: Explicit 4-byte alignment padding
};
static_assert(sizeof(SensorPayload) == 36, "Unexpected BLE payload layout");

// Rolling 24-hour min/max trackers (reset at UTC/local midnight)
struct DailyStats {
  float minTemp, maxTemp;
  float minHumid, maxHumid;
  float minVbat, maxVbat;
};

// Core application state & inter-task flags (written by BLE/ISR callbacks, read by loop)
struct SystemFlags {
  LoggerState state          = LoggerState::BOOT;
  volatile bool reqDownload  = false; // Set by CTRL_CMD_START_DWNLD
  volatile uint8_t downloadMode = 0;  // 0 = all logs, 1 = since last sync
  volatile bool downloadStarted = false;
  volatile bool transferFailed = false;
  volatile bool reqSetup     = false; // Set by CTRL_CMD_START_SETUP
  volatile bool transferDone = false; // Set when DWNLD or SETUP finishes
  volatile bool fault        = false; // Triggers transition to LoggerState::ERROR
  volatile bool provisioningSwitchWoke = false; // Set by GPIOTE when D7 changes
  volatile bool provisioningEnabled = false; // True while D7 enables pairing adverts
};

inline bool debugSerialAvailable() {
#ifdef DEBUG
  return static_cast<bool>(Serial);
#else
  return false;
#endif
}

// BLE connection & session watchdog state
struct BleSession {
  volatile bool connected      = false;
  volatile bool authenticated  = false; // True after valid PASSCODE write to 0x5679
  volatile uint16_t connHandle = BLE_CONN_HANDLE_INVALID;
  volatile uint32_t connectMs  = 0;     // Timestamp when connection was established
  //volatile uint32_t timeoutMs  = 30000UL;
  volatile uint32_t timeoutMs = LOG_TIMEOUT_MS;
  volatile bool oneMinWarnSent = false; // True after CTRL_STATUS_WARN_1MIN is sent
  bool bondTouched             = false; // This connection has updated the persistent LRU order
  uint8_t skipCycles           = 0;     // Cooldown counter to suppress beacon after disconnect
  bool initialized             = false;
  bool lastAdvOk               = false;
};

// Hardware register snapshot for low-power sleep diagnostics (#ifdef DEBUG)
struct RegSnapshot {
  uint32_t timestampMs;
  uint8_t  snapshotId;
  uint32_t loopCount;
  uint32_t powerResetReas;
  uint32_t uart0Enable;
  uint8_t  sdEnabled;
  bool     sdEvtPending;
  bool     advRunning;
  bool     advStartResult;
  uint8_t  skipCycles;
  uint32_t p1PinCnfProvisioning;
  uint32_t gpioteIntenset;
  uint32_t nvicIspr0;
  uint32_t fpuFpscr;
};

// ============================================================================
// 4. SHARED GLOBALS (Defined in main.cpp)
// ============================================================================
extern SystemFlags sys;
extern BleSession ble;
extern SensorPayload payload;
extern DailyStats dailyStats;

extern TaskHandle_t loopTaskHandle; // FreeRTOS handle used to wake main loop from ISRs/BLE
extern uint32_t nextWakeMs;         // Target timestamp for next main loop iteration
extern uint32_t loopCounter;

extern uint8_t dbpCount;            // Number of valid DBP samples collected (max 3)
extern bool rDevValid;              // True once 3 samples exist to compute dT/dt
extern uint32_t baseEpochSec;       // Wall-clock Unix epoch synced from phone
extern uint64_t baseSyncTicks;      // LF-clock ticks when baseEpochSec was received
extern uint32_t lastDayIndex;       // Day number (epoch / 86400) for midnight rollover

// ============================================================================
// 5. MODULE FUNCTION PROTOTYPES
// ============================================================================
// sensors.cpp: ADC bursts, thermistor lookup, SHT41 I2C, & derivative math
void sampleFastSensors(SensorPayload &p, uint32_t sampleTimestampMs);
void sampleSlowSensors(SensorPayload &p);
void resetDerivatives();
uint32_t getCurrentEpochSec();
bool initializeTimestampClock();
uint64_t loggerMonotonicTicks();
uint8_t getBatteryLevelPersisted(float raw_vbat, float temp_c, bool force_reset = false);
uint8_t batteryLevelToPercent(uint8_t level);

// ble_manage.cpp: SoftDevice GATT setup, auth callbacks, & beacon bursts
void setupBLE();
void processPendingTimeSync();
void updateBlePayloadAndNotify(SensorPayload &p);
void manageBleAdvertisingAndSession();
uint32_t bleAdvertisingNextEventDelayMs();
void notifyBleCommandDone();
void beginBleLogDownload();
void processBleLogDownload();
void cancelBleLogDownload();
void printPendingBleDebugLog();

// system.cpp: Pin setup, QSPI sleep, PORT SENSE wake, & debug telemetry
void configureHardwarePins();
void clearFpuAndPowerDomains();
void setupProvisioningSwitch();
void handleProvisioningSwitchState();

void setLed(LedColor colour);
void updateDebugIndicator();
void printDebugStatus(const SensorPayload &p);
#ifdef DEBUG
void loadDebugSnapshots();
#endif
void registerSnapshot(int snapshotId, uint32_t timestamp);
void saveSnapshotsToFlash();
void printDebugReadings(uint32_t timestamp);

// log_storage.cpp: 128-byte hourly QSPI ring buffer
bool logStorageInit();
bool logStorageAppend(const SensorPayload &sample);
bool logStorageOnTimeSync(uint32_t epochSec, uint64_t syncTicks);
bool logStorageFlushPartial();
uint16_t logStorageBlockCount();
bool logStorageBeginRead();
bool logStorageReadBlock(uint16_t ordinal, LogBlock1Hr &block);
void logStorageEndRead();
bool logStorageIsHealthy();
#ifdef DEBUG
bool logStorageClearHistory();
void logStoragePrintStartupDiagnostics();
#endif
void shutdownOnboardFlash();

uint32_t getCurrentEpochSec();

