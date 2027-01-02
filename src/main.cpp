// main.cpp

#include <Wire.h>
#include "config.h"

// ============================================================================
// GLOBAL INSTANCES (Single source of truth)
// ============================================================================
SystemFlags sys;
BleSession ble;
SensorPayload payload = {0};
DailyStats dailyStats = {999.0f, -999.0f, 999.0f, -999.0f};

TaskHandle_t loopTaskHandle = NULL;
uint32_t nextWakeMs         = 0;
uint32_t loopCounter        = 0;

uint8_t dbpCount      = 0;
bool rDevValid        = false;
uint32_t baseEpochSec = 0;
uint64_t baseSyncTicks = 0;
uint32_t lastDayIndex = 0;

static uint32_t lastSlowSampleMs = 0;
static bool firstSlowSampleDone  = false;
static uint32_t lastFastSampleMs = 0;
static bool firstFastSampleDone  = false;
static uint32_t lastLogSampleMs  = 0;
static bool firstLogSampleDone   = false;

#ifdef DEBUG
static bool debugHistoryClearPending = false;
static uint32_t debugHistoryClearDeadlineMs = 0;

static void handleDebugSerialInput() {
  if (debugHistoryClearPending &&
      static_cast<int32_t>(millis() - debugHistoryClearDeadlineMs) >= 0) {
    debugHistoryClearPending = false;
    Serial.println("History reset cancelled (confirmation timed out).");
  }

  while (Serial.available()) {
    const char command = static_cast<char>(Serial.read());
    if (command == '\r' || command == '\n') continue;

    if (debugHistoryClearPending) {
      debugHistoryClearPending = false;
      if (command == 'y' || command == 'Y') {
        if (logStorageClearHistory()) {
          Serial.println(
              "History ring reset; old sectors erase as the ring reuses them.");
        } else {
          Serial.println("History ring reset failed; storage unchanged.");
        }
      } else {
        Serial.println("History reset cancelled.");
      }
      continue;
    }

    if (command == 'd' || command == 'D') {
      printDebugReadings(millis());
    } else if (command == 'c' || command == 'C') {
      debugHistoryClearPending = true;
      debugHistoryClearDeadlineMs = millis() + 10000UL;
      Serial.println("Reset test history? Send Y within 10 seconds to confirm.");
    }
  }
}
#endif

// ============================================================================
// TABLE-DRIVEN FINITE STATE MACHINE
// ============================================================================
struct StateConfig {
  uint32_t intervalMs; // Loop sleep cadence while in this state
  uint8_t allowedMask; // Bitmask of valid target states from this state
};

constexpr uint8_t stateBit(LoggerState s) {
  return (1U << static_cast<uint8_t>(s));
}

constexpr StateConfig STATE_TABLE[] = {
  /* BOOT  */ { 0, stateBit(LoggerState::LOG) | stateBit(LoggerState::ERROR) },
  /* LOG   */ { LOG_LOOP_INTERVAL_MS, stateBit(LoggerState::READ) | stateBit(LoggerState::ERROR) },
  /* READ  */ { CONNECTED_INTERVAL_MS, stateBit(LoggerState::DWNLD) | stateBit(LoggerState::SETUP) | stateBit(LoggerState::LOG) | stateBit(LoggerState::ERROR) },
  /* DWNLD */ { 10,                    stateBit(LoggerState::READ) | stateBit(LoggerState::LOG) | stateBit(LoggerState::ERROR) },
  /* SETUP */ { 100,                   stateBit(LoggerState::READ) | stateBit(LoggerState::LOG) | stateBit(LoggerState::ERROR) },
  /* ERROR */ { 0,                     0 }
};


bool transitionTo(LoggerState nextState) {
  if (sys.state == nextState) return true;

  // Validate transition against allowed bitmask
  uint8_t fromIdx = static_cast<uint8_t>(sys.state);
  if ((STATE_TABLE[fromIdx].allowedMask & stateBit(nextState)) == 0) {
    if (debugSerialAvailable()) {
      Serial.printf("INVALID TRANSITION: %d -> %d\n", fromIdx, static_cast<int>(nextState));
    }
    return false;
  }

  // Clear sub-state flags on EXIT (avoids racing with incoming BLE requests)
  if (sys.state == LoggerState::DWNLD || sys.state == LoggerState::SETUP) {
    sys.reqDownload  = false;
    sys.reqSetup     = false;
    sys.transferDone = false;
    sys.transferFailed = false;
    if (sys.state == LoggerState::DWNLD) {
      sys.downloadStarted = false;
      cancelBleLogDownload();
    }
  }

  sys.state = nextState;
  if (nextState == LoggerState::DWNLD) {
    sys.reqDownload = false;
    sys.downloadStarted = false;
    sys.transferFailed = false;
  }

  // Ensure stale transfer flags are cleared if connection drops abruptly
  if (nextState == LoggerState::LOG) {
    sys.reqDownload  = false;
    sys.reqSetup     = false;
    sys.transferDone = false;
  }

  return true;
}


// ============================================================================
// HELPER: SENSOR SAMPLING SCHEDULER
// ============================================================================
// Decouples sensor sampling cadences from the 30s BLE advertising wake loop
static bool runSensorCycle(uint32_t nowMs) {
  bool didFastSample = false;
  bool didSlowSample = false;

  // Sample fast sensors every connected loop; in LOG, use the field cadence.
  uint32_t fastInterval = (sys.state == LoggerState::LOG) ? FAST_SENSOR_INTERVAL_MS : 0;

  if (!firstFastSampleDone || ((uint32_t)(nowMs - lastFastSampleMs) >= fastInterval)) {
    sampleFastSensors(payload, nowMs);
    lastFastSampleMs    = nowMs;
    firstFastSampleDone = true;
    didFastSample       = true;
  }

  if (!firstSlowSampleDone || ((uint32_t)(nowMs - lastSlowSampleMs) >= SLOW_SENSOR_INTERVAL_MS)) {
    sampleSlowSensors(payload);
    lastSlowSampleMs    = nowMs;
    firstSlowSampleDone = true;
    didSlowSample       = true;
  }

  // Only update GATT characteristic buffer if new sensor readings were taken
  if (didFastSample || didSlowSample) {
    updateBlePayloadAndNotify(payload);
  }

  if (!firstLogSampleDone ||
      (uint32_t)(nowMs - lastLogSampleMs) >= FAST_SENSOR_INTERVAL_MS) {
    if (logStorageAppend(payload)) {
      lastLogSampleMs = nowMs;
      firstLogSampleDone = true;
    }
  }

  return didSlowSample;
}


// ============================================================================
// SETUP (BOOT STATE)
// ============================================================================
void setup() {
  sys.state      = LoggerState::BOOT;
  loopTaskHandle = xTaskGetCurrentTaskHandle();

  // 1. Prepare unused pins and ADC rails.
  configureHardwarePins();

#ifdef DEBUG
  Serial.begin(115200);
  const uint32_t serialStartMs = millis();
  while (!Serial && (uint32_t)(millis() - serialStartMs) < 3000UL) {
    delay(10);
  }
  loadDebugSnapshots();
  if (debugSerialAvailable()) {
    Serial.println("DEBUG MODE ACTIVE: serial diagnostics and blue status blink enabled.");
  }
#endif

  // D7 controls provisioning advertising only; it does not change logger state.
  setupProvisioningSwitch();

  if (!logStorageInit() && debugSerialAvailable()) {
    Serial.println("Log storage initialization failed.");
  }
  shutdownOnboardFlash();

  // 3. Initialize I2C bus and SoftDevice BLE peripheral stack
  Wire.begin();
  setupBLE();
  if (!initializeTimestampClock()) {
    if (debugSerialAvailable()) {
      Serial.println("LF-clock timestamp counter initialization failed.");
    }
    sys.fault = true;
  }

  registerSnapshot(0, millis());         // ID 0: Post-BLE init baseline
  sd_power_reset_reason_clr(0xFFFFFFFF); // Clear RESETREAS via SoftDevice API

  // 4. Transition to initial operating state.
  transitionTo(LoggerState::LOG);

  // Production boots must leave the onboard RGB LED off.
  setLed(ALL_OFF);
  nextWakeMs = millis();
}

// ============================================================================
// STATE-DRIVEN MAIN LOOP
// ============================================================================
void loop() {
  loopCounter++;
  registerSnapshot(1, millis()); // ID 1: Top of loop

  processPendingTimeSync();
  // Check for provisioning-switch state changes (woken via PORT SENSE or polled).
  handleProvisioningSwitchState();
#ifdef DEBUG
  handleDebugSerialInput();
#endif
  printPendingBleDebugLog();
#ifdef DEBUG
  logStoragePrintStartupDiagnostics();
#endif

  uint32_t loopStartMs = millis();
  if (sys.fault) {
    transitionTo(LoggerState::ERROR);
  }

  switch (sys.state) {
    // ------------------------------------------------------------------------
    // LOG: Low-power periodic sampling + short BLE beacon bursts
    // ------------------------------------------------------------------------
    case LoggerState::LOG: {
      if (ble.connected) {
        transitionTo(LoggerState::READ);
        break;
      }

      runSensorCycle(loopStartMs);
      //updateBlePayloadAndNotify(payload);
      manageBleAdvertisingAndSession();
      if (ble.connected) { 
        transitionTo(LoggerState::READ); 
      }
      break;
    }

    // ------------------------------------------------------------------------
    // READ: Phone connected -> 5s live updates & command gateway
    // ------------------------------------------------------------------------
    case LoggerState::READ: {
      if (!ble.connected)  { transitionTo(LoggerState::LOG);   break; }
      if (sys.reqDownload) {
        if (debugSerialAvailable()) {
          Serial.println("BLE download: transitioning READ -> DWNLD.");
        }
        transitionTo(LoggerState::DWNLD);
        break;
      }
      if (sys.reqSetup)    { transitionTo(LoggerState::SETUP); break; }

      runSensorCycle(loopStartMs);
      //updateBlePayloadAndNotify(payload);
      manageBleAdvertisingAndSession();
      break;
    }

    // ------------------------------------------------------------------------
    // DWNLD: Acknowledged log-block transfer to phone (10ms cadence)
    // ------------------------------------------------------------------------
    case LoggerState::DWNLD: {
      if (!ble.connected) {
        cancelBleLogDownload();
        transitionTo(LoggerState::LOG);
        break;
      }

      if (!sys.downloadStarted) {
        sys.downloadStarted = true;
        beginBleLogDownload();
      }
      processBleLogDownload();

      manageBleAdvertisingAndSession();

      if (sys.transferDone) {
        if (!sys.transferFailed) notifyBleCommandDone();
        transitionTo(LoggerState::READ);
      }
      break;
    }

    // ------------------------------------------------------------------------
    // SETUP: Updating logging parameters from phone (sub-state of READ, 100ms)
    // ------------------------------------------------------------------------
    case LoggerState::SETUP: {
      if (!ble.connected) { transitionTo(LoggerState::LOG); break; }

      // TODO: Validate & persist new config parameters to LittleFS / QSPI flash
      // Set sys.transferDone = true once saved

      manageBleAdvertisingAndSession();

      if (sys.transferDone) {
        notifyBleCommandDone();
        transitionTo(LoggerState::READ);
      }
      break;
    }

    // ------------------------------------------------------------------------
    // ERROR / FALLBACK: Flash red LED and trigger clean hardware reset
    // ------------------------------------------------------------------------
    case LoggerState::ERROR:
    case LoggerState::BOOT:
    default: {
      if (debugSerialAvailable()) {
        Serial.println("FATAL ERROR -> NVIC_SystemReset()");
        Serial.flush();
      }
#ifdef DEBUG
      for (int i = 0; i < 6; i++) {
        setLed(RED_LED);
        delay(100);
        setLed(ALL_OFF);
        delay(100);
      }
#else
      setLed(ALL_OFF);
#endif
      NVIC_SystemReset();
      break;
    }
  }

  printDebugStatus(payload);
  updateDebugIndicator();

  // ==========================================================================
  // LOW-POWER TICKLESS SLEEP
  // ==========================================================================
  uint32_t activeIntervalMs = STATE_TABLE[static_cast<uint8_t>(sys.state)].intervalMs;
  const uint32_t advEventDelayMs = bleAdvertisingNextEventDelayMs();
  if (advEventDelayMs > 0 && advEventDelayMs < activeIntervalMs) {
    nextWakeMs = millis() + advEventDelayMs;
  } else {
    nextWakeMs = loopStartMs + activeIntervalMs;
  }

  // Clear FPU exception flags so Cortex-M4 can enter System ON deep sleep
  clearFpuAndPowerDomains();
  registerSnapshot(5, millis()); // ID 5: Immediately before entering sleep

  // Drain any stale notifications, then sleep until nextWakeMs or ISR/BLE wake
  ulTaskNotifyTake(pdTRUE, 0);
  int32_t sleepDuration = (int32_t)(nextWakeMs - millis());
  if (sleepDuration > 0) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((uint32_t)sleepDuration));
  }
}