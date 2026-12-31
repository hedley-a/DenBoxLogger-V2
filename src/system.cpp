// system.cpp

#include <InternalFileSystem.h>
#include <Adafruit_LittleFS.h>
#include "config.h"

constexpr uint8_t MAX_REG_SNAPSHOTS = 24;
#ifdef DEBUG
static RegSnapshot regBuffer[MAX_REG_SNAPSHOTS];
static uint8_t regBufHead  = 0;
static uint8_t regBufCount = 0;
#endif

// ============================================================================
// STATUS LED & REGISTER DIAGNOSTICS
// ============================================================================
// Drives active-low RGB LEDs directly from LedColor bitmask
void setLed(LedColor colour) {
  digitalWrite(LED_RED,   (colour & RED_LED)   ? LOW : HIGH);
  digitalWrite(LED_GREEN, (colour & GREEN_LED) ? LOW : HIGH);
  digitalWrite(LED_BLUE,  (colour & BLUE_LED)  ? LOW : HIGH);
}

// Captures hardware peripheral & SoftDevice state into a circular RAM buffer
void registerSnapshot(int snapshotId, uint32_t timestamp) {
#ifdef DEBUG
  RegSnapshot &s = regBuffer[regBufHead];
  s.timestampMs    = timestamp;
  s.snapshotId     = (uint8_t)snapshotId;
  s.loopCount      = loopCounter;

  uint32_t rstReas = 0;
  sd_power_reset_reason_get(&rstReas);
  s.powerResetReas = rstReas;
  s.uart0Enable    = NRF_UART0->ENABLE;

  uint8_t sdEn = 0;
  sd_softdevice_is_enabled(&sdEn);
  s.sdEnabled      = sdEn;
  s.sdEvtPending   = (NVIC_GetPendingIRQ(SD_EVT_IRQn) != 0);
  s.advRunning     = ble.initialized ? Bluefruit.Advertising.isRunning() : false;
  s.advStartResult = ble.lastAdvOk;
  s.skipCycles     = ble.skipCycles;

  s.p1PinCnfDump   = NRF_P1->PIN_CNF[DUMP_PORT_PIN];
  s.gpioteIntenset = NRF_GPIOTE->INTENSET;
  s.nvicIspr0      = NVIC->ISPR[0];
  s.fpuFpscr       = __get_FPSCR();

  regBufHead = (regBufHead + 1) % MAX_REG_SNAPSHOTS;
  if (regBufCount < MAX_REG_SNAPSHOTS) regBufCount++;
#else
  (void)snapshotId;
  (void)timestamp;
#endif
}

void saveSnapshotsToFlash() {
#if defined(DEBUG) && defined(SNAPSHOT_TO_FLASH)
  InternalFS.begin();
  InternalFS.remove("/regdump.bin");
  Adafruit_LittleFS_Namespace::File f = InternalFS.open("/regdump.bin", Adafruit_LittleFS_Namespace::FILE_O_WRITE);
  if (f) {
    f.write(&regBufCount, sizeof(regBufCount));
    f.write(&regBufHead, sizeof(regBufHead));
    f.write((uint8_t*)regBuffer, sizeof(regBuffer));
    f.close();
  }
#endif
}

static void loadSnapshotsFromFlash() {
#if defined(DEBUG) && defined(SNAPSHOT_TO_FLASH)
  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File f = InternalFS.open("/regdump.bin", Adafruit_LittleFS_Namespace::FILE_O_READ);
  if (f) {
    f.read(&regBufCount, sizeof(regBufCount));
    f.read(&regBufHead, sizeof(regBufHead));
    f.read((uint8_t*)regBuffer, sizeof(regBuffer));
    f.close();
  }
#endif
}

void printDebugReadings(uint32_t debugTimestampMs) {
  (void)debugTimestampMs;
#ifdef DEBUG
  Serial.println("\n=== REGISTER SNAPSHOT DUMP ===");
  Serial.printf("Captured snapshots: %u\n", regBufCount);

  uint8_t startIdx = (regBufCount < MAX_REG_SNAPSHOTS) ? 0 : regBufHead;

  for (uint8_t i = 0; i < regBufCount; i++) {
    uint8_t idx = (startIdx + i) % MAX_REG_SNAPSHOTS;
    const RegSnapshot &s = regBuffer[idx];

    Serial.printf("[%.3fs] ID:%u Loop:%lu | AdvRun:%d AdvOk:%d Skip:%u | SD_En:%u SD_EvtPend:%d | RST:0x%lX UART0:0x%lX | PIN_CNF:0x%lX GPIOTE:0x%lX ISPR0:0x%lX FPSCR:0x%lX\n",
                  s.timestampMs / 1000.0f, s.snapshotId, s.loopCount,
                  s.advRunning, s.advStartResult, s.skipCycles,
                  s.sdEnabled, s.sdEvtPending,
                  s.powerResetReas, s.uart0Enable,
                  s.p1PinCnfDump, s.gpioteIntenset, s.nvicIspr0, s.fpuFpscr);
  }
  Serial.println("==============================\n");
#endif
}

void printDumpReadings(const SensorPayload &p, uint32_t sampleTimestampMs, bool didSlowSample) {
  uint32_t epochNow = getCurrentEpochSec();

  Serial.print("[");
  Serial.print(sampleTimestampMs / 1000.0f, 3);
  Serial.print("s | Epoch:");
  if (epochNow > 0) Serial.print(epochNow);
  else              Serial.print("UNSYNCED");

  Serial.printf("] AMB: %.2f C | TOP: %.2f C | DBP: %.2f C | R_dev: ",
                p.tmp102Temp, p.topTemp, p.dbpTemp);
  if (rDevValid) {
    Serial.printf("%.4f C/min\n", p.rDev);
  } else {
    Serial.printf("WAIT (%u/3)\n", dbpCount);
  }

  if (didSlowSample) {
    Serial.printf("   -> TMP102: %.1f C (%.1f..%.1f) | VBAT: %.3f V (Lvl %u / %u%%, %.3f..%.3f)\n",
                  p.tmp102Temp, dailyStats.minTemp, dailyStats.maxTemp,
                  p.batteryVoltage, p.batteryLevel, batteryLevelToPercent(p.batteryLevel),
                  dailyStats.minVbat, dailyStats.maxVbat);
  }

}

// ============================================================================
// ZERO-POWER PORT SENSE INTERRUPT & DUMP MODE MANAGEMENT
// ============================================================================
// Fires asynchronously when D7 reed switch pulls P1.12 LOW during deep sleep
extern "C" void GPIOTE_IRQHandler(void) {
  if (NRF_GPIOTE->EVENTS_PORT) {
    NRF_GPIOTE->EVENTS_PORT = 0;
    // Disarm SENSE immediately in ISR to prevent interrupt storm while pin stays LOW
    NRF_P1->PIN_CNF[DUMP_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
    sys.debugWoke = true;

    if (loopTaskHandle != NULL) {
      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      vTaskNotifyGiveFromISR(loopTaskHandle, &xHigherPriorityTaskWoken);
      portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
  }
}

static void armDumpPinSense(uint32_t senseLevel) {
  pinMode(DUMP_PIN, INPUT_PULLUP);
  NRF_P1->PIN_CNF[DUMP_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
  NRF_P1->PIN_CNF[DUMP_PORT_PIN] |= (senseLevel << GPIO_PIN_CNF_SENSE_Pos);

  NRF_GPIOTE->EVENTS_PORT = 0;
  NRF_GPIOTE->INTENSET = GPIOTE_INTENSET_PORT_Msk;

  NVIC_SetPriority(GPIOTE_IRQn, 6);
  NVIC_ClearPendingIRQ(GPIOTE_IRQn);
  NVIC_EnableIRQ(GPIOTE_IRQn);
}

// Configures P1.12 for zero-current wake when the magnet is applied.
void armZeroPowerSenseWake() {
  armDumpPinSense(GPIO_PIN_CNF_SENSE_Low);
}

static void armDumpReleaseSense() {
  armDumpPinSense(GPIO_PIN_CNF_SENSE_High);
}

static void disarmZeroPowerSenseWake() {
  NRF_GPIOTE->INTENCLR = GPIOTE_INTENCLR_PORT_Msk;
  NRF_P1->PIN_CNF[DUMP_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
  NRF_GPIOTE->EVENTS_PORT = 0;
}

void enterDumpMode(bool onBoot) {
  disarmZeroPowerSenseWake();
  sys.dumpEnabled = true;
  sys.debugWoke   = false;
  ble.skipCycles  = 0;
  ulTaskNotifyTake(pdTRUE, 0);

  if (onBoot) loadSnapshotsFromFlash();

  Serial.begin(115200);
  const uint32_t serialStartMs = millis();
  while (!Serial && (uint32_t)(millis() - serialStartMs) < 3000UL) {
    delay(10);
  }
  sys.serialDebugEnabled = onBoot && static_cast<bool>(Serial);
  if (Serial) {
    Serial.println(onBoot
      ? "DEBUG MODE ACTIVE (Boot): Send 'd' anytime to print register dump."
      : "DEBUG MODE ACTIVE (PORT SENSE Wake): Send 'd' anytime to print register dump.");
    printDebugReadings(millis());
  }

  armDumpReleaseSense();
  if (ble.initialized) manageBleAdvertisingAndSession();
}

static void exitDumpMode() {
  sys.dumpEnabled = false;
  if (ble.initialized && Bluefruit.Advertising.isRunning()) {
    Bluefruit.Advertising.stop();
  }
  if (!sys.serialDebugEnabled) Serial.end();
  armZeroPowerSenseWake();
  manageBleAdvertisingAndSession();
}

// Require a continuous active-low hold before opening provisioning mode.
bool isDebugSwitchClosed() {
  if (digitalRead(DUMP_PIN) != LOW) return false;

  uint32_t holdStartMs = millis();
  while ((uint32_t)(millis() - holdStartMs) < DUMP_SWITCH_HOLD_MS) {
    if (digitalRead(DUMP_PIN) != LOW) return false;
    delay(10);
  }
  return digitalRead(DUMP_PIN) == LOW;
}

static bool isDumpSwitchReleased() {
  for (uint8_t i = 0; i < 5; i++) {
    if (digitalRead(DUMP_PIN) != HIGH) return false;
    if (i < 4) delay(10);
  }
  return true;
}

void handleDumpPinState() {
  if (sys.dumpEnabled) {
    if (sys.debugWoke || digitalRead(DUMP_PIN) == HIGH) {
      if (isDumpSwitchReleased()) {
        sys.debugWoke = false;
        exitDumpMode();
      } else {
        sys.debugWoke = false;
        armDumpReleaseSense();
      }
    }
    return;
  }

  if (digitalRead(DUMP_PIN) == LOW || sys.debugWoke) {
    if (isDebugSwitchClosed()) {
      enterDumpMode(false);
    } else {
      // Short pulses are ignored; re-arm wake for the next deliberate hold.
      sys.debugWoke = false;
      armZeroPowerSenseWake();
    }
  }
}

void configureHardwarePins() {
  pinMode(DUMP_PIN, INPUT_PULLUP);

  pinMode(PIN_QSPI_CS, OUTPUT);
  digitalWrite(PIN_QSPI_CS, HIGH);

  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, HIGH); // Disable VBAT divider bridge when idle

  pinMode(PIN_EXCITATION, OUTPUT);
  digitalWrite(PIN_EXCITATION, LOW); // Disable NTC divider bridge when idle

  pinMode(PIN_TOP, INPUT);
  pinMode(PIN_DBP, INPUT);
  pinMode(PIN_HALF_BIAS, INPUT);

  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  setLed(ALL_OFF);

  // Pull down floating Port 1 pins on XIAO nRF52840 to prevent input buffer leakage
  uint8_t p1_unused[] = {11, 13, 15};
  for (uint8_t pin : p1_unused) {
    NRF_P1->PIN_CNF[pin] =
        (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
        (GPIO_PIN_CNF_PULL_Pulldown << GPIO_PIN_CNF_PULL_Pos);
  }
}

// Clears ARM Cortex-M4 FPU exception bits (IOC, DZC, OFC, UFC, IXC, IDC)
// Required on nRF52840: pending FPU IRQs prevent WFE/WFI from entering deep sleep
void clearFpuAndPowerDomains() {
  __set_FPSCR(__get_FPSCR() & ~(0x0000009F));
  (void)__get_FPSCR();
  NVIC_ClearPendingIRQ(FPU_IRQn);
}
