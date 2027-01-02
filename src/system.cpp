// system.cpp

#include <InternalFileSystem.h>
#include <Adafruit_LittleFS.h>
#include "config.h"

constexpr uint8_t MAX_REG_SNAPSHOTS = 24;
constexpr uint32_t RTC2_COUNTER_MASK = 0x00FFFFFFUL;
constexpr uint32_t RTC2_COUNTER_RANGE = 0x01000000UL;
#ifdef DEBUG
static RegSnapshot regBuffer[MAX_REG_SNAPSHOTS];
static uint8_t regBufHead  = 0;
static uint8_t regBufCount = 0;
#endif
static volatile uint32_t rtc2OverflowCount = 0;
static bool timestampClockReady = false;

extern "C" void RTC2_IRQHandler(void) {
  if (NRF_RTC2->EVENTS_OVRFLW) {
    NRF_RTC2->EVENTS_OVRFLW = 0;
    rtc2OverflowCount++;
  }
}

bool initializeTimestampClock() {
  if (timestampClockReady) return true;

  uint32_t waitStartMs = millis();
  while ((NRF_CLOCK->LFCLKSTAT & CLOCK_LFCLKSTAT_STATE_Msk) == 0 &&
         static_cast<uint32_t>(millis() - waitStartMs) < 1000UL) {
    delay(1);
  }
  if ((NRF_CLOCK->LFCLKSTAT & CLOCK_LFCLKSTAT_STATE_Msk) == 0) return false;

  NRF_RTC2->TASKS_STOP = 1;
  NRF_RTC2->INTENCLR = 0xFFFFFFFFUL;
  NRF_RTC2->EVENTS_OVRFLW = 0;
  NRF_RTC2->PRESCALER = 0;
  NRF_RTC2->TASKS_CLEAR = 1;
  rtc2OverflowCount = 0;

  NRF_RTC2->INTENSET = RTC_INTENSET_OVRFLW_Msk;
  NVIC_ClearPendingIRQ(RTC2_IRQn);
  NVIC_SetPriority(RTC2_IRQn, 7);
  NVIC_EnableIRQ(RTC2_IRQn);
  NRF_RTC2->TASKS_START = 1;
  timestampClockReady = true;
  return true;
}

uint64_t loggerMonotonicTicks() {
  if (!timestampClockReady) return 0;

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();

  uint32_t overflowCount = rtc2OverflowCount;
  uint32_t counter = NRF_RTC2->COUNTER & RTC2_COUNTER_MASK;
  if (NRF_RTC2->EVENTS_OVRFLW) {
    const uint32_t afterOverflow = NRF_RTC2->COUNTER & RTC2_COUNTER_MASK;
    if (afterOverflow < counter) counter = afterOverflow;
    overflowCount++;
    rtc2OverflowCount = overflowCount;
    NRF_RTC2->EVENTS_OVRFLW = 0;
    NVIC_ClearPendingIRQ(RTC2_IRQn);
  }

  if (primask == 0) __enable_irq();
  return static_cast<uint64_t>(overflowCount) * RTC2_COUNTER_RANGE + counter;
}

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

  s.p1PinCnfProvisioning = NRF_P1->PIN_CNF[PROVISIONING_PORT_PIN];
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

#ifdef DEBUG
static void loadSnapshotsFromFlash() {
#ifdef SNAPSHOT_TO_FLASH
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

void loadDebugSnapshots() {
  loadSnapshotsFromFlash();
}
#endif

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
                  s.p1PinCnfProvisioning, s.gpioteIntenset, s.nvicIspr0, s.fpuFpscr);
  }
  Serial.println("==============================\n");
#endif
}

void updateDebugIndicator() {
#ifdef DEBUG
  static uint32_t lastToggleMs = 0;
  static bool ledOn = false;
  const uint32_t nowMs = millis();
  if ((uint32_t)(nowMs - lastToggleMs) >= 500UL) {
    lastToggleMs = nowMs;
    ledOn = !ledOn;
  }
  setLed(ledOn ? BLUE_LED : ALL_OFF);
#endif
}

void printDebugStatus(const SensorPayload &p) {
  (void)p;
#ifdef DEBUG
  if (!debugSerialAvailable()) return;

  static uint32_t lastStatusMs = 0;
  const uint32_t nowMs = millis();
  if ((uint32_t)(nowMs - lastStatusMs) < 10000UL) return;
  lastStatusMs = nowMs;

  Serial.printf(
      "DBG %lus state=%u d7=%u provision=%u BLE=%u auth=%u adv=%u "
      "storage=%u blocks=%u\n",
      static_cast<unsigned long>(nowMs / 1000UL),
      static_cast<unsigned>(sys.state),
      static_cast<unsigned>(digitalRead(PROVISIONING_PIN) == LOW),
      static_cast<unsigned>(sys.provisioningEnabled),
      static_cast<unsigned>(ble.connected),
      static_cast<unsigned>(ble.authenticated),
      static_cast<unsigned>(ble.initialized && Bluefruit.Advertising.isRunning()),
      static_cast<unsigned>(logStorageIsHealthy()),
      static_cast<unsigned>(logStorageBlockCount()));
#endif
}

// ============================================================================
// ZERO-POWER PORT SENSE INTERRUPT & PROVISIONING SWITCH
// ============================================================================
// Fires asynchronously when D7 reed switch pulls P1.12 LOW during deep sleep
extern "C" void GPIOTE_IRQHandler(void) {
  if (NRF_GPIOTE->EVENTS_PORT) {
    NRF_GPIOTE->EVENTS_PORT = 0;
    // Disarm SENSE immediately in ISR to prevent interrupt storm while pin stays LOW
    NRF_P1->PIN_CNF[PROVISIONING_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
    sys.provisioningSwitchWoke = true;

    if (loopTaskHandle != NULL) {
      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      vTaskNotifyGiveFromISR(loopTaskHandle, &xHigherPriorityTaskWoken);
      portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
  }
}

static void armProvisioningPinSense(uint32_t senseLevel) {
  pinMode(PROVISIONING_PIN, INPUT_PULLUP);
  NRF_P1->PIN_CNF[PROVISIONING_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
  NRF_P1->PIN_CNF[PROVISIONING_PORT_PIN] |= (senseLevel << GPIO_PIN_CNF_SENSE_Pos);

  NRF_GPIOTE->EVENTS_PORT = 0;
  NRF_GPIOTE->INTENSET = GPIOTE_INTENSET_PORT_Msk;

  NVIC_SetPriority(GPIOTE_IRQn, 6);
  NVIC_ClearPendingIRQ(GPIOTE_IRQn);
  NVIC_EnableIRQ(GPIOTE_IRQn);
}

static void armProvisioningEnterSense() {
  armProvisioningPinSense(GPIO_PIN_CNF_SENSE_Low);
}

static void armProvisioningReleaseSense() {
  armProvisioningPinSense(GPIO_PIN_CNF_SENSE_High);
}

// Require a continuous active-low hold before opening provisioning mode.
static bool isProvisioningSwitchClosed() {
  if (digitalRead(PROVISIONING_PIN) != LOW) return false;

  uint32_t holdStartMs = millis();
  while ((uint32_t)(millis() - holdStartMs) < PROVISIONING_SWITCH_HOLD_MS) {
    if (digitalRead(PROVISIONING_PIN) != LOW) return false;
    delay(10);
  }
  return digitalRead(PROVISIONING_PIN) == LOW;
}

static bool isProvisioningSwitchReleased() {
  for (uint8_t i = 0; i < 5; i++) {
    if (digitalRead(PROVISIONING_PIN) != HIGH) return false;
    if (i < 4) delay(10);
  }
  return true;
}

void setupProvisioningSwitch() {
  if (isProvisioningSwitchClosed()) {
    sys.provisioningEnabled = true;
    armProvisioningReleaseSense();
  } else {
    sys.provisioningEnabled = false;
    armProvisioningEnterSense();
  }
}

void handleProvisioningSwitchState() {
  if (sys.provisioningEnabled) {
    if (sys.provisioningSwitchWoke ||
        digitalRead(PROVISIONING_PIN) == HIGH) {
      if (isProvisioningSwitchReleased()) {
        sys.provisioningSwitchWoke = false;
        sys.provisioningEnabled = false;
        armProvisioningEnterSense();
        manageBleAdvertisingAndSession();
      } else {
        sys.provisioningSwitchWoke = false;
        armProvisioningReleaseSense();
      }
    }
    return;
  }

  if (digitalRead(PROVISIONING_PIN) == LOW ||
      sys.provisioningSwitchWoke) {
    if (isProvisioningSwitchClosed()) {
      sys.provisioningSwitchWoke = false;
      sys.provisioningEnabled = true;
      armProvisioningReleaseSense();
      manageBleAdvertisingAndSession();
    } else {
      // Short pulses are ignored; re-arm wake for the next deliberate hold.
      sys.provisioningSwitchWoke = false;
      armProvisioningEnterSense();
    }
  }
}

void configureHardwarePins() {
  pinMode(PROVISIONING_PIN, INPUT_PULLUP);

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
