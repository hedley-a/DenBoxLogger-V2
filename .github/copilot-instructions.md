markdown
# Pine Marten Den Box Temperature Logger (`DBL-V2`)
## Master Design, Build, & Software Development Specification

---

## 1. Executive Summary & Project Objectives

**Den Box Logger (`DBL-V2`)** is a custom data logger designed to monitor Pine Marten den boxes. Building upon the Joyce rate-of-change occupancy method, the system combines internal  thermistors with an external ambient reference to detect animal entry/exit events and heat stress risks to nursing females and kits.

### 1.1 Core Design Objectives
* **Occupancy & Thermal Risk Detection:** Log internal nest temperature (`DBP`)at 0.1 C temeprature and  1-minute time resolution, upper solar-gain temperature (`TOP`)and ambient temperature (`AMB`),at 0.2 C resolution 4-minute sample period, DBP data is used to compute real-time rate-of-change derivatives ($R_i$ and $Z_i$).
* **Multi-Year Autonomy:** Achieve **> 2–4 years battery life** on 2× AAA $\text{LiFeS}_2$ cells with an average current $< 35\,\mu\text{A}$.
* **High-Capacity Local Storage:** Store a nominal **~683 days (16,384 hours; 983,040 one-minute records)** on the onboard 2 MiB QSPI flash (`P25Q16H`) in a crash-resilient circular ring buffer, based on 128-byte hourly blocks and assuming the full flash is available to the ring.
* **Remote Wireless Readout:** Support offline field downloads over an effective **15–25 m range** via a **Web Bluetooth PWA** (Android Chrome / iOS Bluefy) and automated hourly telemetry via a **Gateway** ESP32-S3 (dev) or optional NB-IoT link (field).
* **Wildlife Safety & Ruggedness:** IP65 waterproof under-box enclosure with internal stainless-steel probes secured via stainless clips/screws inside the den chamber.
* **Cryptographic Security:** Enforce LE Secure Connections (6-digit static passkey + bonding), signed OTA firmware updates, Cloudflare Access Zero-Trust PWA hosting, and dual-watermark cloud sync auditing.

### 1.2 Commercial Benchmark Comparison
Commercial loggers fail the project's storage, thermal response time, and remote-access requirements:

| Logger Model | Unit Cost (ex-VAT) | Max Capacity (@ 1-min) | Thermal Response (to 90%) | Battery & Lifespan | Key Limitation |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Lascar EL-USB-1** | £40.70 (+£13.90 case) | 11 days, 9 hrs | Slow (encased) | Rechargeable | Requires physical removal; no wireless readout |
| **Thermosense HDT-200** | £48.13 (+£15.65 case) | 11 days, 9 hrs (16,382 pts) | Slow (encased) | Replaceable | Requires physical removal; USB-only |
| **HOBO MX100** | £87.00 | 20 days (30,000 pts) | 6 mins (1 m/s air) | Non-replaceable CR2450 (1–2 yr) | Sealed battery; short memory; slow response |
| **HOBO MX2305** | £182.00 | 58 days (84,650 pts) | 17 mins (internal) | 2/3 AA 3.6 V Lithium (2–5 yr) | Prohibitive cost; very slow thermal response |
| **Custom DBL (`KiCad-DBL-V2`)** | Low BOM cost | **~683 days (983,040 one-minute records)** | **~60 seconds** | 2× AAA $\text{LiFeS}_2$ (4+ yrs) | Designed to meet the project's mechanical, range, and security goals |

---

## 2. Mechanical & Hardware Architecture (`KiCad-DBL-V2`)

### 2.1 Mechanical Assembly & Probe Layout
* **Under-Box Enclosure:** IP65 grey polycarbonate enclosure mounted beneath the den box base, painted/camouflaged to match timber, flanked by wooden support blocks to protect the housing during transport and installation.
* **Sensor Probes:**
  * **Den Box Probe (`DBP` / `DB1`):** Stainless steel 10k NTC probe projecting **80 mm** upward through the box base alongside an internal vertical baffle near the nest chamber. Secured with stainless steel P-clips and screws. (After initial evaluation the single 80 mm probe may be sufficient for both occupancy and top monitoring).
  * **Top Extreme Probe (`TOP` / `TP2`):** Longer stainless steel 10k NTC probe (~280 mm projection) mounted higher on the internal baffle to detect solar overheating.
  * **Enclosure Sensor (`ENC` / `AMB`):** Onboard I2C digital sensor (`TMP102`) inside the under-box enclosure providing the external ambient reference.

### 2.2 MCU & Toolchain Constraints
* **Target Hardware:** Seeed Studio XIAO nRF52840 (Standard edition — 64 MHz ARM Cortex-M4F, 2 MB onboard QSPI flash `P25Q16H`).
* **Build Framework:** Arduino framework using the **Adafruit nRF52 core** (`seeed-xiao-adafruitnrf52-nrf52840`). **NEVER** use Mbed OS.
* **BLE Library:** Always use **`bluefruit.h`** (Adafruit Bluefruit nRF52). **NEVER** use `ArduinoBLE.h`.

### 2.3 Pinout & Electrical Rules (`KiCad-DBL-V2`)
Always reference Seeed silkscreen pin names (`D0`–`D10`, `A0`–`A5`):

| XIAO Pin | nRF52 Pin | Net / Peripheral | Electrical & Firmware Specification |
| :--- | :--- | :--- | :--- |
| **A0** | `P0.02` | `DB1` (Den Box Probe) | 10k NTC to GND + 18k (`R2`) pull-up to `D9`; `10nF` (`C1`) filter to GND. |
| **A1** | `P0.03` | `TP2` (Top Extreme Probe) | 10k NTC to GND + 18k (`R1`) pull-up to `D9`; `10nF` (`C2`) filter to GND. |
| **A2** | `P0.28` | Half-Rail Reference | 18k (`R3`) to `D9` + 18k (`R4`) to GND (ratiometric reference); `10nF` (`C3`) to GND. |
| **D4** | `P0.04` | I2C `SDA` (`U2` TMP102) | `5.1k` (`R7`) pull-up to `3V3`. Supports optional `SHT41` (`0x44`) if populated. |
| **D5** | `P0.05` | I2C `SCL` (`U2` TMP102) | `5.1k` (`R8`) pull-up to `3V3`. |
| **D7** | `P1.12` | Hall `U4` / Reed `SW1` | Active-low wake/pairing input (`DRV5032FADBZT` push-pull or `MDSR-7` reed to GND). |
| **D8** | `P1.13` | External LED (`LD1`) | Current-limited via `270R` (`R6`) + `10nF` (`C5`) to GND. |
| **D9** | `P1.14` | Sensor Excitation | Powers `R1`, `R2`, `R3`. Drive `HIGH`, wait $\ge 1\,\text{ms}$ RC settling, sample `A0–A2`, drive `LOW`. |
| **Onboard** | — | RGB LED | `LED_RED`, `LED_GREEN`, `LED_BLUE` are **active-low** (`LOW` = ON). |

### 2.4 Power & Low-Current Hygiene Rules
1. **Ratiometric ADC Measurement:** Calculate thermistor resistance relative to `A2` (`V_ref = 2 * ADC_A2`) so `D9` GPIO droop and battery voltage sag cancel out.
2. **QSPI Deep Power-Down (`0xB9`):** Keep the onboard `P25Q16H` flash in Deep Power-Down 99.9% of the time. Configure the nRF QSPI peripheral for DPM (`DPMENABLE`, `DPMDUR`) so activation can wake a flash left asleep; issue the 5-byte `0xAB` release command before probing/using it. After each storage operation, send `0xB9`, allow the entry time, deactivate QSPI, and park `PIN_QSPI_CS` `HIGH`. Do not send `0xB9` before storage initialization unless the transport is configured to wake from DPM; the stock Adafruit transport disables DPM handling and may then time out.
3. **USB Serial Security & Power Gate:** Keep USB CDC Serial disabled on normal battery boots (`D7 == HIGH`). Only call `Serial.begin(115200)` (with a bounded `3000 ms` `while (!Serial)` timeout) when `D7 == LOW` at boot.
4. **I2C Pull-Up Hygiene:** Ensure internal GPIO pulldowns are never enabled on `D4`/`D5` against the external `5.1k` pull-ups.
5. **Magnetic Switch (`D7`):** Configure `NRF_GPIO_PIN_SENSE_LOW` for wake-on-magnet. Never leave a magnet parked over a reed switch during sleep ($\sim 250\,\mu\text{A}$ pull-up drain).

---

## 3. Occupancy Detection Mathematics (Joyce Derivatives)

To separate biological occupancy from diurnal ambient change without floating-point overhead on the MCU, the firmware evaluates first and second temperature derivatives in fixed-point tenths of a degree ($0.1^\circ\text{C}$) over a 5-sample sliding window (`T[0..4]`):

1. **First Derivative ($R_i$ — Rate of Change):**
   $$R_i = \frac{T_{i+1} - T_{i-1}}{t_{i+1} - t_{i-1}}$$
   Computed in integer units using actual elapsed time (`millis() / 60000.0f` or exact 1-minute RTC ticks) to prevent timing jitter drift.
2. **Second Derivative ($Z_i$ — Acceleration of Cavity Temperature):**
   $$Z_i = \frac{R_{i+1} - R_{i-1}}{t_{i+1} - t_{i-1}}$$
   Because $Z_i$ is centered 2 minutes behind the newest sample (`index [2]`), `DBP`, `TOP`, and `AMB` are aligned in 5-sample buffers so all packed fields correspond to exact minute $t - 2$.
3. **Confidence Scoring (`occ_flags`, 5 bits):**
   * **Entry Events (Positive Score `+1` to `+10`):** Rapid positive $Z_i$ combined with stable or falling `AMB` yields high confidence (`80%–100%`); rising $Z_i$ concurrent with rising `AMB` (solar gain) yields low confidence (`10%–20%`).
   * **Exit Events (Negative Score `-1` to `-10`):** Rapid negative $Z_i$ cooling profile.
   * **Test Calibration:** Thresholds are tuned using the ESP32-S3 test gateway running pseudo-random heater profiles (`5.0 W`, `3.5 W`, `2.0 W` steps, `1.0–6.0 h` random intervals) published to MQTT/Grafana (`r-der`, `z-der`).
3. **Z- Data export:**
   * As the R+Z deratives can be regenerated from the raw data, Only the confidence score will be recored in Flash, The intention being that this information can then be displayed graphically in the web-app after down-loading data. 
  

---

## 4. Binary Storage & Crash-Recovery Specification (Corrected 16-Bit / 4-Minute Superframe)

All multi-byte integers are **Little-Endian**. Each 1-minute sample is packed into **2 bytes (`uint16_t`)** and grouped into an **8-byte (4-minute) superframe**. Sixty 2-byte samples (`120 bytes` payload + `8-byte` header = **`128 bytes` exact**, half of a 256-byte flash page) represent **1.00 hour**. At 16,384 hourly ring slots, this provides a nominal **16,384 hours (983,040 one-minute records; 682.7 days, or about 1.87 years)** of continuous logging, assuming the full 2 MiB flash is available to the ring.

### 4.1 2-Byte (`uint16_t`) 4-Minute Superframe Bit-Register Map
`DBP` is sampled every **60 seconds** (`0.1°C` resolution), while `AMB` (`ENC`) and `TOP` are sampled every **240 seconds (4 minutes)** (`0.2°C` resolution) as signed deltas relative to `DBP`:

| Minute Slot | Byte 1 (Bits `15..8`) | Byte 0 (Bits `7..0`) | Field Encoding & Resolution |
| :--- | :--- | :--- | :--- |
| **Minute 0** | `[15:11]` Occupancy (5b signed)<br>`[10:8]` `DBP[9:7]` (3b) | `[7]` **`SYNC = 1`**<br>`[6:0]` `DBP[6:0]` (7b) | • **`DBP` (10b unsigned):** `-40.0°C` to `+60.0°C` @ `0.1°C` (`0..1000`; `1023` = Fault)<br>• **`Occupancy` (5b signed):** `-16..+15` Joyce confidence score (`-10..+10`) |
| **Minute 1** | `[15:8]` `AMB - DBP0` Delta (8b signed) | `[7]` **`SYNC = 0`**<br>`[6:0]` `DBP` Delta (7b signed) | • **`AMB - DBP0` (8b signed):** `-25.4°C` to `+25.4°C` @ `0.2°C` (`-127..+127`; `-128` = Fault)<br>• **`DBP` Delta vs Min 0 (7b signed):** `-6.4°C` to `+6.3°C` @ `0.1°C` (`-64..+63`) |
| **Minute 2** | `[15:8]` `TOP - DBP0` Delta (8b signed) | `[7]` **`SYNC = 0`**<br>`[6:0]` `DBP` Delta (7b signed) | • **`TOP - DBP0` (8b signed):** `-25.4°C` to `+25.4°C` @ `0.2°C` (`-127..+127`; `-128` = Fault)<br>• **`DBP` Delta vs Min 1 (7b signed):** `-6.4°C` to `+6.3°C` @ `0.1°C` (`-64..+63`) |
| **Minute 3** | `[15:12]` `frame_cnt` (`0..14`)<br>`[11:8]` System Error Flags (4b) | `[7]` **`SYNC = 0`**<br>`[6:0]` `DBP` Delta (7b signed) | • **`frame_cnt` (4b):** Rolling superframe index `0..14` (pinpoints exact 4-min slot)<br>• **`Error Flags` (4b):** `0x08` `ERR_BROWNOUT`, `0x04` `ERR_WATCHDOG`, `0x02` `ERR_FLASH`, `0x01` `ERR_CLOCK_BLE` *(never `0xF`)*<br>• **`DBP` Delta vs Min 2 (7b signed):** `-6.4°C` to `+6.3°C` @ `0.1°C` (`-64..+63`) |

> **`0xFFFF` Unwritten-Flash Detection Works Natively:** Erased NOR flash reads `0xFFFF`. Because `SYNC` (Bit 7) is `0` in Minutes 1–3, and Minute 0 never simultaneously hits `Occupancy = -1` and `DBP >= +49.6°C`, `0xFFFF` is invalid sample—allowing detection of partial RAM flushes or interrupted flash writes without per-frame CRC overhead.

### 4.2 128-Byte Hourly Flash Block Layout (`LogBlock1Hr_t`, `__attribute__((packed))`)
Two 128-byte blocks pack into each 256-byte QSPI flash page (`32` blocks per 4 KB erase sector):

| Offset | Size | Field | Type | Description |
| :--- | :--- | :--- | :--- | :--- |
| `0x00` | 1 B | `magic_batt` | `uint8_t` | Upper 5 bits = `0xA0` sync magic; lower 3 bits = `batt_idx` (`0..7` $\rightarrow$ `100, 90, 30, 25, 20, 15, 10, 5%`). Firmware maps its live 0/10/25/50/80/95/100% levels to the nearest defined block bucket. |
| `0x01` | 1 B | `sys_summary` | `uint8_t` | OR'd system error flags across the hour (`Bits [3:0]`) + `session_id` / status (`Bits [7:4]`). |
| `0x02` | 2 B | `batt_hours` | `uint16_t` | Cumulative runtime hours on current battery (`0..65,535 hrs` = `7.48 years` odometer for 4-yr swap). |
| `0x04` | 4 B | `timestamp` | `uint32_t` | Unix epoch (UTC seconds) at Minute 0 of the hour (`0xFFFFFFFF` if unanchored after hard power loss). |
| `0x08` | 120 B | `samples[60]` | `uint16_t` | 15 × 4-minute superframes (`60 × 2 bytes` = exact 1.00 hour). |


### 4.3 Retained RAM, Crash Recovery, & Backward Time Anchoring

  * **.noinit Staging Buffer:** Stage the active hour's FlashPage_t in a .noinit RAM section protected by a magic header and CRC, with NRF_POWER->RAM[n].POWER retention enabled during System ON sleep.\
  * ** Boot Cause Inspection** (NRF_POWER->RESETREAS): Read and clear RESETREAS immediately at boot:\ ** Soft / Watchdog Reset** (DOG or SREQ): RTC and .noinit RAM survive. Calculate missed_minutes from the surviving RTC, backfill skipped slots with raw_dbp = 1023, and continue the current page.\
  * **Hard Power-Loss Reset:** (RESETPIN / OFF / Brown-out): RTC resets to 0. Increment session_id, set sync_epoch = 0xFFFFFFFF, reset start_idx = 0, and begin a fresh page.\
	* **POFCON Brown-Out Guard:** Configure NRF_POWER->POFCON to trigger an interrupt just before flash-write voltage cutoff so the partial RAM page is flushed cleanly to QSPI.\
  * **Backward Timestamp & TCXO Drift (Host/PWA):**
    * When a phone/gateway connects at true time $T_{\mathrm{sync}}$ and reads device uptime $U_{\mathrm{mins}}$, resolve an unanchored session (`sync_epoch == 0xFFFFFFFF`) backward using $T_{\mathrm{session}} = T_{\mathrm{sync}} - (U_{\mathrm{mins}} \times 60)$.
    * Between consecutive sync anchors $(R_1, T_1)$ and $(R_2, T_2)$, apply linear crystal-drift correction to align records to exact :00 UTC minute marks.

### 4.4 Persisting batt_hours Across Battery Swaps & Reboots

• `batt_hours` is the cumulative runtime-hours odometer for the current battery.
  1. Increment and persist the odometer using the two-copy LittleFS metadata journal, not by rewriting the hourly QSPI ring.
  2. On startup, recover `batt_hours` from validated LittleFS metadata and complete or roll back interrupted metadata operations before normal logging resumes.
  3. A battery replacement must be an explicit authenticated action (BLE, button hold, or USB-only service command). It zeroes `batt_hours` and starts a new battery/service epoch; never infer a battery change from voltage alone.
  4. Soft, watchdog, and brownout resets keep the same-battery odometer. Only a confirmed battery-change/service operation resets it.

### 4.5 Catching Brown-Outs vs. Hard Resets Automatically

On startup, read and clear `NRF_POWER->RESETREAS` through the appropriate SoftDevice API. An investigation log must distinguish reset conditions without assuming that `RESETREAS == 0` means one specific event:

| Reset condition | nRF52840 indication | Required handling |
| :--- | :--- | :--- |
| Hard reset / RESETPIN / OFF | `RESETPIN`, `OFF`, or `DIF`, or no valid retained state | Start a new session, set `sync_epoch = 0xFFFFFFFF`, and mark its records as unanchored. |
| Brownout / low-voltage POR | Power reset plus invalid retained `.noinit` state or POFCON event | Set `ERR_BROWNOUT`; preserve any recoverable complete block and backfill missed records only when continuity cannot be proven. |
| Watchdog / soft reset | `DOG` or `SREQ` | Set `ERR_WATCHDOG`; retain RTC/uptime and `.noinit` active-hour state while retained RAM remains valid. |
| Clock unavailable | No valid BLE/NTP/sync anchor | Set `ERR_CLOCK_BLE` and leave block timestamps unanchored until the host provides an anchor. |

When supplied by the actual platform and voltage rail, configure POFCON below a measured safe QSPI-write threshold, with margin. POFCON may flush a complete staging block, but must not claim zero loss unless metadata and flash validation confirm the write.

Two-point host drift calibration should store monotonic device uptime/sample counts and true phone/gateway epoch at sync anchors. The MCU must not change or jump its RTC at a BLE sync. For anchors \(A=(R_A,T_A)\) and \(B=(R_B,T_B)\), estimate the interval for \(N\) samples from \((T_B-T_A)/(R_B-R_A)\) and align/export timestamps on the PWA or server. Apply reset-aware segment breaks rather than extrapolating across a hard reset or brownout boundary.

### 4.6 Temperature and Time Compensation

* **The nRF52840 32.768 kHz clock will drift with temperature;** TMP102 close to XIAO potentially allows for temperature compensation.  \
• Temperature compensation is not inherently more accurate on-device than on the host: accuracy depends on a calibrated oscillator-rate-versus-temperature model and a temperature trace.  \ 
Apply the rate correction to elapsed-time conversion, using live TMP102 readings on-device or stored readings on the host, while retaining raw monotonic RTC/sample counts and sync anchors.  \
• A lookup table must be calibrated against an independent, accurate time/frequency reference over the intended operating range (at least -20°C to +40°C).  \
Log the TMP102 reading and clock error; account for the TMP102-to-crystal temperature difference and lag. Single results would establish feasibility only and must not be generalized to all units without repeat-unit validation.  \
• Two-anchor linear correction estimates only the average clock rate between anchors; anchors alone cannot resolve intra-interval diurnal temperature-driven drift.  \
Reconstructing that variation requires integrating the calibrated temperature-derived rate correction over the interval. Use sync anchors to validate or correct accumulated offset, not as a substitute for temperature observations.
* **For our application**, two-point sync-anchor correction should be sufficient:  \
 Residual midpoint timestamp error is in the order of tens of seconds, potentially about a minute over a six-month interval with seasonal temperature variation.  \
 No point in real-time temperature compensation to reduce this residual unless accuracy requirements change or measurements show larger errors.  \
• A sync-anchor record may be appended to LittleFS metadata/logging storage for later analysis. It should contain monotonic uptime/sample count plus true epoch, using fixed-width little-endian\ fields and integrity protection. It must not rewrite or invalidate the hourly 128-byte ring layout.
• A sync event sets the live snapshot/status clock-sync state and may set `ERR_CLOCK_BLE` or a separate sync marker only in a format already defined by the packed record specification.\
• Exported CSV/Grafana timestamps remain clearly marked `unanchored` until at least one valid phone/gateway epoch anchor exists.

Readout timestamp correction and minute resampling:
1. For two consecutive sync anchors \((R_1,T_1)\) and \((R_2,T_2)\), map a sample's monotonic device time \(r\) to true time with \(T(r)=T_1+(r-R_1)\times (T_2-T_1)/(R_2-R_1)\). The device-time values and anchors must use the same units and uninterrupted reset/session segment.
2. With only one anchor, apply its time offset and nominal clock rate; do not claim drift correction without a second anchor.
3. For a target exact UTC minute between adjacent samples \(A\) and \(B\), calculate \(\alpha=(t_{\text{target}}-t_A)/(t_B-t_A)\), then interpolate continuous values as \(V=V_A+\alpha(V_B-V_A)\). For example, samples at 23:59:50 and 00:00:50 give \(\alpha=10/60=1/6\) at 00:00:00; for a 50-second span, the same 10-second offset gives \(1/5\).
4. Do not interpolate discrete values such as occupancy or system flags; use the previous sample's value (or an explicitly selected nearest-neighbor policy).
5. Do not interpolate across reset/session boundaries, missing intervals, or invalid/fault sensor values. Preserve original decoded records; resampling is a host/export view and must not rewrite flash data.



### 4.7 Field Workflow (Delta Syncing Only New Logs)
Delta syncing is a field-transfer optimization, not a substitute for ring-buffer integrity:
1. On an encrypted connection, read logger status and transfer position only after the PWA has obtained a valid sync anchor.
2. Request only blocks newer than the confirmed download boundary. A block advances the download position only after every chunk is received, per-block ACK succeeds, and the PWA verifies the complete batch.
3. Keep `T2` (lastDownloadedWatermark) separate from `T1` (serverConfirmedWatermark). Update `T2` locally and persist it on the logger only after IndexedDB or an explicit JSON/CSV backup confirms the download.
4. If `T1 < T2`, warn about an unconfirmed upload and may restart from `T1` to recover server-missing overlap. Never discard records merely because another operator previously downloaded them.
5. Use block indices and ring/session boundaries for transfer progress, not wall-clock timestamps alone.

* **Essential browser safeguards:**
• Call `navigator.storage.persist()` during PWA initialization and provide a Home Screen/add-to-Homescreen path where supported.  \
• Persist downloaded/pending records in IndexedDB and provide explicit JSON/CSV export through the browser Share/Save sheet.  \
• Do not assume persistent-storage or cache-eviction protection where the browser does not support it.

* **Server migration:**
• Replace static site metadata reads with authenticated `/api/sites` only in the future server phase.  \
• Queue immutable log batches in IndexedDB and upload through `/api/upload` while online.
• Use Cloudflare Tunnel or an equivalent private origin only as an implementation option; do not expose the origin server directly.  \
• Verify the Cloudflare Access assertion and operator identity server-side. Do not trust an email or JWT claim without signature verification.  \
• Assign a UUID idempotency key to each batch and include `X-Payload-Hash: SHA-256` for integrity verification.  \
• Use idempotent database inserts keyed by device, session, block index, and timestamp as appropriate.  \
• On successful commit, the server returns a signed receipt. The PWA then stores the receipt and advances `T1` only after the logger accepts/verifies it.  \
• If Cloudflare authentication expires while offline, the PWA must surface re-authentication and resume only after the operator confirms upload.


## 5. BLE Multi-Central GATT & Security Architecture


### 5.1 Connection & Advertising State Machine

• Multi-Central Support: Initialize Bluefruit.begin(3, 0) to allow up to 3 simultaneous connections (e.g., ESP32 Gateway + Lead Technician phone + Assistant phone).  \ 
Store up to 6 BLE bonds with least-recently-used eviction (SECMODE_ENC_WITH_MITM, LE Secure Connections, 6-digit static passkey).  \
• Advertising and pairing modes:  \
	1. Normal Field Mode (D7 == HIGH, Bonded): Advertise for 1 second at 200 ms intervals every 20 seconds. Pre-bonded devices auto-connect and encrypt via AES-CCM.  \
	2. Magnet Provisioning Mode (D7 / P1.12 active-low): Hold LOW continuously for more than 1 second to start continuous 100 ms pairing advertising.   \
  When the magnet is removed, stop provisioning advertising promptly and return to normal field bursts. Magnet holds never clear bonds.  \
	3. Optional Slow Onboarding Mode: A longer advertising window about every two minutes may be offered to allow a patient operator to pair a new device without holding the magnet. Keep this disabled unless deliberately implemented and measure its power cost.  \
	• App-driven provisioning, if implemented, must use a distinct authenticated control opcode; do not repurpose `0x01`, which is the existing +5-minute session command.  \
	• Allow the Bluetooth OS pairing/passkey flow to complete explicitly; never attempt to pair or trust a new device silently. Keep up to six bonds and evict the least-recently-used bond only when provisioning a new device at capacity.  \
• Operator workflow and compatibility:
	• Use the DBL Web App in Chrome on Android; iOS readout requires the Bluefy browser. BLE connection and local download do not require mobile-data service. The PWA must already be loaded/cached if it is to be used offline.  \
	• On first pairing, the operator completes the system Bluetooth passkey prompt using the fleet's configured shared six-digit passkey. Keep the actual passkey out of tracked source files and load it from local secrets/configuration; do not log or expose it in the web app.  \
	• A logger can retain up to six bonded devices; this bond count is separate from the number of simultaneous BLE connections supported by the firmware. Bonded devices should reconnect without re-entering the passkey.  \
	• Normal field mode uses brief advertising bursts to conserve battery; expect a bonded device to connect within roughly 15–30 seconds under typical conditions.  \
  New-device pairing requires explicit operator action to enable provisioning mode, either by applying the magnet, OR by a pre-authorised connection being active.  \
	• After connection, the app displays current DBP/TOP/AMB temperatures, battery voltage, and BLE signal quality (RSSI). Show the occupancy summary when the required samples are available. Use **15–25 m** as the effective field range.  \
	• The Download action saves the logger's records locally on the phone for offline use.   \
  Persist data in IndexedDB and provide an explicit export/backup;  \
  Only advance a download position after the complete transfer is verified and saved.

### 5.2 GATT (Generic Attribute Profile) Service & Characteristic Map


Characteristic	Size	Properties & Security	Consumer	Behavior & Packet Framing
1. Hourly Page	256 B (chunked $\le 128$ B)	Notify (ENC_WITH_MITM)	ESP32 Gateway	Streams unacknowledged 256-byte pages (0x00..0xFF).
2. Gateway ACK	1 B	Write (ENC_WITH_MITM)	ESP32 Gateway	Gateway writes 0x01 only after CRC16 passes and MQTT publish succeeds, advancing the gateway read pointer. (PWA never writes here).
3. Live Snapshot (0x5678)	36 B	Read + Notify (ENC_WITH_MITM)	Web Bluetooth PWA	Real-time TOP, DBP, derivative, VBAT, TMP102, uptime, RSSI, flags, sequence, and firmware version.
4. Control (0x567A)	64 B max	Write + Notify (ENC_WITH_MITM)	Web Bluetooth PWA	Time sync, +5-minute session, download start, per-block ACK, status/count, and completion opcodes.
5. History Transfer (0x567B)	19 B notify / 3 B request	Write + Notify (ENC_WITH_MITM)	Web Bluetooth PWA	Request `[0x01, block_index_u16_le]`; receive each 128-byte block as eight 19-byte notifications `[block_index_u16_le, chunk_index, 16 data bytes]`; ACK each complete block with control opcode `0x09`. Control status `0x0A` carries the block count; `0x0B` reports an error. Verify whether the current PWA is using full-history or confirmed delta download before describing its behavior.

The hourly QSPI ring uses 16,384 128-byte slots.  \
 Active RAM block is committed when full or when a download starts;   \
 erased-sector rotation and a two-copy LittleFS metadata journal protect slot allocation.  \
 The shared Browser automation context does not expose `navigator.bluetooth`;   \
 diagnose browser BLE on the operator's supported Chrome/Bluefy installation instead.

### 5.3 End-to-End Security & Cloud Sync Pipeline

* **Firmware & Bootloader Hardening:** Enable APPROTECT on the nRF52840.  \
Build the custom Adafruit bootloader with SIGNED_FW=1 (ECDSA-P256) and gate the Nordic DFU service (0xFE59) behind an authenticated command (NRF_POWER->GPREGRET = 0xB1;NVIC_SystemReset();).  \
Keep the OTA updater as a separate PWA from the field data app.  \
* **GATT Schema Updates:** Add Nordic/Bluefruit Service Changed support and verify that changed characteristic discovery is reliable after firmware upgrades. The application must not diagnose missing characteristics until the client has refreshed/reconnected and Rediscovered the GATT database.  \
* **Zero-Trust Offline PWA** (Cloudflare Access + IndexedDB):  \
	• Host the single-file PWA (/docs/index.html) behind Cloudflare Access (email OTP / SSO) so unauthorized users cannot load the app or retrieve device secrets.  \
	• Cache assets via a Service Worker and call <navigator.storage.persist()> so field operators can connect to loggers, unpack binary pages, view uPlot charts, and export CSVs (split at 1,000,000 rows for Excel compatibility) completely offline.  \
* **Dual-Watermark Cloud Auditing (T1 & T2):**  \
	• Track lastDownloadedWatermark (T2) and serverConfirmedWatermark (T1).  \
	• When back online, the PWA uploads queued binary batches (POST /api/upload with X-Payload-Hash SHA-256 and UUID idempotency key) through a cloudflared tunnel.  \
  The server verifies the Cf-Access-Jwt-Assertion header, deduplicates records (INSERT OR IGNORE), and issues a signed receipt advancing T1.

## 6. Phased Development & Testing Roadmap


### Phase 1: Hardware Bring-Up & Power Baseline

• 1.1 Pin & Sensor Verification: Confirm D9 excitation switching ($\ge 1,\text{ms}$ settling), ratiometric ADC reads on A0/A1/A2, TMP102 I2C (0x48), and D7 active-low magnetic trigger. \
• 1.2 Deep Sleep Current Audit: Verify P25Q16H enters 0xB9 Deep Power-Down (PIN_QSPI_CS parked HIGH), D9 = LOW, and System ON idle sleep current measures $< 15,\mu\text{A}$ (target $\sim 9,\mu\text{A}$) on a Nordic PPK2.  \
• 1.3 Battery Curve & Brown-Out Check: Calibrate battery_mv scaling (2000 + val * 10 mV) and verify POFCON brown-out flush before QSPI writes.

### Phase 2: Packed Storage, .noinit RAM, & Crash Recovery

• 2.1 Bit-Packing Unit Tests: Verify boundary values (-20.0°C, +62.0°C, -16.0°C, +15.5°C, -12.8°C, +12.7°C, and 1023 fault sentinel) round-trip identically between C++ LogRecord_t and JavaScript/Python DataView decoders.  \
• 2.2 Retained RAM & Soft Reset Test: Stage 15 minutes in .noinit RAM, trigger a watchdog reset (DOG), and confirm boot recovery backfills missed minutes with 1023 without losing earlier minutes.  \
• 2.3 Hard Power-Loss Session Test: Disconnect battery mid-hour, reboot, verify session_id increments, sync_epoch = 0xFFFFFFFF, and start_idx resets to 0.  \
• 2.4 QSPI Ring Buffer & CRC16: Stress-test 4 KB sector erases (8,192 page wrap-around) and verify CRC16-CCITT rejects simulated partial writes.

### Phase 3: Occupancy Detection Algorithm (Joyce Derivatives)

• 3.1 Fixed-Point Derivative Engine: Implement 5-sample sliding windows (T[0..4]) for $R_i$ and $Z_i$, packing the 5-bit confidence score (-10..+10) into occ_flags.  \
• 3.2 Thermal Chamber / Heater Box Validation: Run automated heater profiles (5.0 W, 3.5 W, 2.0 W) via the ESP32-S3 gateway and validate entry/exit triggers on Grafana (r-der, z-der).

### Phase 4: BLE Multi-Central Security & Gateway Sync

• 4.1 Static Passkey & Multi-Bonding: Verify SECMODE_ENC_WITH_MITM blocks unauthenticated clients, stores up to 6 bonds across deep sleep with LRU eviction, and handles iOS/Android RPA MAC randomization via IRK.  \
• 4.2 Provisioning & D7 Pairing: Verify D7 LOW must be held for >1 second for continuous pairing advertising, removal restores field bursts, and the least-recently-used bond is evicted when all six slots are full. If app-driven provisioning is added, use a distinct authenticated opcode and verify it does not conflict with the +5-minute session command (`0x01`).  \
• 4.3 ESP32-S3 Gateway Integration: Verify hourly wake-up sync, CRC16 validation, MQTT JSON publish (denbox/page), SNTP time-sync write-back, and 0x01 Gateway ACK pointer advance.

### Phase 5: Offline Web Bluetooth PWA (/docs/index.html)

• 5.1 Single-File Offline PWA: `/docs/index.html` connects over Web Bluetooth, receives 128-byte log blocks in eight 16-byte data chunks, and reports progress/errors.  \
• 5.2 Unpacker & Export: Decode the 128-byte block layout, ACK each block, and export received minute records as CSV. Timestamps remain blank for unanchored blocks (`0xFFFFFFFF`).

---

## 7. Code Generation Rules for Copilot
1. **No Dynamic Heap Allocation in Loop:** Avoid `String` concatenation or `new`/`malloc` inside the 1-minute logging loop; use fixed-size structs and `snprintf`.
2. **Header Hygiene:** Never include `secrets.h` in commits; reference `secrets.h.example` for dummy BLE passkeys or Wi-Fi/MQTT placeholders.
3. **Cross-Platform Decoder Parity: Whenever modifying LogRecord_t or FlashPage_t in C++, update the corresponding DataView bit-unpacking offsets in /docs/index.html in the same change

## 8. Data Transfer and Decode

• Operator PWA devices or a future NB-IoT/ESP32 gateway may download records from the logger.  \
• Gateways retain device identity, sync status, and transfer/ACK state so delta and overlap recovery remain possible.  \
• Mobile PWAs may synchronize an offline site/logger table from the central server, designed to scale to roughly 200 logger records.  \
• The server/PWA decodes binary blocks into human-readable CSV/Grafana records and calculates Joyce derivatives from the reconstructed 1-minute DBP series.  \
• Do not upload redundant derivatives or reconstructible timestamps unless a signed audit record explicitly requires them.

## 9. Corrected Reference Decoder Parity (`JavaScript`)

```javascript
function decodeLogBlock128(buffer, phoneSyncEpoch, deviceUptimeMins) {
  const view = new DataView(buffer); // 128-byte ArrayBuffer

  // 1. Validate 8-Byte Header
  const magicBatt  = view.getUint8(0x00);
  if ((magicBatt & 0xF8) !== 0xA0) {
    throw new Error(`Invalid block magic: 0x${magicBatt.toString(16)}`);
  }
  const battLookup = [100, 90, 30, 25, 20, 15, 10, 5];
  const battPct    = battLookup[magicBatt & 0x07];
  const sysSummary = view.getUint8(0x01);
  const battHours  = view.getUint16(0x02, true);
  let blockEpoch   = view.getUint32(0x04, true);

  // Backward anchor unanchored hard-reset sessions using phone clock
  if (blockEpoch === 0xFFFFFFFF) {
    blockEpoch = phoneSyncEpoch - (deviceUptimeMins * 60);
  }

  // 2. Unpack 15 x 4-Minute Superframes (60 x uint16_t starting at 0x08)
  const records = [];
  for (let sf = 0; sf < 15; sf++) {
    const baseOff = 0x08 + (sf * 8);
    const w0 = view.getUint16(baseOff + 0, true);
    const w1 = view.getUint16(baseOff + 2, true);
    const w2 = view.getUint16(baseOff + 4, true);
    const w3 = view.getUint16(baseOff + 6, true);

    // Stop if unwritten 0xFFFF sentinel reached (partial block flush)
    if (w0 === 0xFFFF) break;

    // Verify SYNC bit (Bit 7 == 1 on w0)
    if ((w0 & 0x0080) === 0) {
      throw new Error(`Superframe ${sf} SYNC bit missing`);
    }

    // Minute 0: 10-bit absolute DBP + 5-bit signed Occupancy
    const rawDbp0 = ((w0 >> 8) & 0x07) << 7 | (w0 & 0x7F);
    const occ     = ((w0 >> 11) & 0x1F) << 27 >> 27; // Sign-extend 5-bit

    // Minutes 1..3: 7-bit signed DBP chained deltas (0.1°C steps)
    const dDbp1 = ((w1 & 0x7F) << 25) >> 25;
    const dDbp2 = ((w2 & 0x7F) << 25) >> 25;
    const dDbp3 = ((w3 & 0x7F) << 25) >> 25;

    // AMB & TOP 8-bit signed deltas relative to DBP (0.2°C steps)
    const rawAmb = ((w1 >> 8) & 0xFF) << 24 >> 24;
    const rawTop = ((w2 >> 8) & 0xFF) << 24 >> 24;

    // Minute 3: 4-bit frame counter & 4-bit system error flags
    const frameCnt = (w3 >> 12) & 0x0F;
    const sysFlags = (w3 >> 8) & 0x0F;

    const isFault = (rawDbp0 === 1023);
    const dbp0 = isFault ? null : Number(((rawDbp0 * 0.1) - 40.0).toFixed(1));
    const dbp1 = isFault ? null : Number((dbp0 + dDbp1 * 0.1).toFixed(1));
    const dbp2 = isFault ? null : Number((dbp1 + dDbp2 * 0.1).toFixed(1));
    const dbp3 = isFault ? null : Number((dbp2 + dDbp3 * 0.1).toFixed(1));

    const amb = (isFault || rawAmb === -128) ? null : Number((dbp1 + rawAmb * 0.2).toFixed(1));
    const top = (isFault || rawTop === -128) ? null : Number((dbp2 + rawTop * 0.2).toFixed(1));

    const dbpSeries = [dbp0, dbp1, dbp2, dbp3];
    for (let m = 0; m < 4; m++) {
      const minOffset = (frameCnt * 4) + m;
      records.push({
        timestamp: new Date((blockEpoch + minOffset * 60) * 1000).toISOString(),
        dbp: dbpSeries[m],
        amb, // Held across the 4-minute superframe
        top, // Held across the 4-minute superframe
        occ,
        sysFlags,
        battPct,
        battHours,
        sysSummary
      });
    }
  }
  return { blockEpoch, battPct, battHours, sysSummary, records };
}
```
-27 December 
Session handoff  \
Implemented 128-byte QSPI log storage, BLE history transfer, and PWA download/CSV support.
Build and focused format/decoder checks passed. Firmware was flashed successfully; commit 338c97c is on main.  \
The hosted PWA is now version 0.2.2. Your PC’s console reports that characteristic 0x567B is missing, so this is not a wait-for-data issue.  \
The likely cause is a stale Linux Bluetooth GATT cache after the firmware update. The firmware also lacks a Service Changed indication, which would make future schema updates more reliable.  \
Next time: forget/remove the logger in Linux Bluetooth Settings, reconnect from the current PWA, and hold the magnet continuously for over a second to open fast advertising.  \ 
Don’t clear the logger’s bond table. If reconnecting still fails, we can add Service Changed support and rebuild.

The working tree was clean after publishing. Good night.

Understood—we’ll stop here. The latest firmware builds, and the last confirmed download succeeded with the temporary bypass. The restored low-power QSPI path still needs to be flashed and verified on hardware.

Saturday 2nd January. Work on improving timestamp integrity reliability and repeatability

I realise that we don't have enough capacity within the four minute superframe to recover from either power loss or crash/corruption. Adding another 2 bytes gives a marginal reduction in storage duration still 546 days of ring buffer..

The 4-minute / 10-byte superframe is a workable choice. Keeping 128-byte blocks gives 12 superframes—or 48 minutes of records—per block. At 16,384 ring slots, that’s about 546 days (1.50 years) under the full-flash assumption. With this choice, AMB/TOP should stay on the 4-minute cadence;

I’d define the new 16-bit field as 12-bit elapsed seconds from the block start (up to 68 minutes) plus 4 reserved/status bits. Record the elapsed offset at each superframe boundary, measured from an extended LF-clock counter. The 1-second resolution is enough to represent the block’s timing, but isn’t raw 32 kHz tick precision.

The plan should also:

Save CRC-protected PWA epoch anchors and the corresponding session/ring/RAM sample position in LittleFS. Treat a reset as a segment boundary; discard incomplete RAM data rather than guessing its time.
Keep the QSPI ring immutable during recovery. Reconstruct timestamps for CSV export, with provenance and A/B/U quality; leave records unanchored when continuity can’t be established.
Add a new format identifier and keep the PWA able to decode existing blocks. The frame stride changes from 8 to 10 bytes, so old blocks can’t safely be decoded as the new format (log_format.h, index.html).
That gives a clear format direction without repurposing the minute-3 bits. I haven’t changed the code; the CSV provenance/rating rules and exact anchor record still need to be settled before implementation. The solid red LED remains a separate issue, since the production path in the current source is intended to keep it off (main.cpp).