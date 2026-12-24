# Wireless PS2 Gamepad to BLE HID Bridge (nRF52840)

Firmware and reverse-engineered protocol documentation for converting a 2.4 GHz wireless PlayStation 2 clone gamepad into a standard **Bluetooth Low Energy (BLE) HID Gamepad** with **variable-speed PWM rumble** and **ultra-low-power deep sleep** using a **SuperMini / ProMicro nRF52840**.

---

## 1. Hardware Architecture & Wiring

### Electrical Interface (3-Wire Half-Duplex SPI Emulation)
Inside the gamepad, the main COB (Chip-on-Board) microcontroller communicates with an onboard 2.4 GHz radio transceiver (an nRF24L01-compatible clone) over a **3-wire half-duplex SPI bus**, where `MOSI` and `MISO` share a single bidirectional `DATA` trace.

To bridge this cleanly onto the nRF52840's 4-wire hardware `SPIS1` peripheral without bus contention:
* **MOSI (`P0.22`)** connects directly to the shared `DATA` line to sample all outgoing commands and payloads.
* **MISO (`P0.24`)** connects to the shared `DATA` line through a **`1 kΩ` series resistor** with GPIO configured in Standard Drive (`S0S1`), allowing the nRF52840 to drive ACK bytes during read phases while safely yielding when the gamepad drives the bus.

### Pinout Table

| Gamepad Signal | nRF52840 Pin | Peripheral Role | Notes |
| :--- | :--- | :--- | :--- |
| **`CS#`** | `P0.17` (Pin 17) | `SPIS1 CSN` | Active-low chip select; also armed as `SENSE_Low` wake pin in `SYSTEM OFF` |
| **`CLK`** | `P0.20` (Pin 20) | `SPIS1 SCK` | SPI Mode 0 (`CPOL = 0`, `CPHA = 0`), MSB first |
| **`DATA`** | `P0.22` (Pin 22) | `SPIS1 MOSI` | **Direct connection** to gamepad shared data line |
| **`DATA`** | `P0.24` (Pin 24) | `SPIS1 MISO` | Connected via **`1 kΩ` series resistor** |
| **`VCC` / `GND`** | `3V3` / `GND` | Power | Powered by 1000 mAh LiPo / 3.3V rail |

---

## 2. Reverse-Engineered 3-Wire SPI Protocol

The gamepad's COB MCU polls the emulated transceiver in SPI Mode 0 using nRF24L01-style command opcodes.

### Transaction Sequence
1. **Radio Initialization (`0x20`):**
    * Gamepad sends `0x20 0x0E` (`W_REGISTER CONFIG = 0x0E`).
    * Transceiver returns idle status `0x0E`.
2. **Payload Transmission (`0xA0`):**
    * Gamepad clocks out `0xA0` (`W_TX_PAYLOAD`) followed by a 7-byte payload (`rx_buf[1..7]`).
    * Firmware records the packet type (`rx_buf[1]`) and stages `STATUS = 0x60` (`RX_DR | TX_DS`) for the next status poll.
3. **Status Poll (`0x07`):**
    * Gamepad sends `0x07` (`NOP` / Read Status) and reads `0x60` on MISO.
    * Immediately upon seeing `0x07`, the `SPIS1` interrupt handler stages the 7-byte ACK payload into `tx_buf[1..7]` for the upcoming `0x61` read (`~3.75 µs` later).
4. **ACK Payload Read (`0x61`) & IRQ Clear (`0x27`):**
    * Gamepad sends `0x61` (`R_RX_PAYLOAD`) to clock out the 7-byte ACK response, followed by `0x27` to clear status flags.
    * Firmware resets `tx_buf[1] = 0x0E` for the next cycle.

---

## 3. Packet Formats & Commands

### A. Gamepad → Transceiver (`0xA0` Payloads)

#### 1. Pairing / Wake Sync Packet (`rx_buf[1] == 0x71` or `0x81`)
Sent continuously on boot or after waking from sleep until a valid receiver ID is returned:
* `rx_buf[0]`: `0xA0`
* `rx_buf[1]`: `0x71` (initial pairing) or `0x81` (reconnect sync)

#### 2. Active Controller State Packet (`rx_buf[1] ∈ {0x0F, 0x0E, 0x0D, 0x0B, 0x07}`)
Sent at ~60–125 Hz during active gameplay:

| Byte | Field | Description |
| :--- | :--- | :--- |
| `rx_buf[0]` | `0xA0` | SPI `W_TX_PAYLOAD` opcode |
| `rx_buf[1]` | `HDR / D-Pad` | Lower nibble is **active-low** D-Pad: `0x01` = Up, `0x02` = Right, `0x04` = Down, `0x08` = Left (`0x0F` = neutral) |
| `rx_buf[2]` | `BTN1` | **Active-low**: `0x01` = Select, `0x02` = Start, `0x04` = L3, `0x08` = R3, `0x10` = HOME, `0x20` = TURBO |
| `rx_buf[3]` | `BTN2` | **Active-low**: `0x01` = Square, `0x02` = Cross, `0x04` = Circle, `0x08` = Triangle, `0x10` = L1, `0x20` = R1, `0x40` = L2, `0x80` = R2 |
| `rx_buf[4]` | `RX` | Right Stick X (`0x00..0xFF`, center `0x80`) |
| `rx_buf[5]` | `RY` | Right Stick Y (`0x00..0xFF`, center `0x80`) |
| `rx_buf[6]` | `LX` | Left Stick X (`0x00..0xFF`, center `0x80`) |
| `rx_buf[7]` | `LY` | Left Stick Y (`0x00..0xFF`, center `0x80`) |

---

### B. Transceiver → Gamepad (`0x61` ACK Payloads)

Every 7-byte ACK payload (`tx_buf[1..7]`) consists of a **3-byte command/data header (`B0, B1, B2`)** followed by a **4-byte paired receiver ID (`0x91 0x6D 0x12 0x12`)**. Keeping the receiver ID bytes constant locks the gamepad's green connection LED solid.

| Mode / State | `B0` (`tx_buf[1]`) | `B1` (`tx_buf[2]`) | `B2` (`tx_buf[3]`) | `ID[0..3]` (`tx_buf[4..7]`) | Effect on Gamepad |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Pair / Sync Reply** | `0x72` | `0x00` | `0x00` | `91 6D 12 12` | Completes pairing (`< 100 ms`), turns green LED solid |
| **Keep-Alive (Motor OFF)** | `0x0F` | `0x00` | `0x00` | `91 6D 12 12` | Normal polling keep-alive |
| **Rumble PWM (Motor ON)** | `0x42` | `PWM` (`0xC0..0xFF`) | `PWM` (`0xC0..0xFF`) | `91 6D 12 12` | Spins vibration motor at variable PWM speed |
| **Rumble Stop** | `0x42` | `0x00` | `0x00` | `91 6D 12 12` | Stops motor cleanly (sent 4x before returning to `0x0F`) |

#### Protocol Discovery Notes
* **Motor Command Decoder:** The COB firmware treats any `B0` byte with **bit 6 (`0x40`) or bit 7 (`0x80`) set** (excluding `0x72` unpair) as a motor speed update—`0x42` matches the standard PlayStation 2 DualShock 2 Poll/Rumble command.
* **Variable PWM Speed:** Both `B1` and `B2` control motor duty cycle (`0xC0` = slow, `0xE0` = medium, `0xFF` = full speed, `0x00` = stop).
* **LED Behavior:** The Red LED is driven internally by the COB state machine during pairing and cannot be toggled via SPI command bytes.

---

## 4. BLE HID Descriptor & Button Mapping

The firmware exposes a custom `BLEHidGeneric` descriptor (`PS2 Wireless Gamepad`) containing:
* **Input Report (ID `1`, 7 bytes):** 16-bit button mask, 8-way D-Pad Hat Switch (`0..7`, `8` = null/center), and 4 signed 8-bit axes (`LX, LY, RX, RY` in `-127..+127` with a `±3` center deadzone).
* **Output Report (ID `2`, 4 bytes - USB HID PID):** Receives `Small/Weak` and `Large/Strong` motor magnitudes from **BlueRetro**, Windows, or Android and maps them onto the single PWM motor (`weak > 0` floored to `0xD8` to overcome static friction).

### Button Mapping (`BTN_GAMEPAD` / BlueRetro Sequential Order)
Buttons are mapped to match Linux/Android `BTN_GAMEPAD` and BlueRetro's generic HID parser out of the box (where bits `2` and `5` are reserved for `BTN_C` and `BTN_Z`):

| HID Bit | Button # | Standard Usage | PS2 Button |
| :---: | :---: | :--- | :--- |
| `0` | Button 1 | `BTN_A` (South) | **Cross (X)** |
| `1` | Button 2 | `BTN_B` (East) | **Circle** |
| `2` | Button 3 | `BTN_C` | *(Reserved / Unused)* |
| `3` | Button 4 | `BTN_X` (North) | **Square** |
| `4` | Button 5 | `BTN_Y` (West) | **Triangle** |
| `5` | Button 6 | `BTN_Z` | *(Reserved / Unused)* |
| `6` | Button 7 | `BTN_TL` | **L1** |
| `7` | Button 8 | `BTN_TR` | **R1** |
| `8` | Button 9 | `BTN_TL2` | **L2** |
| `9` | Button 10 | `BTN_TR2` | **R2** |
| `10` | Button 11 | `BTN_SELECT` | **Select** |
| `11` | Button 12 | `BTN_START` | **Start** |
| `12` | Button 13 | `BTN_MODE` | **HOME** (120 ms pulse on short press) |
| `13` | Button 14 | `BTN_THUMBL` | **L3** |
| `14` | Button 15 | `BTN_THUMBR` | **R3** |

---

## 5. Special Features & Power Management

* **`HOME` Button Dual Function:**
    * **Short Press (`< 600 ms`):** Emits a `120 ms` pulse on BLE Button 13 (`PS / BlueRetro Home`).
    * **Long Press (`≥ 600 ms`):** Toggles between **Analog Mode** (default) and **Digital PS1 Mode** (routes Left Thumbstick deflections `> ±60` onto the D-Pad Hat Switch and zeroes analog axes).
* **Hardware `TURBO` (`~15.1 Hz` Rapid-Fire):**
    * **Hold `TURBO` + Press Action/Shoulder Button:** Arms/disarms 15 Hz rapid-fire (`33 ms` ON / `33 ms` OFF) for that button.
    * **Tap `TURBO` Alone:** Clears all armed turbo buttons.
* **Deep Sleep (`~98.5 µA` Standby):**
    * When the gamepad's COB MCU enters idle sleep and stops clocking SPI for `5000 ms`, the nRF52840 disconnects BLE, disables `SPIS1` EasyDMA clocks, disconnects `MISO` input buffers, and enters `SYSTEM OFF` with `SENSE_Low` armed on `PIN_CSN` (`P0.17`).
    * Pressing **`START`** on the gamepad wakes its COB MCU, pulls `CS#` low, and wakes the nRF52840 via hardware reset in `< 2 ms`.
* **Debug Console (`#define DEBUG`):**
    * Enables USB Serial (`115200` baud) telemetry and disables `SYSTEM OFF`.
    * Send **`m`** over Serial to run a PWM motor speed ramp (`0xC0` Slow → `0xE0` Medium → `0xFF` Full → `0x00` Stop), or **`0`** to stop immediately.

