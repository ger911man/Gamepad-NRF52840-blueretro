## Test Cases

### 1. Boot, Sync & BLE Pairing
* **TC-01 (Fast Sync):** Power on the gamepad and press `START`.
    * *Expected:* Gamepad green LED switches from blinking to solid within `< 100 ms`.
* **TC-02 (BLE Discovery & Reconnect):** Pair `PS2 Wireless Gamepad` with BlueRetro / Windows / Android, then power-cycle the gamepad.
    * *Expected:* Automatically reconnects without requiring re-pairing.

### 2. Core Controls & Mapping
* **TC-03 (Face & Shoulder Buttons):** Press `Cross`, `Circle`, `Square`, `Triangle`, `L1`, `R1`, `L2`, `R2`, `Select`, `Start`, `L3`, `R3`.
    * *Expected:* Maps 1-to-1 to BlueRetro/Android `BTN_GAMEPAD` slots (`1, 2, 4, 5, 7, 8, 9, 10, 11, 12, 14, 15`).
* **TC-04 (8-Way D-Pad Hat):** Press all 4 cardinal directions and 4 diagonals on the D-Pad.
    * *Expected:* Reports Hat Switch `0..7` (`N..NW`) and snaps cleanly back to `8` (Center) when released.
* **TC-05 (Analog Sticks & Deadzone):** Move both thumbsticks to full deflection and release to center.
    * *Expected:* Reports `-127..+127` across `X, Y, Z, Rz` and returns to `0` at rest with zero drift (`±3` deadzone).

### 3. Special Features (`HOME` & `TURBO`)
* **TC-06 (`HOME` Short Press):** Tap `HOME` (`< 600 ms`).
    * *Expected:* Triggers a `120 ms` pulse on Button 13 (`PS / BlueRetro Home` menu).
* **TC-07 (`HOME` Long Press — Analog/Digital Toggle):** Hold `HOME` for `≥ 600 ms`, then move the Left Stick.
    * *Expected:* Switches to Digital PS1 Mode (`X/Y/Z/Rz` stay `0`, Left Stick deflections `> ±60` drive D-Pad Hat `0..7`). Holding `HOME` `≥ 600 ms` again restores Analog Mode.
* **TC-08 (`TURBO` Rapid-Fire):** Hold `TURBO` + press `Cross`, then hold `Cross`.
    * *Expected:* `Cross` toggles at `~15 Hz`. Tapping `TURBO` alone clears rapid-fire.

### 4. Vibration / Rumble (PWM)
* **TC-09 (Serial PWM Ramp — `#define DEBUG`):** Send `m` over USB Serial (`115200` baud).
    * *Expected:* Motor spins up in 3 distinct steps (`0xC0` Slow → `0xE0` Medium → `0xFF` Full) and stops (`0x00`).
* **TC-10 (In-Game BLE Rumble):** Trigger light and heavy vibration events in a game on BlueRetro or PC.
    * *Expected:* Motor vibrates proportionally to HID Output Report ID `2` intensity and stops cleanly when the event ends or if BLE disconnects.

### 5. Deep Sleep & Wake-on-`START` (`#define DEBUG` Disabled)
* **TC-11 (`SYSTEM OFF` Entry):** Leave the gamepad untouched until its COB MCU enters idle sleep.
    * *Expected:* `5 seconds` after SPI polling stops, nRF52840 disconnects BLE and enters `SYSTEM OFF` (`~98.5 µA` total standby draw).
* **TC-12 (Instant Wake):** Press `START` from deep sleep.
    * *Expected:* `CS#` low wakes nRF52840 in `< 2 ms`, green LED locks solid, and BLE reconnects automatically.

### 6. Fail-Safe & Edge-Case Guards
* **TC-13 (Rumble Safety Watchdog):** Trigger a continuous BLE rumble report (`PWM > 0`) without sending a stop report.
  * *Expected:* Motor automatically stops after `2000 ms` (`RUMBLE_TIMEOUT_MS`), or immediately if BLE disconnects.
* **TC-14 (Stuck-Input Neutral Fail-Safe):** Hold a button or thumbstick deflection until the gamepad's COB MCU enters sleep (or temporarily interrupt SPI frames).
  * *Expected:* Within `150 ms` (`INPUT_FAILSAFE_MS`) of active SPI frames stopping, BLE HID reports reset cleanly to neutral (`buttons = 0`, `hat = 8`, `axes = 0`).
* **TC-15 (Sleep-While-Rumbling Flush):** Trigger active rumble and allow the gamepad to hit idle timeout.
  * *Expected:* `enter_deep_sleep()` clears PWM and flushes stop packets for `20 ms` before disabling `SPIS1`, ensuring the motor never stays spinning in `SYSTEM OFF`.
* **TC-16 (Dynamic USB VBUS Power Management):** Boot with `#define DEBUG` enabled and a USB cable connected, then unplug the USB cable mid-session.
  * *Expected:* Serial and `NRF_USBD` shut down immediately upon `VBUS` loss, and `SYSTEM OFF`

### 7. BLE Disconnect LED & SPIS1 Pause/Resume Bridge
* **TC-17 (Cold Boot Before BLE Connection):** Power on the gamepad with BLE Bluetooth disabled on PC/BlueRetro (or out of range).
  * *Expected:* Gamepad LED immediately blinks (searching/disconnected) because `SPIS1` is paused at boot; after ~15–20 s the gamepad COB sleeps, and 5 s later the nRF52840 enters `SYSTEM OFF` (`~98.5 µA`).
* **TC-18 (Wake from Deep Sleep While BLE Host Is Waiting):** With PC/BlueRetro BLE scanning/ready, press `START` on the sleeping gamepad.
  * *Expected:* nRF52840 wakes in `< 2 ms`, connects over BLE, enables `SPIS1`, and the gamepad LED transitions from blinking to **solid** within `< 100 ms` of BLE connection.
* **TC-19 (Mid-Session BLE Host Disconnect):** While connected and actively pressing buttons/sticks on PC or BlueRetro, turn off Bluetooth on the PC (or power off BlueRetro).
  * *Expected:* Within `< 1 s` of BLE link drop, the gamepad LED **immediately starts blinking** (indicating disconnected state), and all inputs stop.
* **TC-20 (Mid-Session BLE Reconnect Without Power-Cycling Gamepad):** Immediately after **TC-19** (while the gamepad LED is still blinking within its 15–20 s awake window), turn Bluetooth back on / power BlueRetro back on.
  * *Expected:* BLE reconnects automatically, `enable_spis_bridge()` re-arms `SPIS1`, the gamepad LED locks **solid**, and all buttons/sticks respond immediately with zero stuck inputs.
* **TC-21 (Disconnect While Rumble Motor Is Actively Spinning):** Trigger continuous rumble (`PWM > 0`) in a game or test tool, then turn off Bluetooth on the host mid-rumble.
  * *Expected:* Motor stops immediately (`ble_rumble_pwm = 0x00`, `SPIS1` disabled) and the gamepad LED starts blinking—motor does **not** stay stuck spinning.
* **TC-22 (Repeated Connect/Disconnect Stress Cycle — 5x):** Toggle Bluetooth OFF → ON 5 times in a row while keeping the gamepad awake (tapping a button every few seconds).
  * *Expected:* Every disconnect triggers immediate LED blinking, and every reconnect locks the LED solid and restores normal `125 Hz` input + rumble without hanging `SPIS1` EasyDMA.
