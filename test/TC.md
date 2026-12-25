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
  * *Expected:* Serial and `NRF_USBD` shut down immediately upon `VBUS` loss, and `SYSTEM OFF` (`~