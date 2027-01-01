## AI found:
1. High / Critical Issues
   SPIS1 tx_buf[0] framing & TXD staging risk: tx_buf is zero-initialized and the ISR only populates tx_buf[1..7], assuming the master’s first byte is always a dummy/opcode byte and tx_buf[1] lines up with STATUS / ACK byte 0. On SPIS EasyDMA, any CS# glitch or shorter/longer transfer shifts tx_buf alignment. Also, TASKS_RELEASE = 1 is issued unconditionally at the end of EVENTS_END—make sure rx_buf isn't still being read by loop() when packet_ready is cleared elsewhere.

BlueRetro BLE HID Output Report (Report ID 2) compatibility: Your descriptor uses PID usages (0x05, 0x0F, DC Enable Actuators, Magnitude) inside BLEHidGeneric. Many BLE HID stacks/hosts (including BlueRetro’s BLE HOGP parser) expect either standard Consumer/Gamepad rumble usages or a specific report length/write type, and blehid.setOutputReportCallback(RID_RUMBLE_OUT, ...) should be verified with actual BLE writes (not just Serial 'm', which only sets dbg_rumble_pwm and bypasses BLE).

Direct NRF_USBD->ENABLE = 0 teardown: Disabling USBD directly in enter_deep_sleep() (and on VBUS drop) without letting TinyUSB/Bluefruit shut down cleanly can cause wedged USB states when re-plugging. Also, if PIN_CSN (P0.17) is already low when SENSE_Low is armed, sd_power_system_off() will immediately reset-loop.

2. Concurrency & State Bugs
   Shared mutable state without barriers/atomics: ble_rumble_pwm is written in hid_rumble_output_cb() and loop() (watchdog) and read in the SPIS1 ISR; last_tx_type and motor_stop_reps live in ISR context. Use volatile consistently (or atomic/disable-IRQ brief snapshots for multi-byte reads) and keep tx_buf updates strictly bounded to len / MAXCNT.

Dead-zone / abs() type mismatch: In map_axis(), centered is int16_t (fine), and ble_connect_cb() / ble_disconnect_cb() toggle SPIS1 cleanly—just confirm enable_spis_bridge() cannot race with a pending EVENTS_END right after NVIC_ClearPendingIRQ().


## more AI:
1. High / Critical Bugs
   No-SPI boot deadlock (setup_spis() starts disabled): enable_spis_bridge() is only called inside ble_connect_cb(), and setup_spis() initializes last_spi_ms = millis() in loop(). If the gamepad wakes and polls before BLE connects, spi_activity sets last_spi_ms, which is fine—unless the host is already connected before the gamepad wakes, in which case disable_spis_bridge() was called on disconnect and ble_connect_cb() re-enables it. Still, if Bluefruit.connected() is false for 5s on battery, enter_deep_sleep() runs while advertising—fine for battery, just verify PIN_CSN isn't stuck low at sd_power_system_off().

TURBO clears on any tap, and prev_eligible_btns misses HOME pulse:

turbo_armed_mask is applied to effective_buttons after cur_eligible_btns is computed, so turbo won't self-trigger—good.

However, if ((effective_buttons & turbo_armed_mask) != 0) resets last_turbo_ms = now whenever the armed button is not in its ON half-period (!turbo_pulse_high), which still works because turbo_armed_mask stays set, but if prev_turbo_pressed was true and you release TURBO while holding a face button, turbo_combo_used prevents clearing—good. Watch out for RAW vs effective_buttons in the DBG_PRINTF / BLE send throttle: if a turbo button is armed, effective_buttons toggles every 33 ms, which triggers digital_changed and floods BLE reports at ~30 Hz even with no human input (usually fine, just worth knowing).

BLE inputReport() return value / queue drops: blehid.inputReport(RID_GAMEPAD_IN, &report, sizeof(report)) is not checked for false (TX queue full). Under fast TURBO + analog motion, dropped notifications can leave BlueRetro with stale button state.

Unthrottled DBG_PRINTF on every BLE send: In loop(), DBG_PRINTF("BLE ...") runs on every report when USB is plugged in. At 125 Hz, formatting + USB CDC writes can stall loop() and delay packet_ready consumption.

2. Medium / Subtle Issues
   HOME long-press vs BTN_MODE: When home_long_fired becomes true, you toggle digital_mode, and on release if (!home_long_fired) avoids firing the 120 ms pulse—good. Note that home_pulse_until is not cleared on INPUT_FAILSAFE_MS, so a 120 ms pulse can still finish after a brief SPI hiccup (usually harmless).

Interrupt-safe last_tx_type / motor_stop_reps: In SPIM1_SPIS1_..._IRQHandler, ble_rumble_pwm is read directly without a copy, which is okay for a single uint8_t on Cortex-M4, though motor_stop_reps is only mutated in the ISR (safe).

tx_buf alignment on 0x07 → 0x61: Still worth confirming on a logic analyzer that tx_buf[1] aligns with the master's STATUS read byte and tx_buf[1..7] aligns with 0x61 with zero off-by-one shift.

3. Minimal Fixes to Apply First
   Check inputReport() & retry once if busy: If blehid.inputReport(...) returns false, don't overwrite prev_* so the next loop() iteration retries the unsent state.

Gate BLE debug spam: Print [BLE ...] only on button/hat changes or once every ~100 ms during analog motion.

Verify BlueRetro rumble payload bytes: Confirm in hid_rumble_output_cb() whether BlueRetro writes [weak, strong, ...] or [report_id, ...] (Bluefruit strips the report ID for BLEHidGeneric callbacks, so data[0]/data[1] should be magnitudes—verify on hardware).