// One-key BLE HID keyboard test for a Pro Micro style nRF52840 board.
// Wiring: a button between pin D2 (P0.17) and GND. Internal pull-up is used.
// Pressing the button sends ESC to the paired PC/Android.

#include <Arduino.h>
#include <bluefruit.h>
#include "nrf_gpio.h"

// Raw nRF pin number (from the board pinout), not the Arduino pin number.
static constexpr uint32_t PIN_KEY = NRF_GPIO_PIN_MAP(0, 17);  // D2 = P0.17
static constexpr uint32_t DEBOUNCE_MS = 20;

BLEDis bledis;
BLEHidAdafruit blehid;

static bool lastStable = false;   // false = released, true = pressed
static bool lastRaw = false;
static uint32_t lastChange = 0;

static void startAdvertising() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_KEYBOARD);
  Bluefruit.Advertising.addService(blehid);
  Bluefruit.Advertising.addName();

  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);  // units of 0.625 ms
  Bluefruit.Advertising.setFastTimeout(30);    // seconds in fast mode
  Bluefruit.Advertising.start(0);              // 0 = advertise forever
}

void setup() {
  nrf_gpio_cfg_input(PIN_KEY, NRF_GPIO_PIN_PULLUP);

  Bluefruit.begin();
  Bluefruit.setTxPower(0);
  Bluefruit.setName("nRF one-key");

  bledis.setManufacturer("DIY");
  bledis.setModel("nRF52840 one-key");
  bledis.begin();

  blehid.begin();
  startAdvertising();
}

void loop() {
  const bool raw = (nrf_gpio_pin_read(PIN_KEY) == 0);  // active low

  if (raw != lastRaw) {
    lastRaw = raw;
    lastChange = millis();
  }

  if ((millis() - lastChange) >= DEBOUNCE_MS && raw != lastStable) {
    lastStable = raw;
    if (Bluefruit.connected()) {
      if (lastStable) {
        uint8_t keycodes[6] = {HID_KEY_GUI_LEFT , 0, 0, 0, 0, 0};
        blehid.keyboardReport(0, keycodes);
      } else {
        blehid.keyRelease();
      }
    }
  }

  delay(2);
}
