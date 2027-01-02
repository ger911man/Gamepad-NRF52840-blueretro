#include <bluefruit.h>
#include <nrf_gpio.h>

// Onboard blue/red status LED on Pro Micro nRF52840 / Nice!Nano is P0.15 (active HIGH)
// (If your clone's onboard LED is active LOW, flip LED_ON = 0 and LED_OFF = 1)
const uint8_t PIN_LED = 31; // P0.31
const uint8_t LED_ON  = 1;
const uint8_t LED_OFF = 0;

// Deep sleep timeouts (in milliseconds)
const uint32_t SLEEP_DISCONNECTED_MS = 2UL * 60UL * 1000UL;  // 2 min if not connected
const uint32_t SLEEP_IDLE_CONN_MS    = 10UL * 60UL * 1000UL; // 10 min idle while connected

// Pure 16-Button + 8-Way Hat Switch BLE Gamepad Descriptor (0 Axes)
uint8_t const desc_16btn_gamepad[] = {
  0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
  0x09, 0x05,        // Usage (Game Pad)
  0xA1, 0x01,        // Collection (Application)
  0x85, 0x01,        //   Report ID (1)
  // D-Pad Hat Switch (1 byte)
  0x05, 0x01,        //   Usage Page (Generic Desktop Ctrls)
  0x09, 0x39,        //   Usage (Hat switch)
  0x15, 0x01,        //   Logical Minimum (1)
  0x25, 0x08,        //   Logical Maximum (8)
  0x35, 0x00,        //   Physical Minimum (0)
  0x46, 0x3B, 0x01,  //   Physical Maximum (315)
  0x65, 0x14,        //   Unit (Eng Rot: Angular Pos)
  0x75, 0x08,        //   Report Size (8)
  0x95, 0x01,        //   Report Count (1)
  0x81, 0x42,        //   Input (Data,Var,Abs,Null State)
  // 16 Digital Buttons (2 bytes)
  0x05, 0x09,        //   Usage Page (Button)
  0x19, 0x01,        //   Usage Minimum (0x01)
  0x29, 0x10,        //   Usage Maximum (0x10)
  0x15, 0x00,        //   Logical Minimum (0)
  0x25, 0x01,        //   Logical Maximum (1)
  0x75, 0x01,        //   Report Size (1)
  0x95, 0x10,        //   Report Count (16)
  0x81, 0x02,        //   Input (Data,Var,Abs)
  0xC0               // End Collection
};

class BLE16BtnGamepad : public BLEHidGeneric {
public:
  BLE16BtnGamepad() : BLEHidGeneric(1, 0, 0) {}

  err_t begin() {
    uint16_t input_len[] = { 3 };
    setReportLen(input_len, NULL, NULL);
    setReportMap(desc_16btn_gamepad, sizeof(desc_16btn_gamepad));
    return BLEHidGeneric::begin();
  }

  bool sendReport(uint8_t hat, uint16_t buttons) {
    uint8_t report[3] = {
      hat,
      (uint8_t)(buttons & 0xFF),
      (uint8_t)((buttons >> 8) & 0xFF)
    };
    return inputReport(1, report, sizeof(report));
  }
};

BLEDis bledis;
BLE16BtnGamepad blepad;

// True nRF52840 hardware pin numbers: P0.x = x (0..31), P1.x = 32 + x (32..47)
const uint8_t PIN_UP     = 6;   // P0.06 (Silkscreen: TX0)
const uint8_t PIN_DOWN   = 8;   // P0.08 (Silkscreen: RX1)
const uint8_t PIN_LEFT   = 17;  // P0.17 (Silkscreen: 2)
const uint8_t PIN_RIGHT  = 20;  // P0.20 (Silkscreen: 3)

const uint8_t PIN_CROSS  = 22;  // P0.22 (Silkscreen: 4)  -> Button 1 (PS1 Cross)
const uint8_t PIN_CIRCLE = 24;  // P0.24 (Silkscreen: 5)  -> Button 2 (PS1 Circle)
const uint8_t PIN_SQUARE = 32;  // P1.00 (Silkscreen: 6)  -> Button 4 (PS1 Square)
const uint8_t PIN_TRI    = 11;  // P0.11 (Silkscreen: 7)  -> Button 5 (PS1 Triangle)
const uint8_t PIN_R1     = 38;  // P1.04 (Silkscreen: 8)  -> Button 7 (PS1 R1)
const uint8_t PIN_R2     = 36;  // P1.06 (Silkscreen: 9)  -> Button 9 (PS1 R2)
const uint8_t PIN_L1     = 29;  // P0.02 (Silkscreen: A1) -> Button 8 (PS1 L1)
const uint8_t PIN_L2     = 2 ;  // P0.29 (Silkscreen: A2) -> Button 10 (PS1 L2)
const uint8_t PIN_SELECT = 43;  // P1.11 (Silkscreen: 14) -> Button 11 (Select)
const uint8_t PIN_START  = 45;  // P1.13 (Silkscreen: 15) -> Button 12 (Start)
const uint8_t PIN_HOME   = 47;  // P1.15 (Silkscreen: A0) -> Button 13 (PS / Home)

const uint8_t allPins[] = {
  PIN_UP, PIN_DOWN, PIN_LEFT, PIN_RIGHT,
  PIN_CROSS, PIN_CIRCLE, PIN_SQUARE, PIN_TRI,
  PIN_L1, PIN_R1, PIN_L2, PIN_R2,
  PIN_SELECT, PIN_START, PIN_HOME
};

uint16_t lastButtons = 0xFFFF;
uint8_t lastHat = 0xFF;
uint32_t lastActivityMs = 0;
uint32_t lastBlinkMs = 0;
bool ledState = false;

inline bool isPressed(uint8_t pin) {
  return nrf_gpio_pin_read(pin) == 0;
}

void enterDeepSleep() {
  // Turn LED completely off
  nrf_gpio_pin_write(PIN_LED, LED_OFF);

  // Wait until no buttons are currently held down so it doesn't wake immediately
  bool anyHeld = true;
  while (anyHeld) {
    anyHeld = false;
    for (uint8_t p : allPins) {
      if (isPressed(p)) {
        anyHeld = true;
        break;
      }
    }
    delay(20);
  }

  // Enable LOW-level sense wake-up on all 15 button pins
  for (uint8_t p : allPins) {
    nrf_gpio_cfg_sense_input(p, NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
  }

  // Enter System OFF deep sleep (~2 uA); any button press resets & wakes board
  sd_power_system_off();
}

void updateStatusLed(bool connected, uint32_t now) {
  if (connected) {
    if (!ledState) {
      ledState = true;
      nrf_gpio_pin_write(PIN_LED, LED_ON);
    }
  } else {
    // Blinks for = 30 ms every 530 ms
    if (ledState) {
      if (now - lastBlinkMs >= 30) {
        lastBlinkMs = now;
        ledState = !ledState;
        nrf_gpio_pin_write(PIN_LED,  LED_OFF);
      }
    } else {
      if (now - lastBlinkMs >= 500) {
        lastBlinkMs = now;
        ledState = !ledState;
        nrf_gpio_pin_write(PIN_LED,  LED_ON);
      }
    }
  }
}

void startAdv() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_GAMEPAD);
  Bluefruit.Advertising.addService(blepad);
  Bluefruit.Advertising.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

void setup() {
  nrf_gpio_cfg_output(PIN_LED);
  nrf_gpio_pin_write(PIN_LED, LED_OFF);

  for (uint8_t p : allPins) {
    nrf_gpio_cfg_input(p, NRF_GPIO_PIN_PULLUP);
  }

  // Disable onboard external 3.3V boost/LDO if present on Nice!Nano clones (P0.13)
  // to save battery if unused (safe to leave commented unless using VCC pin)
  // nrf_gpio_cfg_output(13);
  // nrf_gpio_pin_write(13, 0);

  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("ProMicro_PS1_16B");

  bledis.setManufacturer("DIY");
  bledis.setModel("PS1 16-Btn BLE Gamepad");
  bledis.begin();

  blepad.begin();
  startAdv();

  lastActivityMs = millis();
}

uint8_t readHat() {
  bool u = isPressed(PIN_UP);
  bool d = isPressed(PIN_DOWN);
  bool l = isPressed(PIN_LEFT);
  bool r = isPressed(PIN_RIGHT);

  if (u && r) return 2;
  if (d && r) return 4;
  if (d && l) return 6;
  if (u && l) return 8;
  if (u)      return 1;
  if (d)      return 5;
  if (l)      return 7;
  if (r)      return 3;
  return 0;
}

const uint32_t POWEROFF_HOLD_MS = 1500; // Hold L1+R1+L2+R2+Start+Select for 1.5 s
uint32_t comboStartMs = 0;

void checkPowerOffCombo(uint32_t now) {
  bool comboHeld = isPressed(PIN_L1) && isPressed(PIN_R1) &&
                   isPressed(PIN_L2) && isPressed(PIN_R2) &&
                   isPressed(PIN_START) && isPressed(PIN_SELECT);

  if (comboHeld) {
    if (comboStartMs == 0) {
      comboStartMs = now;
    } else if (now - comboStartMs >= POWEROFF_HOLD_MS) {
      // Quick 2-blink confirmation before sleeping
      for (int i = 0; i < 2; i++) {
        nrf_gpio_pin_write(PIN_LED, LED_OFF);
        delay(80);
        nrf_gpio_pin_write(PIN_LED, LED_ON);
        delay(80);
      }
      enterDeepSleep(); // Waits for release, turns LED off, enters ~2 uA System OFF
    }
  } else {
    comboStartMs = 0;
  }
}

void loop() {
  uint32_t now = millis();
  bool connected = Bluefruit.connected();

  updateStatusLed(connected, now);
  checkPowerOffCombo(now);

  if (!connected) {
    // Allow any button press while disconnected to reset the 2-min sleep timer
    for (uint8_t p : allPins) {
      if (isPressed(p)) {
        lastActivityMs = now;
        break;
      }
    }
    if (now - lastActivityMs >= SLEEP_DISCONNECTED_MS) {
      enterDeepSleep();
    }
    delay(10);
    return;
  }

  uint16_t btns = 0;
  if (isPressed(PIN_CROSS))  btns |= (1U << 0);  // Button 1
  if (isPressed(PIN_CIRCLE)) btns |= (1U << 1);  // Button 2
  if (isPressed(PIN_SQUARE)) btns |= (1U << 3);  // Button 4
  if (isPressed(PIN_TRI))    btns |= (1U << 4);  // Button 5
  if (isPressed(PIN_L1))     btns |= (1U << 6);  // Button 7
  if (isPressed(PIN_R1))     btns |= (1U << 7);  // Button 8
  if (isPressed(PIN_L2))     btns |= (1U << 8);  // Button 9
  if (isPressed(PIN_R2))     btns |= (1U << 9);  // Button 10
  if (isPressed(PIN_SELECT)) btns |= (1U << 10); // Button 11
  if (isPressed(PIN_START))  btns |= (1U << 11); // Button 12
  if (isPressed(PIN_HOME))   btns |= (1U << 12); // Button 13

  uint8_t hat = readHat();

  if (btns != lastButtons || hat != lastHat) {
    blepad.sendReport(hat, btns);
    lastButtons = btns;
    lastHat = hat;
    lastActivityMs = now;
  } else if (btns != 0 || hat != 0) {
    // Keep awake while any button is held down
    lastActivityMs = now;
  }

  if (now - lastActivityMs >= SLEEP_IDLE_CONN_MS) {
    enterDeepSleep();
  }

  delay(4);
}
