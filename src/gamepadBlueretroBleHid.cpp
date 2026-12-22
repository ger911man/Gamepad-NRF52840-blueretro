#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

// ============================================================================
// DEBUG CONFIGURATION
// ============================================================================
// Keep "#define DEBUG" enabled while testing over USB (prevents SYSTEM OFF from
// dropping the USB COM port). Comment it out for final battery operation!
#define DEBUG

#ifdef DEBUG
  #define DBG_BEGIN(baud)   Serial.begin(baud)
  #define DBG_PRINT(x)      Serial.print(x)
  #define DBG_PRINTLN(x)    Serial.println(x)
  #define DBG_PRINTF(...)   do { char _b[128]; snprintf(_b, sizeof(_b), __VA_ARGS__); Serial.println(_b); } while (0)
#else
  #define DBG_BEGIN(baud)   ((void)0)
  #define DBG_PRINT(x)      ((void)0)
  #define DBG_PRINTLN(x)    ((void)0)
  #define DBG_PRINTF(...)   ((void)0)
#endif

// ============================================================================
// HARDWARE PIN DEFINITIONS (SuperMini / ProMicro nRF52840)
// ============================================================================
#define PIN_EXT_VCC  13  // P0.13: HIGH keeps external 3.3V VCC rail powered
#define PIN_CSN      17  // ProMicro pin 017 -> Gamepad CS# (also SYSTEM OFF wake pin)
#define PIN_SCK      20  // ProMicro pin 020 -> Gamepad CLK
#define PIN_MOSI     22  // ProMicro pin 022 -> Gamepad MOSI (direct)
#define PIN_MISO     24  // ProMicro pin 024 -> Gamepad MOSI (via 1 kOhm resistor)

// ============================================================================
// POWER, MODE & TURBO CONFIGURATION
// ============================================================================
#define IDLE_SLEEP_TIMEOUT_MS    5000 // Enter SYSTEM OFF after 5s of no SPI traffic
#define DIGITAL_STICK_THRESHOLD  60   // Left stick deflection (0..127) for D-Pad in Digital Mode
#define TURBO_HALF_PERIOD_MS     33   // 33ms ON / 33ms OFF = ~15 Hz rapid-fire
#define TURBO_ELIGIBLE_MASK      0x00FFUL // Buttons 1..8 (Square, Cross, Circle, Triangle, L1, R1, L2, R2)

// ============================================================================
// BLE HID GAMEPAD OBJECT
// ============================================================================
BLEDis        bledis;
BLEHidGamepad blehid;

// ============================================================================
// DMA BUFFERS & SHARED STATE
// ============================================================================
static uint8_t rx_buf[32];
static uint8_t tx_buf[32];
static uint8_t last_pkt[32];

volatile bool     packet_ready = false;
volatile uint8_t  last_rx_len  = 0;
volatile uint8_t  last_tx_type = 0x71;
volatile bool     tx_done      = false;
volatile bool spi_activity = false;

// ============================================================================
// SPIS1 INTERRUPT HANDLER (Verified BLE + SPI Baseline)
// ============================================================================
extern "C" void SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler(void) {
  if (NRF_SPIS1->EVENTS_END) {
    NRF_SPIS1->EVENTS_END = 0;
    uint8_t len = NRF_SPIS1->RXD.AMOUNT;

    if (len > 0) {
      spi_activity = true;
      uint8_t cmd = rx_buf[0];

      if (cmd == 0x20 && len >= 2 && rx_buf[1] == 0x0E) {
        tx_done   = false;
        tx_buf[1] = 0x0E;
      } else if (cmd == 0xA0 && len >= 2) {
        last_tx_type = rx_buf[1];
        tx_done      = true;
        tx_buf[1]    = 0x60;

        if (!packet_ready) {
          memcpy(last_pkt, rx_buf, len);
          last_rx_len  = len;
          packet_ready = true;
        }
      } else if (cmd == 0x07 && tx_done) {
        if (last_tx_type != 0x71 && last_tx_type != 0x81) {
          tx_buf[1] = 0x0F;
          tx_buf[2] = 0x00;
          tx_buf[3] = 0x00;
          tx_buf[4] = 0x91;
          tx_buf[5] = 0x6D;
          tx_buf[6] = 0x12;
          tx_buf[7] = 0x12;
        } else {
          tx_buf[1] = 0x72;
          tx_buf[2] = 0x00;
          tx_buf[3] = 0x00;
          tx_buf[4] = 0x91;
          tx_buf[5] = 0x6D;
          tx_buf[6] = 0x12;
          tx_buf[7] = 0x12;
        }
      } else if (cmd == 0x61 || cmd == 0x27) {
        tx_done   = false;
        tx_buf[1] = 0x0E;
      }
    }

    NRF_SPIS1->RXD.PTR    = (uint32_t)rx_buf;
    NRF_SPIS1->RXD.MAXCNT = sizeof(rx_buf);
    NRF_SPIS1->TXD.PTR    = (uint32_t)tx_buf;
    NRF_SPIS1->TXD.MAXCNT = sizeof(tx_buf);
    NRF_SPIS1->TASKS_RELEASE = 1;
  }
}

void setup_spis() {
  memset(rx_buf, 0x00, sizeof(rx_buf));
  memset(tx_buf, 0x00, sizeof(tx_buf));
  tx_buf[1] = 0x0E;
  tx_buf[4] = 0x91;
  tx_buf[5] = 0x6D;
  tx_buf[6] = 0x12;
  tx_buf[7] = 0x12;

  NRF_P0->PIN_CNF[PIN_MISO] = (GPIO_PIN_CNF_DIR_Output  << GPIO_PIN_CNF_DIR_Pos) |
                              (GPIO_PIN_CNF_DRIVE_S0S1 << GPIO_PIN_CNF_DRIVE_Pos);

  NRF_SPIS1->ENABLE    = 0;
  NRF_SPIS1->PSEL.CSN  = PIN_CSN;
  NRF_SPIS1->PSEL.SCK  = PIN_SCK;
  NRF_SPIS1->PSEL.MOSI = PIN_MOSI;
  NRF_SPIS1->PSEL.MISO = PIN_MISO;

  NRF_SPIS1->CONFIG = (SPIS_CONFIG_ORDER_MsbFirst   << SPIS_CONFIG_ORDER_Pos) |
                      (SPIS_CONFIG_CPHA_Leading     << SPIS_CONFIG_CPHA_Pos)  |
                      (SPIS_CONFIG_CPOL_ActiveHigh  << SPIS_CONFIG_CPOL_Pos);

  NRF_SPIS1->DEF = 0x00;
  NRF_SPIS1->ORC = 0x00;

  NRF_SPIS1->RXD.PTR    = (uint32_t)rx_buf;
  NRF_SPIS1->RXD.MAXCNT = sizeof(rx_buf);
  NRF_SPIS1->TXD.PTR    = (uint32_t)tx_buf;
  NRF_SPIS1->TXD.MAXCNT = sizeof(tx_buf);

  NRF_SPIS1->INTENSET = SPIS_INTENSET_END_Msk;
  NVIC_SetPriority(SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn, 1);
  NVIC_EnableIRQ(SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn);

  NRF_SPIS1->ENABLE        = (SPIS_ENABLE_ENABLE_Enabled << SPIS_ENABLE_ENABLE_Pos);
  NRF_SPIS1->TASKS_RELEASE = 1;
}

// ============================================================================
// DEEP SLEEP (SYSTEM OFF) WITH WAKE-ON-CSN LOW
// ============================================================================
void enter_deep_sleep() {
#ifdef DEBUG
  static bool logged = false;
  if (!logged) {
    logged = true;
    DBG_PRINTLN("[SLEEP] Gamepad idle > 5s (SYSTEM OFF skipped while DEBUG is enabled)");
  }
  return;
#else
  Bluefruit.Advertising.stop();
  uint16_t conn_hdl = Bluefruit.connHandle();
  if (Bluefruit.connected(conn_hdl)) {
    Bluefruit.disconnect(conn_hdl);
    delay(30);
  }

  NVIC_DisableIRQ(SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn);
  NRF_SPIS1->ENABLE = 0;

  NRF_P0->PIN_CNF[PIN_MISO] = (GPIO_PIN_CNF_DIR_Input        << GPIO_PIN_CNF_DIR_Pos) |
                              (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos);

  // Arm PIN_CSN (P0.17) as SENSE_LOW wake trigger (pulled LOW when START wakes gamepad)
  NRF_P0->PIN_CNF[PIN_CSN] = (GPIO_PIN_CNF_DIR_Input      << GPIO_PIN_CNF_DIR_Pos) |
                             (GPIO_PIN_CNF_INPUT_Connect  << GPIO_PIN_CNF_INPUT_Pos) |
                             (GPIO_PIN_CNF_PULL_Pullup    << GPIO_PIN_CNF_PULL_Pos) |
                             (GPIO_PIN_CNF_SENSE_Low      << GPIO_PIN_CNF_SENSE_Pos);

  sd_power_system_off();
  while (1) { __WFE(); }
#endif
}

// ============================================================================
// BLE HID INITIALIZATION & ADVERTISING (BlueRetro Compatible)
// ============================================================================
void setup_ble() {
  Bluefruit.begin();
  Bluefruit.setTxPower(0);
  Bluefruit.setName("PS2 Wireless Gamepad");
  Bluefruit.autoConnLed(false);

  bledis.setManufacturer("Sony / PS2 BLE Bridge");
  bledis.setModel("DualShock 2 BLE");
  bledis.begin();

  blehid.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_GAMEPAD);
  Bluefruit.Advertising.addService(blehid);
  Bluefruit.ScanResponse.addName();

  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

// ============================================================================
// INPUT MAPPING HELPERS
// ============================================================================
uint8_t build_hat_from_dirs(bool up, bool right, bool down, bool left) {
  if (up && down)     { up = false; down = false; }
  if (left && right)  { left = false; right = false; }

  if (up && right)    return GAMEPAD_HAT_UP_RIGHT;
  if (up && left)     return GAMEPAD_HAT_UP_LEFT;
  if (down && right)  return GAMEPAD_HAT_DOWN_RIGHT;
  if (down && left)   return GAMEPAD_HAT_DOWN_LEFT;
  if (up)             return GAMEPAD_HAT_UP;
  if (right)          return GAMEPAD_HAT_RIGHT;
  if (down)           return GAMEPAD_HAT_DOWN;
  if (left)           return GAMEPAD_HAT_LEFT;
  return GAMEPAD_HAT_CENTERED;
}

int8_t map_axis(uint8_t raw) {
  int16_t centered = (int16_t)raw - 128;
  if (abs(centered) <= 3) return 0;
  if (centered < -127)    return -127;
  if (centered > 127)     return 127;
  return (int8_t)centered;
}

uint32_t map_buttons(uint8_t btn1, uint8_t btn2) {
  uint32_t mask = 0;

  if (!(btn2 & 0x01)) mask |= (1UL << 0);  // Button 1:  Square
  if (!(btn2 & 0x02)) mask |= (1UL << 1);  // Button 2:  Cross (X)
  if (!(btn2 & 0x04)) mask |= (1UL << 2);  // Button 3:  Circle
  if (!(btn2 & 0x08)) mask |= (1UL << 3);  // Button 4:  Triangle
  if (!(btn2 & 0x10)) mask |= (1UL << 4);  // Button 5:  L1
  if (!(btn2 & 0x20)) mask |= (1UL << 5);  // Button 6:  R1
  if (!(btn2 & 0x40)) mask |= (1UL << 6);  // Button 7:  L2
  if (!(btn2 & 0x80)) mask |= (1UL << 7);  // Button 8:  R2

  if (!(btn1 & 0x01)) mask |= (1UL << 8);  // Button 9:  Select
  if (!(btn1 & 0x02)) mask |= (1UL << 9);  // Button 10: Start
  if (!(btn1 & 0x04)) mask |= (1UL << 10); // Button 11: L3
  if (!(btn1 & 0x08)) mask |= (1UL << 11); // Button 12: R3
  if (!(btn1 & 0x10)) mask |= (1UL << 12); // Button 13: HOME (PS / Guide)

  return mask;
}

// ============================================================================
// MAIN SETUP & LOOP
// ============================================================================
void setup() {
  DBG_BEGIN(115200);
  setup_ble();
  setup_spis();
  DBG_PRINTLN("PS2 BLE Gamepad Ready! [HOME short]=PS Home | [HOME hold]=Dig/Ana | [TURBO]=Rapid");
}

void loop() {
  static uint8_t  raw_hdr       = 0x0F;
  static uint32_t raw_buttons   = 0;
  static int8_t   raw_lx        = 0;
  static int8_t   raw_ly        = 0;
  static int8_t   raw_rx        = 0;
  static int8_t   raw_ry        = 0;

  static bool     digital_mode       = false;
  static bool     prev_home_pressed  = false;
  static uint32_t home_down_ms       = 0;
  static bool     home_long_fired    = false;
  static uint32_t home_pulse_until   = 0;

  static bool     prev_turbo_pressed = false;
  static bool     turbo_combo_used   = false;
  static uint32_t prev_eligible_btns = 0;
  static uint32_t turbo_armed_mask   = 0;
  static bool     turbo_pulse_high   = true;
  static uint32_t last_turbo_ms      = 0;

  static uint8_t  prev_hat      = GAMEPAD_HAT_CENTERED;
  static uint32_t prev_buttons  = 0;
  static int8_t   prev_lx       = 0;
  static int8_t   prev_ly       = 0;
  static int8_t   prev_rx       = 0;
  static int8_t   prev_ry       = 0;

  static uint32_t last_spi_ms = millis();
  if (spi_activity) {
    spi_activity = false;
    last_spi_ms  = millis();
  }
  if ((millis() - last_spi_ms) >= IDLE_SLEEP_TIMEOUT_MS) {
    enter_deep_sleep();
  }

  if (packet_ready) {
    uint8_t len = last_rx_len;
    uint8_t buf[32];
    memcpy(buf, last_pkt, len);
    packet_ready = false;

    if (buf[0] == 0xA0 && len >= 8 && buf[1] != 0x71 && buf[1] != 0x81) {
      raw_hdr     = buf[1];
      raw_buttons = map_buttons(buf[2], buf[3]);
      raw_rx      = map_axis(buf[4]);
      raw_ry      = map_axis(buf[5]);
      raw_lx      = map_axis(buf[6]);
      raw_ly      = map_axis(buf[7]);

      // 1. HOME button:
      //    - Hold >= 600ms -> Toggle Analog / Digital PS1 mode
      //    - Short press (< 600ms) -> Send 120ms BLE Button 13 (PS3 / BlueRetro Home)
      bool home_pressed = !(buf[2] & 0x10);
      if (home_pressed) {
        if (!prev_home_pressed) {
          home_down_ms    = millis();
          home_long_fired = false;
        } else if (!home_long_fired && (millis() - home_down_ms >= 600)) {
          home_long_fired = true;
          digital_mode    = !digital_mode;
          DBG_PRINTF("[MODE] Switched to %s", digital_mode ? "DIGITAL (Left Stick -> D-Pad)" : "ANALOG (DualShock)");
        }
      } else if (prev_home_pressed && !home_long_fired) {
        home_pulse_until = millis() + 120;
      }
      prev_home_pressed = home_pressed;

      // 2. TURBO button:
      bool     turbo_pressed     = !(buf[2] & 0x20);
      uint32_t cur_eligible_btns = raw_buttons & TURBO_ELIGIBLE_MASK;
      uint32_t newly_pressed     = cur_eligible_btns & ~prev_eligible_btns;

      if (turbo_pressed) {
        if (!prev_turbo_pressed) {
          turbo_combo_used = false;
        }
        if (newly_pressed != 0) {
          turbo_armed_mask ^= newly_pressed;
          turbo_combo_used  = true;
          DBG_PRINTF("[TURBO] Armed mask: 0x%02lX", (unsigned long)turbo_armed_mask);
        }
      } else if (prev_turbo_pressed && !turbo_combo_used && turbo_armed_mask != 0) {
        turbo_armed_mask = 0;
        DBG_PRINTLN("[TURBO] All cleared");
      }
      prev_turbo_pressed = turbo_pressed;
      prev_eligible_btns = cur_eligible_btns;
    }
  }

  uint32_t now = millis();

  uint32_t effective_buttons = raw_buttons & ~(1UL << 12);
  if (now < home_pulse_until) {
    effective_buttons |= (1UL << 12);
  }

  if ((effective_buttons & turbo_armed_mask) != 0) {
    if (now - last_turbo_ms >= TURBO_HALF_PERIOD_MS) {
      last_turbo_ms    = now;
      turbo_pulse_high = !turbo_pulse_high;
    }
  } else {
    turbo_pulse_high = true;
    last_turbo_ms    = now;
  }

  if (!turbo_pulse_high) {
    effective_buttons &= ~turbo_armed_mask;
  }

  bool dpad_up    = !(raw_hdr & 0x01);
  bool dpad_right = !(raw_hdr & 0x02);
  bool dpad_down  = !(raw_hdr & 0x04);
  bool dpad_left  = !(raw_hdr & 0x08);

  int8_t out_lx = raw_lx;
  int8_t out_ly = raw_ly;
  int8_t out_rx = raw_rx;
  int8_t out_ry = raw_ry;

  if (digital_mode) {
    if (raw_ly < -DIGITAL_STICK_THRESHOLD) dpad_up    = true;
    if (raw_ly >  DIGITAL_STICK_THRESHOLD) dpad_down  = true;
    if (raw_lx < -DIGITAL_STICK_THRESHOLD) dpad_left  = true;
    if (raw_lx >  DIGITAL_STICK_THRESHOLD) dpad_right = true;

    out_lx = 0;
    out_ly = 0;
    out_rx = 0;
    out_ry = 0;
  }

  uint8_t out_hat = build_hat_from_dirs(dpad_up, dpad_right, dpad_down, dpad_left);

  if (out_hat != prev_hat || effective_buttons != prev_buttons ||
      out_lx != prev_lx || out_ly != prev_ly ||
      out_rx != prev_rx || out_ry != prev_ry) {
    prev_hat     = out_hat;
    prev_buttons = effective_buttons;
    prev_lx      = out_lx;
    prev_ly      = out_ly;
    prev_rx      = out_rx;
    prev_ry      = out_ry;

    if (Bluefruit.connected()) {
      hid_gamepad_report_t report = {};
      report.x       = out_lx;
      report.y       = out_ly;
      report.z       = out_rx;
      report.rz      = out_ry;
      report.hat     = out_hat;
      report.buttons = effective_buttons;
      blehid.report(&report);
    }

    DBG_PRINTF("BLE [%s] -> HAT:%u | BTN:0x%04lX | LX:%4d LY:%4d RX:%4d RY:%4d",
               digital_mode ? "DIG" : "ANA",
               out_hat, (unsigned long)effective_buttons, out_lx, out_ly, out_rx, out_ry);
  }
}
