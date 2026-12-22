#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>

// ============================================================================
// DEBUG CONFIGURATION
// ============================================================================
// Keep "#define DEBUG" enabled while testing over USB (enables Serial logs and
// the [m] PWM motor speed test, and skips SYSTEM OFF so COM port stays open).
// Comment out "#define DEBUG" before final untethered battery operation!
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
#define PIN_CSN      17  // ProMicro pin 017 -> Gamepad CS# (also SYSTEM OFF wake pin)
#define PIN_SCK      20  // ProMicro pin 020 -> Gamepad CLK
#define PIN_MOSI     22  // ProMicro pin 022 -> Gamepad MOSI (direct)
#define PIN_MISO     24  // ProMicro pin 024 -> Gamepad MOSI (via 1 kOhm resistor)

// ============================================================================
// POWER, MODE & TURBO CONFIGURATION
// ============================================================================
#define IDLE_SLEEP_TIMEOUT_MS    5000     // Enter SYSTEM OFF after 5s of no SPI traffic
#define DIGITAL_STICK_THRESHOLD  60       // Left stick deflection (0..127) for D-Pad in Digital Mode
#define TURBO_HALF_PERIOD_MS     33       // 33ms ON / 33ms OFF = ~15 Hz rapid-fire
#define TURBO_ELIGIBLE_MASK      0x00FFUL // Buttons 1..8 (Square, Cross, Circle, Triangle, L1, R1, L2, R2)

// ============================================================================
// CUSTOM BLE HID REPORT DESCRIPTOR (Gamepad Input + PID Rumble Output)
// ============================================================================
// Report ID 1 (Input, 7 bytes):
//   Byte 0..1 : 16 Buttons (LSB first)
//   Byte 2    : D-Pad Hat Switch (0..7 = N..NW, 8 = Center)
//   Byte 3..6 : X (LX), Y (LY), Z (RX), Rz (RY) [-127..+127]
// Report ID 2 (Output, 4 bytes - Standard BLE HID Rumble / PID Magnitude):
//   Byte 0    : Small / Weak Motor Magnitude (0..255)
//   Byte 1    : Large / Strong Motor Magnitude (0..255)
//   Byte 2    : Duration (0..255)
//   Byte 3    : Loop Count (0..255)
enum {
  RID_GAMEPAD_IN  = 1,
  RID_RUMBLE_OUT  = 2
};

const uint8_t desc_hid_gamepad_rumble[] = {
  0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
  0x09, 0x05,        // Usage (Game Pad)
  0xA1, 0x01,        // Collection (Application)

  // --- Input Report (Report ID 1) ---
  0x85, RID_GAMEPAD_IN,

  // 16 Buttons (2 bytes)
  0x05, 0x09,        //   Usage Page (Button)
  0x19, 0x01,        //   Usage Minimum (0x01)
  0x29, 0x10,        //   Usage Maximum (0x10)
  0x15, 0x00,        //   Logical Minimum (0)
  0x25, 0x01,        //   Logical Maximum (1)
  0x75, 0x01,        //   Report Size (1)
  0x95, 0x10,        //   Report Count (16)
  0x81, 0x02,        //   Input (Data,Var,Abs)

  // 8-Way Hat Switch + 4-bit padding (1 byte)
  0x05, 0x01,        //   Usage Page (Generic Desktop Ctrls)
  0x09, 0x39,        //   Usage (Hat switch)
  0x15, 0x00,        //   Logical Minimum (0)
  0x25, 0x07,        //   Logical Maximum (7)
  0x35, 0x00,        //   Physical Minimum (0)
  0x46, 0x3B, 0x01,  //   Physical Maximum (315)
  0x65, 0x14,        //   Unit (System: English Rotation, Length: Centimeter)
  0x75, 0x04,        //   Report Size (4)
  0x95, 0x01,        //   Report Count (1)
  0x81, 0x42,        //   Input (Data,Var,Abs,Null)
  0x75, 0x04,        //   Report Size (4) - Padding
  0x95, 0x01,        //   Report Count (1)
  0x81, 0x03,        //   Input (Const,Var,Abs)

  // 4 Analog Axes: X (LX), Y (LY), Z (RX), Rz (RY) (4 bytes)
  0x09, 0x30,        //   Usage (X)
  0x09, 0x31,        //   Usage (Y)
  0x09, 0x32,        //   Usage (Z)
  0x09, 0x35,        //   Usage (Rz)
  0x15, 0x81,        //   Logical Minimum (-127)
  0x25, 0x7F,        //   Logical Maximum (127)
  0x75, 0x08,        //   Report Size (8)
  0x95, 0x04,        //   Report Count (4)
  0x81, 0x02,        //   Input (Data,Var,Abs)

  // --- Rumble Output Report (Report ID 2 - Physical Interface Device) ---
  0x85, RID_RUMBLE_OUT,
  0x05, 0x0F,        //   Usage Page (PID Page)
  0x09, 0x97,        //   Usage (DC Enable Actuators)
  0x15, 0x00,        //   Logical Minimum (0)
  0x25, 0x01,        //   Logical Maximum (1)
  0x75, 0x04,        //   Report Size (4)
  0x95, 0x02,        //   Report Count (2)
  0x91, 0x02,        //   Output (Data,Var,Abs)
  0x09, 0x70,        //   Usage (Magnitude)
  0x15, 0x00,        //   Logical Minimum (0)
  0x26, 0xFF, 0x00,  //   Logical Maximum (255)
  0x75, 0x08,        //   Report Size (8)
  0x95, 0x03,        //   Report Count (3)
  0x91, 0x02,        //   Output (Data,Var,Abs)

  0xC0               // End Collection
};

typedef struct __attribute__((packed)) {
  uint16_t buttons;
  uint8_t  hat;
  int8_t   x;
  int8_t   y;
  int8_t   z;
  int8_t   rz;
} custom_gamepad_report_t;

BLEDis        bledis;
BLEHidGeneric blehid(1, 1, 0); // 1 Input Report, 1 Output Report, 0 Feature Reports

// ============================================================================
// DMA BUFFERS & SHARED STATE
// ============================================================================
static uint8_t rx_buf[32];
static uint8_t tx_buf[32];
static uint8_t last_pkt[32];

volatile bool    packet_ready    = false;
volatile uint8_t last_rx_len     = 0;
volatile uint8_t last_tx_type    = 0x71;
volatile bool    tx_done         = false;
volatile bool    spi_activity    = false;

// Rumble PWM state (0x00 = OFF, 0xC0..0xFF = PWM speed via 0x42 command)
volatile uint8_t ble_rumble_pwm  = 0x00;
volatile uint8_t dbg_rumble_pwm  = 0x00;
volatile uint8_t motor_stop_reps = 0; // Sends 0x42 0x00 0x00 several times to ensure clean stop

// ============================================================================
// SPIS1 INTERRUPT HANDLER (Verified BLE + SPI + PWM Motor Control)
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
          uint8_t pwm = (dbg_rumble_pwm > 0) ? dbg_rumble_pwm : ble_rumble_pwm;
          if (pwm > 0) {
            tx_buf[1]       = 0x42; // PS2 Poll/Rumble command
            tx_buf[2]       = pwm;
            tx_buf[3]       = pwm;
            motor_stop_reps = 4;    // Arm clean 0x42 0x00 0x00 stop sequence when pwm hits 0
          } else if (motor_stop_reps > 0) {
            tx_buf[1] = 0x42;
            tx_buf[2] = 0x00;
            tx_buf[3] = 0x00;
            motor_stop_reps--;
          } else {
            tx_buf[1] = 0x0F;
            tx_buf[2] = 0x00;
            tx_buf[3] = 0x00;
          }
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
// BLE HID RUMBLE OUTPUT CALLBACK (Triggered by BlueRetro / Host Vibration)
// ============================================================================
void hid_rumble_output_cb(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)conn_hdl;
  (void)chr;

  if (len >= 2) {
    uint8_t small_m = data[0];
    uint8_t large_m = data[1];
    uint8_t extra_m = (len >= 3) ? data[2] : 0;

    uint8_t strong = (large_m > extra_m) ? large_m : extra_m;
    uint8_t weak   = (small_m > 0) ? ((small_m < 0xD8) ? 0xD8 : small_m) : 0;
    ble_rumble_pwm = (strong > weak) ? strong : weak;

    DBG_PRINTF("[BLE RUMBLE] len=%u [%02X %02X] -> PWM=0x%02X",
               len, data[0], data[1], ble_rumble_pwm);
  } else if (len == 1) {
    ble_rumble_pwm = (data[0] > 0) ? 0xFF : 0x00;
  }
}

// ============================================================================
// DEEP SLEEP (SYSTEM OFF) WITH WAKE-ON-CSN LOW (~98.5 uA)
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

  uint16_t input_len[]  = { sizeof(custom_gamepad_report_t) };
  uint16_t output_len[] = { 4 };
  blehid.setReportLen(input_len, output_len, nullptr);
  blehid.setReportMap(desc_hid_gamepad_rumble, sizeof(desc_hid_gamepad_rumble));
  blehid.setOutputReportCallback(RID_RUMBLE_OUT, hid_rumble_output_cb);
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
// Standard USB HID Hat Switch encoding: 0=Up, 1=UpRight, 2=Right, 3=DownRight,
// 4=Down, 5=DownLeft, 6=Left, 7=UpLeft, 8=Centered (Null state)
uint8_t build_hat_from_dirs(bool up, bool right, bool down, bool left) {
  if (up && down)     { up = false; down = false; }
  if (left && right)  { left = false; right = false; }

  if (up && right)    return 1;
  if (up && left)     return 7;
  if (down && right)  return 3;
  if (down && left)   return 5;
  if (up)             return 0;
  if (right)          return 2;
  if (down)           return 4;
  if (left)           return 6;
  return 8;
}

int8_t map_axis(uint8_t raw) {
  int16_t centered = (int16_t)raw - 128;
  if (abs(centered) <= 3) return 0;
  if (centered < -127)    return -127;
  if (centered > 127)     return 127;
  return (int8_t)centered;
}

uint16_t map_buttons(uint8_t btn1, uint8_t btn2) {
  uint16_t mask = 0;

  if (!(btn2 & 0x01)) mask |= (1U << 0);  // Button 1:  Square
  if (!(btn2 & 0x02)) mask |= (1U << 1);  // Button 2:  Cross (X)
  if (!(btn2 & 0x04)) mask |= (1U << 2);  // Button 3:  Circle
  if (!(btn2 & 0x08)) mask |= (1U << 3);  // Button 4:  Triangle
  if (!(btn2 & 0x10)) mask |= (1U << 4);  // Button 5:  L1
  if (!(btn2 & 0x20)) mask |= (1U << 5);  // Button 6:  R1
  if (!(btn2 & 0x40)) mask |= (1U << 6);  // Button 7:  L2
  if (!(btn2 & 0x80)) mask |= (1U << 7);  // Button 8:  R2

  if (!(btn1 & 0x01)) mask |= (1U << 8);  // Button 9:  Select
  if (!(btn1 & 0x02)) mask |= (1U << 9);  // Button 10: Start
  if (!(btn1 & 0x04)) mask |= (1U << 10); // Button 11: L3
  if (!(btn1 & 0x08)) mask |= (1U << 11); // Button 12: R3
  if (!(btn1 & 0x10)) mask |= (1U << 12); // Button 13: HOME (PS / Guide)

  return mask;
}

#ifdef DEBUG
// Steps the rumble motor through Slow (0xC0), Medium (0xE0), Full (0xFF), and Stop (0x00)
void handle_debug_motor_test() {
  static bool     testing = false;
  static uint8_t  step    = 0;
  static uint32_t next_ms = 0;

  if (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'm' || c == 'M') {
      testing = true;
      step    = 0;
      next_ms = millis();
      DBG_PRINTLN("[MOTOR TEST] Starting PWM speed ramp (0xC0 -> 0xE0 -> 0xFF -> OFF)...");
    } else if (c == '0') {
      testing        = false;
      dbg_rumble_pwm = 0x00;
      DBG_PRINTLN("[MOTOR TEST] Stopped");
    }
  }

  if (testing && millis() >= next_ms) {
    const uint8_t speeds[4] = { 0xC0, 0xE0, 0xFF, 0x00 };
    if (step < 4) {
      dbg_rumble_pwm = speeds[step];
      DBG_PRINTF("  -> Motor PWM = 0x%02X (%s)",
                 dbg_rumble_pwm,
                 (dbg_rumble_pwm == 0x00) ? "STOP" :
                 (dbg_rumble_pwm == 0xC0) ? "SLOW" :
                 (dbg_rumble_pwm == 0xE0) ? "MEDIUM" : "FULL");
      step++;
      next_ms = millis() + 1200;
    } else {
      testing        = false;
      dbg_rumble_pwm = 0x00;
      DBG_PRINTLN("[MOTOR TEST] Complete.");
    }
  }
}
#endif

// ============================================================================
// MAIN SETUP & LOOP
// ============================================================================
void setup() {
  DBG_BEGIN(115200);
  setup_ble();  // Must initialize Bluefruit SoftDevice BEFORE configuring SPIS1 IRQ!
  setup_spis();
  DBG_PRINTLN("PS2 BLE Gamepad Ready! [m]=Motor PWM Test | [HOME short]=PS Home | [HOME hold]=Dig/Ana");
}

void loop() {
  static uint8_t  raw_hdr       = 0x0F;
  static uint16_t raw_buttons   = 0;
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
  static uint16_t prev_eligible_btns = 0;
  static uint16_t turbo_armed_mask   = 0;
  static bool     turbo_pulse_high   = true;
  static uint32_t last_turbo_ms      = 0;

  static uint8_t  prev_hat      = 8;
  static uint16_t prev_buttons  = 0;
  static int8_t   prev_lx       = 0;
  static int8_t   prev_ly       = 0;
  static int8_t   prev_rx       = 0;
  static int8_t   prev_ry       = 0;

  static uint32_t last_spi_ms   = millis();

#ifdef DEBUG
  handle_debug_motor_test();
#endif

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
      uint16_t cur_eligible_btns = raw_buttons & TURBO_ELIGIBLE_MASK;
      uint16_t newly_pressed     = cur_eligible_btns & ~prev_eligible_btns;

      if (turbo_pressed) {
        if (!prev_turbo_pressed) {
          turbo_combo_used = false;
        }
        if (newly_pressed != 0) {
          turbo_armed_mask ^= newly_pressed;
          turbo_combo_used  = true;
          DBG_PRINTF("[TURBO] Armed mask: 0x%02X", turbo_armed_mask);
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

  uint16_t effective_buttons = raw_buttons & ~(1U << 12);
  if (now < home_pulse_until) {
    effective_buttons |= (1U << 12);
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
      custom_gamepad_report_t report = {};
      report.buttons = effective_buttons;
      report.hat     = out_hat;
      report.x       = out_lx;
      report.y       = out_ly;
      report.z       = out_rx;
      report.rz      = out_ry;
      blehid.inputReport(RID_GAMEPAD_IN, &report, sizeof(report));
    }

    DBG_PRINTF("BLE [%s] -> HAT:%u | BTN:0x%04X | LX:%4d LY:%4d RX:%4d RY:%4d",
               digital_mode ? "DIG" : "ANA",
               out_hat, effective_buttons, out_lx, out_ly, out_rx, out_ry);
  }
}
