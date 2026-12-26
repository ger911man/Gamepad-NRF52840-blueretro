/**
 * @file gamepadBlueretroBleHid.cpp
 * @brief Wireless PS2 Gamepad (3-Wire SPI Transceiver Emulation) -> BLE HID
 * Gamepad Bridge
 *
 * Target Hardware:
 *   - MCU: SuperMini / ProMicro nRF52840 (Adafruit Feather nRF52840 Arduino
 * Core)
 *   - Gamepad: Wireless PS2 Clone (COB Main MCU <-> 2.4 GHz Transceiver COB)
 *   - Host: BlueRetro (PS1/PS2/NES/Retro Consoles), Windows, Android, Linux
 *
 * Electrical Interface (3-Wire Half-Duplex SPI Emulation):
 *   The gamepad's main MCU talks to an onboard 2.4 GHz radio chip
 * (nRF24L01-clone) over a 3-wire SPI bus where MOSI and MISO share a single
 * bidirectional data line. We bridge this cleanly onto the nRF52840's 4-wire
 * hardware SPIS1 peripheral:
 *     - Gamepad CS#  ---> ProMicro P0.17 (Pin 17)
 *     - Gamepad CLK  ---> ProMicro P0.20 (Pin 20)
 *     - Gamepad DATA ---> ProMicro P0.22 (Pin 22, SPIS1 MOSI) [Direct]
 *     - Gamepad DATA <--- ProMicro P0.24 (Pin 24, SPIS1 MISO) [Via 1 kOhm
 * series resistor] The 1 kOhm resistor + GPIO Standard Drive (S0S1) prevents
 * bus contention when the gamepad drives the shared line while allowing SPIS1
 * MISO to drive ACK bytes during read commands (0x00, 0x07, 0x61).
 */

#include <Adafruit_TinyUSB.h>
#include <Arduino.h>
#include <bluefruit.h>

// ============================================================================
// 1. DEBUG & POWER CONFIGURATION
// ============================================================================
// Safe to leave "#define DEBUG" enabled at all times:
//   - Hardware VBUS detection (is_usb_connected()) only enables USB Serial when
//     a USB cable is physically plugged in, and shuts down NRF_USBD immediately
//     if the USB cable is unplugged mid-session.
//   - On LiPo battery (no USB cable), USB CDC never powers on and SYSTEM OFF
//     (~98.5 uA total standby) engages automatically after 5 seconds of idle.
// #define DEBUG

#ifdef DEBUG
#define DBG_BEGIN(baud)                                                        \
  do {                                                                         \
    if (is_usb_connected())                                                    \
      Serial.begin(baud);                                                      \
  } while (0)
#define DBG_PRINT(x)                                                           \
  do {                                                                         \
    if (is_usb_connected())                                                    \
      Serial.print(x);                                                         \
  } while (0)
#define DBG_PRINTLN(x)                                                         \
  do {                                                                         \
    if (is_usb_connected())                                                    \
      Serial.println(x);                                                       \
  } while (0)
#define DBG_PRINTF(...)                                                        \
  do {                                                                         \
    if (is_usb_connected()) {                                                  \
      char _b[128];                                                            \
      snprintf(_b, sizeof(_b), __VA_ARGS__);                                   \
      Serial.println(_b);                                                      \
    }                                                                          \
  } while (0)
#else
#define DBG_BEGIN(baud) ((void)0)
#define DBG_PRINT(x) ((void)0)
#define DBG_PRINTLN(x) ((void)0)
#define DBG_PRINTF(...) ((void)0)
#endif

// ============================================================================
// 2. HARDWARE PIN DEFINITIONS (nRF52840 Port 0 Pin Numbers)
// ============================================================================
#define PIN_CSN                                                                \
  17 // P0.17 -> Gamepad Chip Select (Active-Low; also SYSTEM OFF wake pin)
#define PIN_SCK 20  // P0.20 -> Gamepad SPI Clock (Mode 0: CPOL=0, CPHA=0)
#define PIN_MOSI 22 // P0.22 -> Gamepad Shared Data Line (direct connection)
#define PIN_MISO                                                               \
  24 // P0.24 -> Gamepad Shared Data Line (through 1 kOhm resistor)

// ============================================================================
// 3. BEHAVIORAL & FAIL-SAFE CONSTANTS
// ============================================================================
#define IDLE_SLEEP_TIMEOUT_MS                                                  \
  5000 // Enter SYSTEM OFF 5s after gamepad goes to sleep
#define INPUT_FAILSAFE_MS                                                      \
  150 // Reset inputs to neutral if active SPI frames pause > 150ms
#define RUMBLE_TIMEOUT_MS                                                      \
  2000 // Auto-stop motor if no BLE rumble refresh within 2s
#define BLE_ANALOG_INTERVAL_MS                                                 \
  8 // Cap analog-only BLE updates at 125 Hz (buttons send immediately)
#define HOME_RELEASE_DEBOUNCE_MS                                               \
  30 // Ignore single-frame SPI glitches during HOME long-press
#define DIGITAL_STICK_THRESHOLD                                                \
  60 // Left stick throw (0..127) to trigger D-Pad in Digital Mode
#define TURBO_HALF_PERIOD_MS                                                   \
  33 // 33ms ON / 33ms OFF = ~15.1 Hz rapid-fire toggle rate

// Eligible buttons for TURBO rapid-fire (mapped in BlueRetro / BTN_GAMEPAD bit
// positions): Cross (bit 0), Circle (bit 1), Square (bit 3), Triangle (bit 4),
// L1 (bit 6), R1 (bit 7), L2 (bit 8), R2 (bit 9)
#define TURBO_ELIGIBLE_MASK 0x03DBUL

// ============================================================================
// 4. CUSTOM BLE HID REPORT DESCRIPTOR (GAMEPAD INPUT + PID RUMBLE OUTPUT)
// ============================================================================
// Report ID 1 (Input, Device -> Host, 7 bytes):
//   Bytes 0..1 : 16-bit button bitmask (LSB first; BTN_GAMEPAD sequential
//   order) Byte  2    : Low nibble = 8-way D-Pad Hat Switch (0=N, 1=NE, ...,
//   7=NW, 8=Center/Null)
//                High nibble = 4-bit constant padding
//   Bytes 3..6 : Signed 8-bit analog axes (-127..+127, 0=Center):
//                Byte 3 = X (Left Stick X), Byte 4 = Y (Left Stick Y),
//                Byte 5 = Z (Right Stick X), Byte 6 = Rz (Right Stick Y)
//
// Report ID 2 (Output, Host -> Device, 4 bytes - USB HID PID Rumble):
//   Byte  0    : Weak / Small Motor magnitude (0..255)
//   Byte  1    : Strong / Large Motor magnitude (0..255)
//   Byte  2    : Effect duration (0..255)
//   Byte  3    : Loop count (0..255)
enum { RID_GAMEPAD_IN = 1, RID_RUMBLE_OUT = 2 };

const uint8_t desc_hid_gamepad_rumble[] = {
    0x05, 0x01, // Usage Page (Generic Desktop Controls)
    0x09, 0x05, // Usage (Game Pad)
    0xA1, 0x01, // Collection (Application)

    // --- Input Report: Controller State (Report ID 1) ---
    0x85, RID_GAMEPAD_IN,

    // 16 Buttons (2 bytes)
    0x05, 0x09, //   Usage Page (Button)
    0x19, 0x01, //   Usage Minimum (Button 1)
    0x29, 0x10, //   Usage Maximum (Button 16)
    0x15, 0x00, //   Logical Minimum (0)
    0x25, 0x01, //   Logical Maximum (1)
    0x75, 0x01, //   Report Size (1 bit)
    0x95, 0x10, //   Report Count (16 buttons)
    0x81, 0x02, //   Input (Data, Variable, Absolute)

    // 8-Way D-Pad Hat Switch + 4-bit alignment padding (1 byte)
    0x05, 0x01,       //   Usage Page (Generic Desktop Controls)
    0x09, 0x39,       //   Usage (Hat switch)
    0x15, 0x00,       //   Logical Minimum (0)
    0x25, 0x07,       //   Logical Maximum (7)
    0x35, 0x00,       //   Physical Minimum (0 degrees)
    0x46, 0x3B, 0x01, //   Physical Maximum (315 degrees)
    0x65, 0x14,       //   Unit (English Rotation: Degrees)
    0x75, 0x04,       //   Report Size (4 bits)
    0x95, 0x01,       //   Report Count (1)
    0x81, 0x42,       //   Input (Data, Variable, Absolute, Null State = 8)
    0x75, 0x04,       //   Report Size (4 bits padding)
    0x95, 0x01,       //   Report Count (1)
    0x81, 0x03,       //   Input (Constant, Variable, Absolute)

    // 4 Analog Thumbstick Axes: X (LX), Y (LY), Z (RX), Rz (RY) (4 bytes)
    0x09, 0x30, //   Usage (X)
    0x09, 0x31, //   Usage (Y)
    0x09, 0x32, //   Usage (Z)
    0x09, 0x35, //   Usage (Rz)
    0x15, 0x81, //   Logical Minimum (-127)
    0x25, 0x7F, //   Logical Maximum (+127)
    0x75, 0x08, //   Report Size (8 bits)
    0x95, 0x04, //   Report Count (4 axes)
    0x81, 0x02, //   Input (Data, Variable, Absolute)

    // --- Output Report: Force Feedback / Rumble (Report ID 2) ---
    0x85, RID_RUMBLE_OUT, 0x05,
    0x0F,             //   Usage Page (Physical Interface Device - PID)
    0x09, 0x97,       //   Usage (DC Enable Actuators)
    0x15, 0x00,       //   Logical Minimum (0)
    0x25, 0x01,       //   Logical Maximum (1)
    0x75, 0x04,       //   Report Size (4 bits)
    0x95, 0x02,       //   Report Count (2)
    0x91, 0x02,       //   Output (Data, Variable, Absolute)
    0x09, 0x70,       //   Usage (Magnitude)
    0x15, 0x00,       //   Logical Minimum (0)
    0x26, 0xFF, 0x00, //   Logical Maximum (255)
    0x75, 0x08,       //   Report Size (8 bits)
    0x95, 0x03,       //   Report Count (3)
    0x91, 0x02,       //   Output (Data, Variable, Absolute)

    0xC0 // End Collection
};

// Packed struct matching Input Report ID 1 byte-for-byte (7 bytes total)
typedef struct __attribute__((packed)) {
  uint16_t buttons;
  uint8_t hat;
  int8_t x;
  int8_t y;
  int8_t z;
  int8_t rz;
} custom_gamepad_report_t;

BLEDis bledis;
BLEHidGeneric blehid(1, 1,
                     0); // 1 Input Report, 1 Output Report, 0 Feature Reports

// ============================================================================
// 5. EASYDMA BUFFERS & INTERRUPT-SHARED STATE
// ============================================================================
static uint8_t rx_buf[32]; // EasyDMA receive buffer written by SPIS1 hardware
static uint8_t tx_buf[32]; // EasyDMA transmit buffer clocked out on MISO
static uint8_t
    last_pkt[32]; // Snapshot of the latest 0xA0 payload packet for loop()

volatile bool packet_ready =
    false; // True when last_pkt holds an unprocessed 0xA0 frame
volatile uint8_t last_rx_len = 0; // Byte count of the snapshot in last_pkt
volatile uint8_t last_tx_type =
    0x71; // Header byte (rx_buf[1]) of the most recent 0xA0 packet
volatile bool tx_done =
    false; // True after 0xA0 TX load; arms STATUS=0x60 for next 0x07 poll
volatile bool spi_activity =
    false; // Set on every valid SPI transaction to reset sleep timer

// Rumble motor PWM state (0x00 = OFF, 0xC0..0xFF = variable motor speed)
volatile uint8_t ble_rumble_pwm =
    0x00; // Target PWM requested by BLE host (BlueRetro / PC)
volatile uint32_t last_rumble_ms =
    0; // Timestamp of last non-zero BLE rumble report
volatile uint8_t dbg_rumble_pwm =
    0x00; // Target PWM override from Serial 'm' test command
volatile uint8_t motor_stop_reps =
    0; // Counter to transmit "0x42 0x00 0x00" 4x on motor stop

// BLE connection & COB sync/unpair state
volatile bool ble_is_connected =
    false; // True only when a BLE host (BlueRetro/PC) is connected
volatile uint8_t sync_reply_reps =
    0; // Sends 0x72 + 91 6D 12 12 (4x) on BLE connect -> solid green LED
volatile uint8_t unpair_reply_reps =
    0; // Sends 0x72 + 00 00 00 00 (6x) on BLE disconnect -> blinking LED

// ============================================================================
// 6. HARDWARE USB VBUS HELPER
// ============================================================================
/**
 * Returns true if 5V USB VBUS is physically present on the nRF52840.
 * Allows #define DEBUG to stay enabled safely without wasting battery on LiPo.
 */
inline bool is_usb_connected() {
  return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}

// ============================================================================
// 7. SPIS1 HARDWARE INTERRUPT HANDLER (PROTOCOL EMULATION)
// ============================================================================
/**
 * Emulates the nRF24L01-style SPI state machine expected by the gamepad's COB
 * MCU:
 *   1. Boot check: Gamepad sends 0x20 0x0E (W_REGISTER CONFIG) -> expects
 * STATUS = 0x0E.
 *   2. TX load:    Gamepad sends 0xA0 [type] [payload...] -> we record [type]
 * and stage STATUS = 0x60 (RX_DR=1, TX_DS=1) when BLE is connected or
 * unpairing, or STATUS = 0x20 (TX_DS only, no RX ACK) when disconnected.
 *   3. Status poll: Gamepad sends 0x07 -> reads STATUS; ISR stages the 7-byte
 * ACK payload into tx_buf[1..7] for the 0x61 read 3.75 us later:
 *                    - On BLE Disconnect (unpair_reply_reps > 0):
 *                        Reply: 0x72, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
 * (unlocks COB -> blinking LED)
 *                    - On BLE Connect / Pairing Sync (sync_reply_reps > 0 or
 * 0x71/0x81): Reply: 0x72, 0x00, 0x00, 0x91, 0x6D, 0x12, 0x12 (locks COB ->
 * solid green LED)
 *                    - Active Gameplay (BLE connected & synced):
 *                        Reply (Motor ON):  0x42, [pwm], [pwm], 0x91, 0x6D,
 * 0x12, 0x12 Reply (Motor OFF): 0x0F, 0x00,  0x00,  0x91, 0x6D, 0x12, 0x12
 *   4. ACK read:   Gamepad sends 0x61 (R_RX_PAYLOAD) -> clocks out
 * tx_buf[1..7], and ISR resets tx_buf[1] = 0x0E for the next cycle.
 */
extern "C" void SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler(void) {
  if (NRF_SPIS1->EVENTS_END) {
    NRF_SPIS1->EVENTS_END = 0;
    uint8_t len = NRF_SPIS1->RXD.AMOUNT;

    if (len > 0) {
      spi_activity = true;
      uint8_t cmd = rx_buf[0];

      if (cmd == 0x20 && len >= 2 && rx_buf[1] == 0x0E) {
        // Gamepad radio initialization (W_REGISTER CONFIG = 0x0E)
        tx_done = false;
        tx_buf[1] = 0x0E;
      } else if (cmd == 0xA0 && len >= 2) {
        // Gamepad loaded a TX packet (W_TX_PAYLOAD)
        last_tx_type = rx_buf[1];
        if (ble_is_connected || unpair_reply_reps > 0) {
          tx_done = true;
          tx_buf[1] = 0x60; // RX_DR | TX_DS (ACK payload ready for 0x61 read)
        } else {
          // BLE disconnected & unpair finished: report TX_DS only (no receiver
          // ACK)
          tx_done = false;
          tx_buf[1] = 0x20;
        }

        // Copy packet to main loop buffer if previous packet has been consumed
        if (!packet_ready && len <= sizeof(last_pkt)) {
          memcpy(last_pkt, rx_buf, len);
          last_rx_len = len;
          packet_ready = true;
        }
      } else if (cmd == 0x07 && tx_done) {
        if (unpair_reply_reps > 0) {
          // Send 0x72 + zeroed receiver ID to unlock COB -> reverts immediately
          // to blinking LEDs
          unpair_reply_reps--;
          tx_buf[1] = 0x72;
          tx_buf[2] = 0x00;
          tx_buf[3] = 0x00;
          tx_buf[4] = 0x00;
          tx_buf[5] = 0x00;
          tx_buf[6] = 0x00;
          tx_buf[7] = 0x00;
        } else if (!ble_is_connected) {
          // Keep COB alive with 0x0F + zeroed ID so onboard LEDs blink
          // naturally until BLE connects
          tx_buf[1] = 0x0F;
          tx_buf[2] = 0x00;
          tx_buf[3] = 0x00;
          tx_buf[4] = 0x00;
          tx_buf[5] = 0x00;
          tx_buf[6] = 0x00;
          tx_buf[7] = 0x00;
        } else if (sync_reply_reps > 0 || last_tx_type == 0x71 ||
                   last_tx_type == 0x81) {
          // BLE is connected and COB needs 0x72 sync lock -> turn green LED
          // solid
          if (sync_reply_reps > 0)
            sync_reply_reps--;
          tx_buf[1] = 0x72;
          tx_buf[2] = 0x00;
          tx_buf[3] = 0x00;
          tx_buf[4] = 0x91;
          tx_buf[5] = 0x6D;
          tx_buf[6] = 0x12;
          tx_buf[7] = 0x12;
        } else {
          // Active gameplay state (BLE connected & synced): 0x42 PWM rumble or
          // 0x0F keep-alive
          uint8_t pwm = (dbg_rumble_pwm > 0) ? dbg_rumble_pwm : ble_rumble_pwm;
          if (pwm > 0) {
            tx_buf[1] = 0x42; // Motor PWM command byte (bit 6 set)
            tx_buf[2] = pwm;  // Motor 1 speed (0x00..0xFF)
            tx_buf[3] = pwm;  // Motor 2 speed (0x00..0xFF)
            motor_stop_reps =
                4; // Ensure 4 explicit stop packets when pwm drops to 0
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
          // Paired receiver ID bytes (must remain constant to keep solid green
          // LED)
          tx_buf[4] = 0x91;
          tx_buf[5] = 0x6D;
          tx_buf[6] = 0x12;
          tx_buf[7] = 0x12;
        }
      } else if (cmd == 0x61 || cmd == 0x27) {
        // ACK payload read (0x61) or IRQ flags cleared (0x27) -> return idle
        // STATUS = 0x0E
        tx_done = false;
        tx_buf[1] = 0x0E;
      }
    }

    // Re-arm EasyDMA pointers and release semaphore for the next CS# assertion
    NRF_SPIS1->RXD.PTR = (uint32_t)rx_buf;
    NRF_SPIS1->RXD.MAXCNT = sizeof(rx_buf);
    NRF_SPIS1->TXD.PTR = (uint32_t)tx_buf;
    NRF_SPIS1->TXD.MAXCNT = sizeof(tx_buf);
    NRF_SPIS1->TASKS_RELEASE = 1;
  }
}

/**
 * Configures the nRF52840 SPIS1 peripheral in SPI Mode 0 (MSB first).
 * Must be called AFTER setup_ble() so SoftDevice does not overwrite NVIC IRQ
 * settings.
 */
void setup_spis() {
  memset(rx_buf, 0x00, sizeof(rx_buf));
  memset(tx_buf, 0x00, sizeof(tx_buf));
  tx_buf[1] = 0x0E;

  // Configure MISO with Standard Drive (S0S1) to prevent loading shared data
  // rising edges
  NRF_P0->PIN_CNF[PIN_MISO] =
      (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
      (GPIO_PIN_CNF_DRIVE_S0S1 << GPIO_PIN_CNF_DRIVE_Pos);

  NRF_SPIS1->ENABLE = 0;
  NRF_SPIS1->PSEL.CSN = PIN_CSN;
  NRF_SPIS1->PSEL.SCK = PIN_SCK;
  NRF_SPIS1->PSEL.MOSI = PIN_MOSI;
  NRF_SPIS1->PSEL.MISO = PIN_MISO;

  NRF_SPIS1->CONFIG = (SPIS_CONFIG_ORDER_MsbFirst << SPIS_CONFIG_ORDER_Pos) |
                      (SPIS_CONFIG_CPHA_Leading << SPIS_CONFIG_CPHA_Pos) |
                      (SPIS_CONFIG_CPOL_ActiveHigh << SPIS_CONFIG_CPOL_Pos);

  NRF_SPIS1->DEF = 0x00; // Default byte clocked out if semaphore is busy
  NRF_SPIS1->ORC = 0x00; // Over-read character

  NRF_SPIS1->RXD.PTR = (uint32_t)rx_buf;
  NRF_SPIS1->RXD.MAXCNT = sizeof(rx_buf);
  NRF_SPIS1->TXD.PTR = (uint32_t)tx_buf;
  NRF_SPIS1->TXD.MAXCNT = sizeof(tx_buf);

  // Priority 1 is the highest application interrupt priority permitted under
  // S140 SoftDevice
  NRF_SPIS1->INTENSET = SPIS_INTENSET_END_Msk;
  NVIC_SetPriority(SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn, 1);
  NVIC_EnableIRQ(SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn);

  NRF_SPIS1->ENABLE = (SPIS_ENABLE_ENABLE_Enabled << SPIS_ENABLE_ENABLE_Pos);
  NRF_SPIS1->TASKS_RELEASE = 1;
}

// ============================================================================
// 8. BLE HID RUMBLE OUTPUT & CONNECTION CALLBACKS
// ============================================================================
/**
 * Invoked by Bluefruit whenever the connected BLE host writes to Output Report
 * ID 2. Combines dual-motor (Weak/Small + Strong/Large) magnitudes into a
 * single PWM byte and updates last_rumble_ms for the 2-second safety watchdog.
 */
void hid_rumble_output_cb(uint16_t conn_hdl, BLECharacteristic *chr,
                          uint8_t *data, uint16_t len) {
  (void)conn_hdl;
  (void)chr;

  if (len >= 2) {
    uint8_t small_m = data[0];
    uint8_t large_m = data[1];
    uint8_t extra_m = (len >= 3) ? data[2] : 0;

    // Take the stronger of large/extra motor magnitudes; boost non-zero small
    // motor to 0xD8 so light rumble effects reliably overcome the motor's
    // static friction threshold (~0xC0).
    uint8_t strong = (large_m > extra_m) ? large_m : extra_m;
    uint8_t weak = (small_m > 0) ? ((small_m < 0xD8) ? 0xD8 : small_m) : 0;
    ble_rumble_pwm = (strong > weak) ? strong : weak;
    if (ble_rumble_pwm > 0) {
      last_rumble_ms = millis();
    }

    DBG_PRINTF("[BLE RUMBLE] len=%u [%02X %02X] -> PWM=0x%02X", len, data[0],
               data[1], ble_rumble_pwm);
  } else if (len == 1) {
    ble_rumble_pwm = (data[0] > 0) ? 0xFF : 0x00;
    if (ble_rumble_pwm > 0) {
      last_rumble_ms = millis();
    }
  }
}

/**
 * Triggers 0x72 + Receiver ID sync frames so the gamepad's green LED turns
 * solid on BLE connect.
 */
void ble_connect_cb(uint16_t conn_hdl) {
  (void)conn_hdl;
  ble_is_connected = true;
  unpair_reply_reps = 0;
  sync_reply_reps = 4;
  DBG_PRINTLN("[BLE] Connected -> Triggering gamepad 0x72 sync lock");
}

/**
 * Clears rumble and sends 0x72 + zeroed ID frames so the gamepad reverts to
 * blinking LEDs.
 */
void ble_disconnect_cb(uint16_t conn_hdl, uint8_t reason) {
  (void)conn_hdl;
  (void)reason;
  ble_is_connected = false;
  sync_reply_reps = 0;
  unpair_reply_reps = 6;
  ble_rumble_pwm = 0x00;
  DBG_PRINTLN("[BLE] Disconnected -> Sending 0x72 unpair to COB");
}

// ============================================================================
// 9. ULTRA-LOW-POWER DEEP SLEEP (SYSTEM OFF, ~98.5 uA TOTAL STANDBY)
// ============================================================================
/**
 * Triggered automatically 5 seconds after the gamepad's COB MCU enters sleep.
 * When tethered over USB with DEBUG enabled, keeps the COM port open for
 * testing; when running on LiPo battery (no USB VBUS), shuts down BLE, SPIS1,
 * and USBD and puts the nRF52840 into SYSTEM OFF with GPIO SENSE_Low armed on
 * PIN_CSN.
 */
void enter_deep_sleep() {
  // Edge-Case Guard #3: Force rumble off and give SPIS1 20 ms to clock out stop
  // frames
  if (ble_rumble_pwm > 0 || dbg_rumble_pwm > 0) {
    ble_rumble_pwm = 0x00;
    dbg_rumble_pwm = 0x00;
    delay(20);
  }

#ifdef DEBUG
  if (is_usb_connected()) {
    static bool logged = false;
    if (!logged) {
      logged = true;
      DBG_PRINTLN("[SLEEP] Idle > 5s (SYSTEM OFF skipped while USB cable is "
                  "connected)");
    }
    return;
  }
#endif

  // 1. Stop BLE advertising and cleanly terminate any active BLE connection
  Bluefruit.Advertising.stop();
  uint16_t conn_hdl = Bluefruit.connHandle();
  if (Bluefruit.connected(conn_hdl)) {
    Bluefruit.disconnect(conn_hdl);
    delay(30);
  }

  // 2. Disable SPIS1 and USB peripherals to eliminate high-frequency clock draw
  NVIC_DisableIRQ(SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn);
  NRF_SPIS1->ENABLE = 0;
  NRF_USBD->ENABLE = 0;

  // 3. Disconnect MISO input buffer to avoid floating-pin leakage
  NRF_P0->PIN_CNF[PIN_MISO] =
      (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
      (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos);

  // 4. Arm PIN_CSN (P0.17) as a hardware SENSE_Low wake-up source
  NRF_P0->PIN_CNF[PIN_CSN] =
      (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
      (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
      (GPIO_PIN_CNF_PULL_Pullup << GPIO_PIN_CNF_PULL_Pos) |
      (GPIO_PIN_CNF_SENSE_Low << GPIO_PIN_CNF_SENSE_Pos);

  // 5. Enter SYSTEM OFF (waking via CSN triggers a clean hardware reset into
  // setup())
  sd_power_system_off();
  while (1) {
    __WFE();
  }
}

// ============================================================================
// 10. BLE HID STACK INITIALIZATION & ADVERTISING
// ============================================================================
void setup_ble() {
  Bluefruit.begin();
  Bluefruit.setTxPower(
      0); // 0 dBm gives strong indoor range with minimal RF noise
  Bluefruit.setName("PS2 Wireless Gamepad");
  Bluefruit.autoConnLed(false); // Disable onboard LED blinking to save battery
  Bluefruit.Periph.setConnectCallback(ble_connect_cb);
  Bluefruit.Periph.setDisconnectCallback(ble_disconnect_cb);
  Bluefruit.Periph.setConnInterval(
      6, 12); // 7.5 ms - 15 ms low-latency gamepad interval
  Bluefruit.Periph.setConnSupervisionTimeout(
      100); // 100 * 10 ms = 1.0 s disconnect detection

  // Device Information Service (helps BlueRetro and OSes identify the
  // controller)
  bledis.setManufacturer("Sony / PS2 BLE Bridge");
  bledis.setModel("DualShock 2 BLE");
  bledis.begin();

  // Register custom Gamepad Input + Rumble Output HID descriptor
  uint16_t input_len[] = {sizeof(custom_gamepad_report_t)};
  uint16_t output_len[] = {4};
  blehid.setReportLen(input_len, output_len, nullptr);
  blehid.setReportMap(desc_hid_gamepad_rumble, sizeof(desc_hid_gamepad_rumble));
  blehid.setOutputReportCallback(RID_RUMBLE_OUT, hid_rumble_output_cb);
  blehid.begin();

  // Advertise as a standard BLE HID Gamepad and auto-restart on disconnect
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_GAMEPAD);
  Bluefruit.Advertising.addService(blehid);
  Bluefruit.ScanResponse.addName();

  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(
      32, 244); // 20 ms fast -> 152.5 ms slow interval
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

// ============================================================================
// 11. GAMEPAD PACKET DECODING & MAPPING HELPERS
// ============================================================================
/**
 * Converts 4 directional booleans into a standard 8-way USB HID Hat Switch
 * value: 0=Up, 1=Up-Right, 2=Right, 3=Down-Right, 4=Down, 5=Down-Left, 6=Left,
 * 7=Up-Left, 8=Centered
 */
uint8_t build_hat_from_dirs(bool up, bool right, bool down, bool left) {
  if (up && down) {
    up = false;
    down = false;
  }
  if (left && right) {
    left = false;
    right = false;
  }

  if (up && right)
    return 1;
  if (up && left)
    return 7;
  if (down && right)
    return 3;
  if (down && left)
    return 5;
  if (up)
    return 0;
  if (right)
    return 2;
  if (down)
    return 4;
  if (left)
    return 6;
  return 8;
}

/**
 * Converts an unsigned 0..255 analog stick axis (128 = center) into a signed
 * -127..+127 HID axis value with a +/-3 deadzone around center to eliminate
 * idle stick drift.
 */
int8_t map_axis(uint8_t raw) {
  int16_t centered = (int16_t)raw - 128;
  if (abs(centered) <= 3)
    return 0;
  if (centered < -127)
    return -127;
  if (centered > 127)
    return 127;
  return (int8_t)centered;
}

/**
 * Maps active-low gamepad buttons (btn1 = buf[2], btn2 = buf[3]) into the
 * Linux/Android BTN_GAMEPAD sequential HID bitmask expected by BlueRetro and
 * Android out of the box: Bit 0  (Button 1)  = BTN_A (South)   -> Cross (X) Bit
 * 1  (Button 2)  = BTN_B (East)    -> Circle Bit 2  (Button 3)  = BTN_C ->
 * (Unused on PS1/PS2) Bit 3  (Button 4)  = BTN_X (North)   -> Square Bit 4
 * (Button 5)  = BTN_Y (West)    -> Triangle Bit 5  (Button 6)  = BTN_Z ->
 * (Unused on PS1/PS2) Bit 6  (Button 7)  = BTN_TL          -> L1 Bit 7  (Button
 * 8)  = BTN_TR          -> R1 Bit 8  (Button 9)  = BTN_TL2         -> L2 Bit 9
 * (Button 10) = BTN_TR2         -> R2 Bit 10 (Button 11) = BTN_SELECT      ->
 * Select Bit 11 (Button 12) = BTN_START       -> Start Bit 12 (Button 13) =
 * BTN_MODE        -> HOME (PS / BlueRetro Home) Bit 13 (Button 14) = BTN_THUMBL
 * -> L3 Bit 14 (Button 15) = BTN_THUMBR      -> R3
 */
uint16_t map_buttons(uint8_t btn1, uint8_t btn2) {
  uint16_t mask = 0;

  if (!(btn2 & 0x02))
    mask |= (1U << 0); // Cross (X)
  if (!(btn2 & 0x04))
    mask |= (1U << 1); // Circle
  if (!(btn2 & 0x01))
    mask |= (1U << 3); // Square
  if (!(btn2 & 0x08))
    mask |= (1U << 4); // Triangle

  if (!(btn2 & 0x10))
    mask |= (1U << 6); // L1
  if (!(btn2 & 0x20))
    mask |= (1U << 7); // R1
  if (!(btn2 & 0x40))
    mask |= (1U << 8); // L2
  if (!(btn2 & 0x80))
    mask |= (1U << 9); // R2

  if (!(btn1 & 0x01))
    mask |= (1U << 10); // Select
  if (!(btn1 & 0x02))
    mask |= (1U << 11); // Start
  if (!(btn1 & 0x10))
    mask |= (1U << 12); // HOME (PS / BlueRetro Home)
  if (!(btn1 & 0x04))
    mask |= (1U << 13); // L3
  if (!(btn1 & 0x08))
    mask |= (1U << 14); // R3

  return mask;
}

#ifdef DEBUG
/**
 * Serial console test helper (active only when USB cable is connected):
 *   - Press 'm' to ramp the rumble motor through Slow (0xC0), Medium (0xE0),
 * Full (0xFF), Stop (0x00).
 *   - Press '0' to stop the motor immediately.
 */
void handle_debug_motor_test() {
  if (!is_usb_connected())
    return;

  static bool testing = false;
  static uint8_t step = 0;
  static uint32_t next_ms = 0;

  if (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'm' || c == 'M') {
      testing = true;
      step = 0;
      next_ms = millis();
      DBG_PRINTLN("[MOTOR TEST] Starting PWM speed ramp (0xC0 -> 0xE0 -> 0xFF "
                  "-> OFF)...");
    } else if (c == '0') {
      testing = false;
      dbg_rumble_pwm = 0x00;
      DBG_PRINTLN("[MOTOR TEST] Stopped");
    }
  }

  if (testing && millis() >= next_ms) {
    const uint8_t speeds[4] = {0xC0, 0xE0, 0xFF, 0x00};
    if (step < 4) {
      dbg_rumble_pwm = speeds[step];
      DBG_PRINTF("  -> Motor PWM = 0x%02X (%s)", dbg_rumble_pwm,
                 (dbg_rumble_pwm == 0x00)   ? "STOP"
                 : (dbg_rumble_pwm == 0xC0) ? "SLOW"
                 : (dbg_rumble_pwm == 0xE0) ? "MEDIUM"
                                            : "FULL");
      step++;
      next_ms = millis() + 1200;
    } else {
      testing = false;
      dbg_rumble_pwm = 0x00;
      DBG_PRINTLN("[MOTOR TEST] Complete.");
    }
  }
}
#endif

// ============================================================================
// 12. ARDUINO SETUP & MAIN EVENT LOOP
// ============================================================================
void setup() {
  // Ensure USBD is powered down if running on LiPo without USB attached
  if (!is_usb_connected()) {
    NRF_USBD->ENABLE = 0;
  }
  DBG_BEGIN(115200);

  setup_ble();  // Initialize SoftDevice + BLE HID stack first
  setup_spis(); // Arm SPIS1 hardware slave + Priority 1 IRQ handler
  DBG_PRINTLN("PS2 BLE Gamepad Ready! [m]=Motor PWM Test | [HOME short]=PS "
              "Home | [HOME hold]=Dig/Ana");
}

void loop() {
  // Latest decoded raw inputs from the gamepad's 0xA0 SPI packets
  static uint8_t raw_hdr = 0x0F;
  static uint16_t raw_buttons = 0;
  static int8_t raw_lx = 0;
  static int8_t raw_ly = 0;
  static int8_t raw_rx = 0;
  static int8_t raw_ry = 0;
  static bool inputs_active = false;

  // Analog/Digital mode & HOME debounced short/long-press state
  static bool digital_mode = false;
  static bool home_debounced = false;
  static uint32_t home_release_edge_ms = 0;
  static uint32_t home_down_ms = 0;
  static bool home_long_fired = false;
  static uint32_t home_pulse_until = 0;

  // TURBO rapid-fire state
  static bool prev_turbo_pressed = false;
  static bool turbo_combo_used = false;
  static uint16_t prev_eligible_btns = 0;
  static uint16_t turbo_armed_mask = 0;
  static bool turbo_pulse_high = true;
  static uint32_t last_turbo_ms = 0;

  // Previously transmitted BLE HID state (reports are sent only on change)
  static uint8_t prev_hat = 8;
  static uint16_t prev_buttons = 0;
  static int8_t prev_lx = 0;
  static int8_t prev_ly = 0;
  static int8_t prev_rx = 0;
  static int8_t prev_ry = 0;

  static uint32_t last_spi_ms = millis();
  static uint32_t last_active_pkt_ms = millis();
  static uint32_t last_analog_ble_ms = 0;
  static bool prev_usb_connected = is_usb_connected();

  uint32_t now = millis();

  // Edge-Case Guard #5: Dynamic USB VBUS disconnect power-down mid-session
  bool cur_usb_connected = is_usb_connected();
  if (prev_usb_connected && !cur_usb_connected) {
#ifdef DEBUG
    Serial.end();
#endif
    NRF_USBD->ENABLE = 0;
  }
  prev_usb_connected = cur_usb_connected;

#ifdef DEBUG
  handle_debug_motor_test();
#endif

  // Edge-Case Guard #1: 2-second BLE rumble safety watchdog
  if (ble_rumble_pwm > 0 && (now - last_rumble_ms >= RUMBLE_TIMEOUT_MS)) {
    ble_rumble_pwm = 0x00;
    DBG_PRINTLN("[BLE RUMBLE] Watchdog timeout -> Motor stopped");
  }

  // Track SPI activity timestamp in main loop
  if (spi_activity) {
    spi_activity = false;
    last_spi_ms = now;
  }

  // Enter SYSTEM OFF deep sleep 5 seconds after gamepad stops polling SPI
  if ((now - last_spi_ms) >= IDLE_SLEEP_TIMEOUT_MS) {
    enter_deep_sleep();
  }

  // Process newly arrived 0xA0 controller state packet
  if (packet_ready) {
    uint8_t len = last_rx_len;
    uint8_t buf[32];
    memcpy(buf, last_pkt, len);
    packet_ready = false;

    // Ignore pairing packets (0x71, 0x81); parse active state packets (0x0F,
    // 0x0E, 0x0D, 0x0B, 0x07)
    if (buf[0] == 0xA0 && len >= 8 && buf[1] != 0x71 && buf[1] != 0x81) {
      last_active_pkt_ms = now;
      inputs_active = true;

      raw_hdr = buf[1];
      raw_buttons = map_buttons(buf[2], buf[3]);
      raw_rx = map_axis(buf[4]);
      raw_ry = map_axis(buf[5]);
      raw_lx = map_axis(buf[6]);
      raw_ly = map_axis(buf[7]);

      // Edge-Case Guard #4: Debounced HOME button (30 ms release filter)
      bool raw_home_pressed = !(buf[2] & 0x10);
      if (raw_home_pressed) {
        home_release_edge_ms = 0;
        if (!home_debounced) {
          home_debounced = true;
          home_down_ms = now;
          home_long_fired = false;
        } else if (!home_long_fired && (now - home_down_ms >= 600)) {
          home_long_fired = true;
          digital_mode = !digital_mode;
          DBG_PRINTF("[MODE] Switched to %s",
                     digital_mode ? "DIGITAL (Left Stick -> D-Pad)"
                                  : "ANALOG (DualShock)");
        }
      } else if (home_debounced) {
        if (home_release_edge_ms == 0) {
          home_release_edge_ms = now;
        } else if (now - home_release_edge_ms >= HOME_RELEASE_DEBOUNCE_MS) {
          home_debounced = false;
          if (!home_long_fired) {
            home_pulse_until = now + 120;
          }
        }
      }

      // --- 2. TURBO Button Logic ---
      //   - Hold TURBO + press any eligible button : Toggle 15 Hz rapid-fire on
      //   that button
      //   - Tap TURBO alone (no other button pressed) : Clear all armed turbo
      //   buttons
      bool turbo_pressed = !(buf[2] & 0x20);
      uint16_t cur_eligible_btns = raw_buttons & TURBO_ELIGIBLE_MASK;
      uint16_t newly_pressed = cur_eligible_btns & ~prev_eligible_btns;

      if (turbo_pressed) {
        if (!prev_turbo_pressed) {
          turbo_combo_used = false;
        }
        if (newly_pressed != 0) {
          turbo_armed_mask ^= newly_pressed;
          turbo_combo_used = true;
          DBG_PRINTF("[TURBO] Armed mask: 0x%04X", turbo_armed_mask);
        }
      } else if (prev_turbo_pressed && !turbo_combo_used &&
                 turbo_armed_mask != 0) {
        turbo_armed_mask = 0;
        DBG_PRINTLN("[TURBO] All cleared");
      }
      prev_turbo_pressed = turbo_pressed;
      prev_eligible_btns = cur_eligible_btns;
    }
  }

  // Edge-Case Guard #2: Reset inputs to neutral if active SPI frames stop > 150
  // ms
  if (inputs_active && (now - last_active_pkt_ms >= INPUT_FAILSAFE_MS)) {
    inputs_active = false;
    raw_hdr = 0x0F;
    raw_buttons = 0;
    raw_lx = 0;
    raw_ly = 0;
    raw_rx = 0;
    raw_ry = 0;
    home_debounced = false;
    prev_turbo_pressed = false;
    prev_eligible_btns = 0;
    DBG_PRINTLN(
        "[FAILSAFE] Active SPI paused > 150ms -> Inputs zeroed to neutral");
  }

  // Apply short-press PS3/BlueRetro Home pulse on Button 13 (bit 12)
  uint16_t effective_buttons = raw_buttons & ~(1U << 12);
  if (now < home_pulse_until) {
    effective_buttons |= (1U << 12);
  }

  // Advance ~15 Hz turbo oscillator while any turbo-armed button is held down
  if ((effective_buttons & turbo_armed_mask) != 0) {
    if (now - last_turbo_ms >= TURBO_HALF_PERIOD_MS) {
      last_turbo_ms = now;
      turbo_pulse_high = !turbo_pulse_high;
    }
  } else {
    turbo_pulse_high = true;
    last_turbo_ms = now;
  }

  if (!turbo_pulse_high) {
    effective_buttons &= ~turbo_armed_mask;
  }

  // Decode physical D-Pad (active-low bits 0..3 of raw_hdr)
  bool dpad_up = !(raw_hdr & 0x01);
  bool dpad_right = !(raw_hdr & 0x02);
  bool dpad_down = !(raw_hdr & 0x04);
  bool dpad_left = !(raw_hdr & 0x08);

  int8_t out_lx = raw_lx;
  int8_t out_ly = raw_ly;
  int8_t out_rx = raw_rx;
  int8_t out_ry = raw_ry;

  // In Digital Mode (for legacy non-DualShock PS1/NES games), route Left Stick
  // deflection onto the D-Pad Hat Switch and zero out all 4 analog axes.
  if (digital_mode) {
    if (raw_ly < -DIGITAL_STICK_THRESHOLD)
      dpad_up = true;
    if (raw_ly > DIGITAL_STICK_THRESHOLD)
      dpad_down = true;
    if (raw_lx < -DIGITAL_STICK_THRESHOLD)
      dpad_left = true;
    if (raw_lx > DIGITAL_STICK_THRESHOLD)
      dpad_right = true;

    out_lx = 0;
    out_ly = 0;
    out_rx = 0;
    out_ry = 0;
  }

  uint8_t out_hat =
      build_hat_from_dirs(dpad_up, dpad_right, dpad_down, dpad_left);

  // Edge-Case Guard #6: Immediate BLE send on button/hat change; 8 ms (125 Hz)
  // cap on analog-only motion
  bool digital_changed =
      (out_hat != prev_hat) || (effective_buttons != prev_buttons);
  bool analog_changed = (out_lx != prev_lx) || (out_ly != prev_ly) ||
                        (out_rx != prev_rx) || (out_ry != prev_ry);

  if (digital_changed || (analog_changed && (now - last_analog_ble_ms >=
                                             BLE_ANALOG_INTERVAL_MS))) {
    prev_hat = out_hat;
    prev_buttons = effective_buttons;
    prev_lx = out_lx;
    prev_ly = out_ly;
    prev_rx = out_rx;
    prev_ry = out_ry;
    last_analog_ble_ms = now;

    if (Bluefruit.connected()) {
      custom_gamepad_report_t report = {};
      report.buttons = effective_buttons;
      report.hat = out_hat;
      report.x = out_lx;
      report.y = out_ly;
      report.z = out_rx;
      report.rz = out_ry;
      blehid.inputReport(RID_GAMEPAD_IN, &report, sizeof(report));
    }

    DBG_PRINTF("BLE [%s] -> HAT:%u | BTN:0x%04X | LX:%4d LY:%4d RX:%4d RY:%4d",
               digital_mode ? "DIG" : "ANA", out_hat, effective_buttons, out_lx,
               out_ly, out_rx, out_ry);
  }
}
