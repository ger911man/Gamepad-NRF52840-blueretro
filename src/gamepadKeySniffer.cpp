#include <Arduino.h>
#include <Adafruit_TinyUSB.h>

// ============================================================================
// DEBUG CONFIGURATION
// ============================================================================
// Comment out "#define DEBUG" to strip all USB Serial & rumble test code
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
// HARDWARE PIN DEFINITIONS (ProMicro nRF52840)
// ============================================================================
#define PIN_CSN   17  // ProMicro pin 017 -> Gamepad CS#
#define PIN_SCK   20  // ProMicro pin 020 -> Gamepad CLK
#define PIN_MOSI  22  // ProMicro pin 022 -> Gamepad MOSI (direct)
#define PIN_MISO  24  // ProMicro pin 024 -> Gamepad MOSI (via 1 kOhm resistor)

// ============================================================================
// DMA BUFFERS & SHARED STATE
// ============================================================================
static uint8_t rx_buf[32];
static uint8_t tx_buf[32];
static uint8_t last_pkt[32];

volatile bool    packet_ready = false;
volatile uint8_t last_rx_len  = 0;
volatile uint8_t last_tx_type = 0x71;
volatile bool    tx_done      = false;

// Rumble motor test state (injected into active ACK payload)
volatile uint8_t rumble_m1    = 0x00;
volatile uint8_t rumble_m2    = 0x00;
volatile uint8_t rumble_idx   = 0;

// ============================================================================
// SPIS1 INTERRUPT HANDLER (Verified Instant-Sync Baseline)
// ============================================================================
extern "C" void SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler(void) {
  if (NRF_SPIS1->EVENTS_END) {
    NRF_SPIS1->EVENTS_END = 0;
    uint8_t len = NRF_SPIS1->RXD.AMOUNT;

    if (len > 0) {
      uint8_t cmd = rx_buf[0];

      if (cmd == 0xA0 && len >= 2) {
        last_tx_type = rx_buf[1];
        tx_done      = true;
        tx_buf[1]    = 0x60;
      } else if (cmd == 0x07 && tx_done) {
        if (last_tx_type != 0x71 && last_tx_type != 0x81) {
          tx_buf[1] = 0x0F;
          tx_buf[2] = rumble_m1;
          tx_buf[3] = rumble_m2;
          tx_buf[4] = 0x91;
          tx_buf[5] = 0x6D;
          tx_buf[6] = 0x12;
          tx_buf[7] = 0x12;
          if (rumble_idx >= 1 && rumble_idx <= 6) {
            tx_buf[rumble_idx] = 0xFF;
          }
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

      if (!packet_ready && cmd == 0xA0) {
        memcpy(last_pkt, rx_buf, len);
        last_rx_len  = len;
        packet_ready = true;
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
  memset(tx_buf, 0x00, sizeof(tx_buf));
  tx_buf[1] = 0x0E;

  tx_buf[2] = 0x00;
  tx_buf[3] = 0x00;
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

#ifdef DEBUG
// Builds a human-readable string of all currently pressed buttons
void format_buttons(uint8_t hdr, uint8_t btn1, uint8_t btn2, char* out, size_t out_size) {
  out[0] = '\0';
  auto append = [&](const char* name) {
    if (out[0] != '\0') strncat(out, " + ", out_size - strlen(out) - 1);
    strncat(out, name, out_size - strlen(out) - 1);
  };

  // D-Pad (active-low in lower 4 bits of hdr)
  if (!(hdr & 0x01)) append("UP");
  if (!(hdr & 0x02)) append("RIGHT");
  if (!(hdr & 0x04)) append("DOWN");
  if (!(hdr & 0x08)) append("LEFT");

  // Center & Stick clicks (active-low in btn1)
  if (!(btn1 & 0x01)) append("SELECT");
  if (!(btn1 & 0x02)) append("START");
  if (!(btn1 & 0x04)) append("L3");
  if (!(btn1 & 0x08)) append("R3");

  // Face & Shoulder buttons (active-low in btn2)
  if (!(btn2 & 0x01)) append("SQUARE");
  if (!(btn2 & 0x02)) append("CROSS");
  if (!(btn2 & 0x04)) append("CIRCLE");
  if (!(btn2 & 0x08)) append("TRIANGLE");
  if (!(btn2 & 0x10)) append("L1");
  if (!(btn2 & 0x20)) append("R1");
  if (!(btn2 & 0x40)) append("L2");
  if (!(btn2 & 0x80)) append("R2");

  if (out[0] == '\0') strncat(out, "NONE", out_size - 1);
}
#endif

void setup() {
  DBG_BEGIN(115200);
  setup_spis();
  DBG_PRINTLN("PS2 Wireless Bridge Ready!");
}

void loop() {
  static uint8_t  prev_hdr      = 0x0F;
  static uint8_t  prev_btn1     = 0xFF;
  static uint8_t  prev_btn2     = 0xFF;
  static uint8_t  prev_rx       = 0x80;
  static uint8_t  prev_ry       = 0x80;
  static uint8_t  prev_lx       = 0x80;
  static uint8_t  prev_ly       = 0x80;
  static uint32_t last_print_ms = 0;

  if (packet_ready) {
    uint8_t len = last_rx_len;
    uint8_t buf[32];
    memcpy(buf, last_pkt, len);
    packet_ready = false;

    if (buf[0] == 0xA0 && len >= 2) {
      if (buf[1] == 0x71 || buf[1] == 0x81) {
        DBG_PRINT('.');
      } else if (buf[1] != 0x71 && buf[1] != 0x81 && len >= 8) {
        uint8_t hdr  = buf[1];
        uint8_t btn1 = buf[2];
        uint8_t btn2 = buf[3];
        uint8_t rx   = buf[4];
        uint8_t ry   = buf[5];
        uint8_t lx   = buf[6];
        uint8_t ly   = buf[7];

        bool dpad_changed = ((hdr & 0x0F) != (prev_hdr & 0x0F));
        bool btn_changed  = (btn1 != prev_btn1) || (btn2 != prev_btn2);
        bool stick_moved  = (abs((int)rx - (int)prev_rx) > 4) ||
                            (abs((int)ry - (int)prev_ry) > 4) ||
                            (abs((int)lx - (int)prev_lx) > 4) ||
                            (abs((int)ly - (int)prev_ly) > 4);

        if ((dpad_changed || btn_changed || stick_moved) && (millis() - last_print_ms >= 20)) {
          last_print_ms = millis();
          prev_hdr      = hdr;
          prev_btn1     = btn1;
          prev_btn2     = btn2;
          prev_rx       = rx;
          prev_ry       = ry;
          prev_lx       = lx;
          prev_ly       = ly;

#ifdef DEBUG
          char btn_str[80];
          format_buttons(hdr, btn1, btn2, btn_str, sizeof(btn_str));
          DBG_PRINTF("[%02X %02X %02X] PRESSED: %-24s | RX:%3u RY:%3u LX:%3u LY:%3u",
                     hdr, btn1, btn2, btn_str, rx, ry, lx, ly);
#endif
        }
      }
    }
  }
}
