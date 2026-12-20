#include <Arduino.h>
#include <Adafruit_TinyUSB.h>

#define PIN_CSN   17  // ProMicro pin 017
#define PIN_SCK   20  // ProMicro pin 020
#define PIN_MOSI  22  // ProMicro pin 022
#define PIN_MISO  24  // ProMicro pin 024 (via series resistor to MOSI)

static uint8_t rx_buf[32];
static uint8_t tx_buf[32];
static uint8_t last_pkt[32];

volatile bool    packet_ready = false;
volatile uint8_t last_rx_len  = 0;
volatile uint8_t last_tx_type = 0x71;
volatile bool    tx_done      = false;

extern "C" void SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler(void) {
  if (NRF_SPIS1->EVENTS_END) {
    NRF_SPIS1->EVENTS_END = 0;
    uint8_t len = NRF_SPIS1->RXD.AMOUNT;

    if (len > 0) {
      uint8_t cmd = rx_buf[0];

      if (cmd == 0xA0 && len >= 2) {
        // Packet loaded for TX -> stage STATUS = 0x60 immediately
        last_tx_type = rx_buf[1];
        tx_done      = true;
        tx_buf[1]    = 0x60;
      } else if (cmd == 0x07 && tx_done) {
        // Gamepad just read STATUS = 0x60 -> stage ACK payload byte 0 for upcoming 0x61 read
        tx_buf[1] = (last_tx_type == 0x0F) ? 0x0F : 0x72;
      } else if (cmd == 0x61 || cmd == 0x27) {
        // After 0x61 payload read or 0x27 IRQ clear -> restore idle STATUS = 0x0E
        tx_done   = false;
        tx_buf[1] = 0x0E;
      }

      if (!packet_ready && cmd == 0xA0) {
        memcpy(last_pkt, rx_buf, len);
        last_rx_len  = len;
        packet_ready = true;
      }
    }

    // Re-arm EasyDMA immediately in 1 step (no EVENTS_ACQUIRED round-trip)
    NRF_SPIS1->RXD.PTR    = (uint32_t)rx_buf;
    NRF_SPIS1->RXD.MAXCNT = sizeof(rx_buf);
    NRF_SPIS1->TXD.PTR    = (uint32_t)tx_buf;
    NRF_SPIS1->TXD.MAXCNT = sizeof(tx_buf);
    NRF_SPIS1->TASKS_RELEASE = 1;
  }
}

void setup_spis() {
  memset(tx_buf, 0x00, sizeof(tx_buf));
  tx_buf[1] = 0x0E; // Idle STATUS

  // Pre-load paired ID bytes [2..7] once and never overwrite them:
  // Full 7-byte 0x61 reply = { tx_buf[1], 0x00, 0x00, 0x91, 0x6D, 0x12, 0x12 }
  tx_buf[2] = 0x00;
  tx_buf[3] = 0x00;
  tx_buf[4] = 0x91;
  tx_buf[5] = 0x6D;
  tx_buf[6] = 0x12;
  tx_buf[7] = 0x12;

  NRF_P0->PIN_CNF[PIN_MISO] = (GPIO_PIN_CNF_DIR_Output  << GPIO_PIN_CNF_DIR_Pos) |
                              (GPIO_PIN_CNF_DRIVE_H0H1 << GPIO_PIN_CNF_DRIVE_Pos);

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

  // Set initial EasyDMA buffer pointers before releasing semaphore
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

void setup() {
  Serial.begin(115200);
  setup_spis();
  Serial.println("Phase-Locked Sync Test Ready!");
}

void loop() {
  static uint8_t prev_btn1 = 0xFF;
  static uint8_t prev_btn2 = 0xFF;

  if (packet_ready) {
    uint8_t len = last_rx_len;
    uint8_t buf[32];
    memcpy(buf, last_pkt, len);
    packet_ready = false;

    if (buf[0] == 0xA0 && len >= 2) {
      if (buf[1] == 0x71 || buf[1] == 0x81) {
        Serial.print('.');
      } else if (buf[1] == 0x0F && len >= 8) {
        if (buf[2] != prev_btn1 || buf[3] != prev_btn2) {
          prev_btn1 = buf[2];
          prev_btn2 = buf[3];
          Serial.println();
          for (uint8_t i = 0; i < 8; i++) {
            if (buf[i] < 0x10) Serial.print('0');
            Serial.print(buf[i], HEX);
            Serial.print(' ');
          }
          Serial.println();
        }
      }
    }
  }
}
