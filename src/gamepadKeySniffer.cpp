#include <Arduino.h>
#include <Adafruit_TinyUSB.h>

#define PIN_CSN   17  // ProMicro pin 017
#define PIN_SCK   20  // ProMicro pin 020
#define PIN_MOSI  22  // ProMicro pin 022
#define PIN_MISO  24  // ProMicro pin 024 (via 1 kOhm resistor to MOSI)

static uint8_t rx_buf[32];
static uint8_t tx_buf[32];
static uint8_t last_pkt[32];

volatile uint8_t count_07     = 0;
volatile bool    packet_ready = false;
volatile uint8_t last_rx_len  = 0;
volatile bool    tx_done      = false;
volatile uint8_t last_tx_type = 0x71;

static const uint8_t reply_72[22] = {
  0x72, 0x00, 0x00, 0x91, 0x6D, 0x12, 0x12,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static const uint8_t reply_82[22] = {
  0x82, 0x00, 0x00, 0x91, 0x6D, 0x12, 0x12,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static const uint8_t reply_0F[22] = {
  0x0F, 0x00, 0x00, 0x91, 0x6D, 0x12, 0x12,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

extern "C" void SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler(void) {
  if (NRF_SPIS1->EVENTS_ACQUIRED) {
    NRF_SPIS1->EVENTS_ACQUIRED = 0;
    NRF_SPIS1->RXD.PTR    = (uint32_t)rx_buf;
    NRF_SPIS1->RXD.MAXCNT = sizeof(rx_buf);
    NRF_SPIS1->TXD.PTR    = (uint32_t)tx_buf;
    NRF_SPIS1->TXD.MAXCNT = sizeof(tx_buf);
    NRF_SPIS1->TASKS_RELEASE = 1;
  }

  if (NRF_SPIS1->EVENTS_END) {
    NRF_SPIS1->EVENTS_END = 0;
    uint8_t len = NRF_SPIS1->RXD.AMOUNT;

    if (len > 0) {
      uint8_t cmd = rx_buf[0];

      if (cmd == 0xA0 && len >= 2) {
        last_tx_type = rx_buf[1];
      } else if (cmd == 0x20 && len >= 2 && rx_buf[1] == 0x0C) {
        tx_done      = false;
        last_tx_type = 0x71;
      } else if (cmd == 0xFD) {
        tx_done  = true;
        count_07 = 0;
      } else if (cmd == 0x27) {
        tx_done  = false;
        count_07 = 0;
      }

      if (cmd == 0x07 && tx_done) {
        count_07++;
        const uint8_t* rep = reply_72;
        if (last_tx_type == 0x81)      rep = reply_82;
        else if (last_tx_type == 0x0F) rep = reply_0F;
        memcpy(&tx_buf[1], rep, 22);
      } else if (cmd == 0x61 || cmd == 0x27) {
        tx_buf[1] = tx_done ? 0x60 : 0x0E;
      }

      if (!packet_ready && cmd == 0xA0) {
        memcpy(last_pkt, rx_buf, len);
        last_rx_len  = len;
        packet_ready = true;
      }
    }

    NRF_SPIS1->TASKS_ACQUIRE = 1;
  }
}

void setup_spis() {
  memset(tx_buf, 0x00, sizeof(tx_buf));
  tx_buf[1] = 0x0E;
  memcpy(&tx_buf[2], &reply_72[1], 21);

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

  NRF_SPIS1->INTENSET = SPIS_INTENSET_END_Msk | SPIS_INTENSET_ACQUIRED_Msk;
  NVIC_SetPriority(SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn, 1);
  NVIC_EnableIRQ(SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn);

  NRF_SPIS1->ENABLE        = (SPIS_ENABLE_ENABLE_Enabled << SPIS_ENABLE_ENABLE_Pos);
  NRF_SPIS1->TASKS_ACQUIRE = 1;
}

void setup() {
  Serial.begin(115200);
  setup_spis();
  Serial.println("Baseline + 07_polls Counter Ready! Power on G#2...");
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
          Serial.print("[07_polls=");
          Serial.print(count_07);
          Serial.print("] ");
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
