// Prints a message every second to THREE places:
//   1) USB serial (Serial)                 -> terminal on the PC, 115200
//   2) hardware UARTE1 on D3  (P0.20)      -> 115200 8N1
//   3) hardware UARTE0 on D10 (P0.09, NFC) -> 9600 8N1 (different speed on purpose)
// The LED on P0.15 toggles every second.
// P0.09 needs -DCONFIG_NFCT_PINS_AS_GPIOS in platformio.ini build_flags.

#include <Arduino.h>
#include <Adafruit_TinyUSB.h>  // enables the USB Serial
#include "nrf_gpio.h"

static constexpr uint32_t LED_PIN     = NRF_GPIO_PIN_MAP(0, 15);
static constexpr uint32_t UART1_TX    = NRF_GPIO_PIN_MAP(0, 20);  // D3
static constexpr uint32_t UART0_TX    = NRF_GPIO_PIN_MAP(0, 9);   // D10
static constexpr uint32_t UART1_BAUD  = UARTE_BAUDRATE_BAUDRATE_Baud115200;
static constexpr uint32_t UART0_BAUD  = UARTE_BAUDRATE_BAUDRATE_Baud9600;

static char msg[32];  // EasyDMA sends from RAM

static void uartInit(NRF_UARTE_Type* u, uint32_t txPin, uint32_t baudReg) {
  nrf_gpio_cfg_output(txPin);
  nrf_gpio_pin_set(txPin);  // idle level is high
  u->PSEL.TXD = txPin;
  u->PSEL.RXD = 0xFFFFFFFF;
  u->PSEL.CTS = 0xFFFFFFFF;
  u->PSEL.RTS = 0xFFFFFFFF;
  u->BAUDRATE = baudReg;
  u->ENABLE = UARTE_ENABLE_ENABLE_Enabled;
}

static void uartSend(NRF_UARTE_Type* u, int len) {
  u->EVENTS_ENDTX = 0;
  u->TXD.PTR = (uint32_t)msg;
  u->TXD.MAXCNT = len;
  u->TASKS_STARTTX = 1;
  while (!u->EVENTS_ENDTX) {
  }
}

void setup() {
  Serial.begin(115200);  // USB serial; the speed value is ignored by USB

  nrf_gpio_cfg_output(LED_PIN);

  uartInit(NRF_UARTE1, UART1_TX, UART1_BAUD);
  uartInit(NRF_UARTE0, UART0_TX, UART0_BAUD);
}

void loop() {
  static uint32_t n = 0;
  static bool ledState = false;

  int len = snprintf(msg, sizeof(msg), "hello %lu\r\n", (unsigned long)n++);

  Serial.print(msg);          // USB
  uartSend(NRF_UARTE1, len);  // D3,  115200
  uartSend(NRF_UARTE0, len);  // D10, 9600 (takes about 12 ms)

  if (ledState) {
    nrf_gpio_pin_set(LED_PIN);
  } else {
    nrf_gpio_pin_clear(LED_PIN);
  }
  ledState = !ledState;

  delay(1000);
}




// // Prints "hello N" every second to TWO places:
// //   1) USB serial (Serial)          -> open a terminal on the PC (115200)
// //   2) hardware UART on D3 (P0.20)  -> scope / USB-UART adapter, 115200 8N1
//
// #include <Arduino.h>
// #include <Adafruit_TinyUSB.h>  // enables the USB Serial
// #include "nrf_gpio.h"
//
// static constexpr uint32_t TX_PIN = NRF_GPIO_PIN_MAP(0, 20);  // D3
// static constexpr uint32_t LED_PIN = NRF_GPIO_PIN_MAP(0, 15); // no physical pin on PCB
// static constexpr uint32_t TEST_PIN = NRF_GPIO_PIN_MAP(0, 10); // D16
//
// static char msg[32];  // EasyDMA sends from RAM
//
// static void uartSend(int len) {
//   NRF_UARTE1->EVENTS_ENDTX = 0;
//   NRF_UARTE1->TXD.PTR = (uint32_t)msg;
//   NRF_UARTE1->TXD.MAXCNT = len;
//   NRF_UARTE1->TASKS_STARTTX = 1;
//   while (!NRF_UARTE1->EVENTS_ENDTX) {
//   }
// }
//
// void setup() {
//   Serial.begin(115200);  // USB serial; the speed value is ignored by USB
//
//   nrf_gpio_cfg_output(LED_PIN);
//   nrf_gpio_cfg_output(TEST_PIN);
//   nrf_gpio_cfg_output(TX_PIN);
//   nrf_gpio_pin_set(TX_PIN);
//   NRF_UARTE1->PSEL.TXD = TX_PIN;
//   NRF_UARTE1->PSEL.RXD = 0xFFFFFFFF;
//   NRF_UARTE1->PSEL.CTS = 0xFFFFFFFF;
//   NRF_UARTE1->PSEL.RTS = 0xFFFFFFFF;
//   NRF_UARTE1->BAUDRATE = UARTE_BAUDRATE_BAUDRATE_Baud115200;
//   NRF_UARTE1->ENABLE = UARTE_ENABLE_ENABLE_Enabled;
// }
//
// void loop() {
//   static uint32_t n = 0;
//   int len = snprintf(msg, sizeof(msg), "hello %lu\r\n", (unsigned long)n++);
//
//   Serial.print(msg);  // USB
//   uartSend(len);      // hardware UART on D3
//
//   static bool ledState = false;
//   if (ledState) {
//     nrf_gpio_pin_set(LED_PIN);
//     nrf_gpio_pin_set(TEST_PIN);
//   } else {
//     nrf_gpio_pin_clear(LED_PIN);
//     nrf_gpio_pin_clear(TEST_PIN);
//   }
//   ledState = !ledState;
//
//   delay(1000);
// }
//
//
//
//
// //
// // #include <Arduino.h>
// // #include <Adafruit_TinyUSB.h>
// // #include "nrf_gpio.h"
// // #define SERIAL_ENABLED
// //
// // static constexpr uint32_t LED_PIN = NRF_GPIO_PIN_MAP(0, 15);
// //
// // void setup() {
// //   nrf_gpio_cfg_output(LED_PIN);
// //
// //   #ifdef SERIAL_ENABLED
// //   Serial.begin(115200);
// //
// //   unsigned long start = millis();
// //   while (!Serial && (millis() - start < 3000)) {
// //     delay(10);
// //   }
// //
// //   Serial.println("nRF52840 USB Serial Ready!");
// //   #endif
// // }
// //
// // void loop() {
// //   // Blink onboard LED every 500ms
// //   static unsigned long lastBlink = 0;
// //   static bool ledState = false;
// //   if (millis() - lastBlink >= 1000) {
// //     lastBlink = millis();
// //     ledState = !ledState;
// //     if (ledState) {
// //       nrf_gpio_pin_set(LED_PIN);
// //     } else {
// //       nrf_gpio_pin_clear(LED_PIN);
// //     }
// //   }
// //
// //   #ifdef SERIAL_ENABLED
// //   // Echo anything typed into the serial monitor
// //   if (Serial.available()) {
// //     String input = Serial.readStringUntil('\n');
// //     input.trim();
// //     Serial.print("You sent: ");
// //     Serial.println(input);
// //   }
// //
// //   // Print a heartbeat every 1000ms
// //   static unsigned long lastTick = 0;
// //   if (millis() - lastTick >= 1000) {
// //     lastTick = millis();
// //     Serial.print("Uptime (s): ");
// //     Serial.println(lastTick / 1000);
// //   }
// //   #endif
// // }