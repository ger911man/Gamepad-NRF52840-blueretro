#pragma once
// TX-only debug output on the hardware UARTE1 peripheral (EasyDMA).
// - works on any pin (raw nRF pin number from NRF_GPIO_PIN_MAP)
// - does not disable interrupts, so it is safe to use together with BLE
// - format: 8N1, no flow control
//
// Usage:
//   dbg::begin(NRF_GPIO_PIN_MAP(0, 20), UARTE_BAUDRATE_BAUDRATE_Baud115200);
//   dbg::printf("hello %d\r\n", 42);

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include "nrf_gpio.h"

namespace dbg {

static constexpr uint32_t PIN_UNUSED = 0xFFFFFFFF;
static constexpr size_t BUF_SIZE = 96;

// EasyDMA needs the data in RAM, so we always copy into this buffer.
static uint8_t txBuf[BUF_SIZE];

inline void setBaud(uint32_t baudRegValue) {
  NRF_UARTE1->ENABLE = UARTE_ENABLE_ENABLE_Disabled;
  NRF_UARTE1->BAUDRATE = baudRegValue;
  NRF_UARTE1->ENABLE = UARTE_ENABLE_ENABLE_Enabled;
}

inline void begin(uint32_t txPin, uint32_t baudRegValue) {
  nrf_gpio_cfg_output(txPin);
  nrf_gpio_pin_set(txPin);  // UART idle level is high

  NRF_UARTE1->ENABLE = UARTE_ENABLE_ENABLE_Disabled;
  NRF_UARTE1->PSEL.TXD = txPin;
  NRF_UARTE1->PSEL.RXD = PIN_UNUSED;
  NRF_UARTE1->PSEL.CTS = PIN_UNUSED;
  NRF_UARTE1->PSEL.RTS = PIN_UNUSED;
  NRF_UARTE1->CONFIG = 0;  // no flow control, no parity, 1 stop bit
  NRF_UARTE1->BAUDRATE = baudRegValue;
  NRF_UARTE1->ENABLE = UARTE_ENABLE_ENABLE_Enabled;
}

// Sends 'len' bytes and waits until they are on the wire.
inline void write(const uint8_t* data, size_t len) {
  if (len == 0) return;
  if (len > BUF_SIZE) len = BUF_SIZE;
  memcpy(txBuf, data, len);

  NRF_UARTE1->EVENTS_ENDTX = 0;
  NRF_UARTE1->EVENTS_TXSTOPPED = 0;
  NRF_UARTE1->TXD.PTR = (uint32_t)txBuf;
  NRF_UARTE1->TXD.MAXCNT = len;
  NRF_UARTE1->TASKS_STARTTX = 1;

  uint32_t t0 = millis();
  while (!NRF_UARTE1->EVENTS_ENDTX && (millis() - t0) < 200) {
  }
  NRF_UARTE1->TASKS_STOPTX = 1;  // finishes the current byte, then stops
  t0 = millis();
  while (!NRF_UARTE1->EVENTS_TXSTOPPED && (millis() - t0) < 200) {
  }
}

inline void printf(const char* fmt, ...) {
  char line[BUF_SIZE];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  if (n < 0) return;
  if ((size_t)n >= sizeof(line)) n = sizeof(line) - 1;
  write((const uint8_t*)line, (size_t)n);
}

}  // namespace dbg
