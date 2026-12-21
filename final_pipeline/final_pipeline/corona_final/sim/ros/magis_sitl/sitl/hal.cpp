
#include <cstdio>
#include <cstring>
#include <sys/mman.h>

#include "platform.h"
#include "drivers/system.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/pwm_output.h"
#include "drivers/pwm_rx.h"
#include "drivers/light_led.h"
#include "drivers/ina219.h"
#include "drivers/flash.h"
#include "drivers/flash_m25p16.h"
#include "drivers/display_ug2864hsweg01.h"
#include "drivers/bus_i2c.h"
#include "drivers/ranging_vl53l0x.h"

#include "hal.h"
#include "tcp_serial.h"

namespace {

constexpr uintptr_t kFlashBase   = 0x08000000u;
constexpr size_t    kFlashSize   = FLASH_SIZE * 1024u;
constexpr size_t    kFlashPage   = 0x800u;

struct Region { uintptr_t base; size_t size; const char *name; };
const Region kRegions[] = {
  { kFlashBase,  kFlashSize,  "flash" },
  { 0x1FFFF000u, 0x1000u,     "system memory / unique ID" },
  { 0x40000000u, 0x10100000u, "peripherals (APB/AHB/GPIO/ADC)" },
  { 0xE0000000u, 0x00100000u, "Cortex-M core peripherals" },
};

bool g_mapped = false;

__attribute__((constructor)) void hal_map_memory() {
  for (const Region &r : kRegions) {
    void *want = reinterpret_cast<void *>(r.base);
    void *got = mmap(want, r.size, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE | MAP_FIXED_NOREPLACE, -1, 0);
    if (got != want) {
      std::fprintf(stderr, "[magis_sitl] FATAL: cannot map %s at 0x%08lx\n", r.name,
                   static_cast<unsigned long>(r.base));
      return;
    }
  }
  std::memset(reinterpret_cast<void *>(kFlashBase), 0xFF, kFlashSize);
  g_mapped = true;
}

uint64_t g_time_us = 0;
uint16_t g_motor[MAX_MOTORS] = { 1000, 1000, 1000, 1000 };
uint16_t g_battery_dV = 41;
uint16_t g_battery_mV = 4100;

}

bool hal_memory_ok() { return g_mapped; }
void hal_set_time_us(uint64_t t) { g_time_us = t; }
uint64_t hal_time_us() { return g_time_us; }
uint16_t hal_motor(int i) { return g_motor[i]; }
void hal_set_battery_dV(uint16_t dV) { g_battery_dV = dV; g_battery_mV = (uint16_t)(dV * 100); }
void hal_set_battery_mV(uint16_t mV) { g_battery_mV = mV; g_battery_dV = (uint16_t)(mV / 100); }

uint32_t micros(void) { return static_cast<uint32_t>(g_time_us); }
uint32_t millis(void) { return static_cast<uint32_t>(g_time_us / 1000u); }
void delay(uint32_t ms) { g_time_us += static_cast<uint64_t>(ms) * 1000u; }

void failureMode(uint16_t mode) {
  std::fprintf(stderr, "[magis_sitl] firmware failureMode(0x%04x)\n", mode);
}
void systemReset(void) { std::fprintf(stderr, "[magis_sitl] firmware requested systemReset (ignored)\n"); }
void systemResetToBootloader(void) { std::fprintf(stderr, "[magis_sitl] bootloader reset ignored\n"); }

void FLASH_Unlock(void) {}
void FLASH_Lock(void) {}
void FLASH_ClearFlag(uint32_t) {}
FLASH_Status FLASH_ErasePage(uint32_t Page_Address) {
  uintptr_t a = Page_Address & ~(kFlashPage - 1);
  if (a < kFlashBase || a + kFlashPage > kFlashBase + kFlashSize) return FLASH_ERROR_PROGRAM;
  std::memset(reinterpret_cast<void *>(a), 0xFF, kFlashPage);
  return FLASH_COMPLETE;
}
FLASH_Status FLASH_ProgramWord(uint32_t Address, uint32_t Data) {
  if (Address < kFlashBase || Address + 4 > kFlashBase + kFlashSize) return FLASH_ERROR_PROGRAM;
  *reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>(Address)) = Data;
  return FLASH_COMPLETE;
}

void pwmWriteMotor(uint8_t index, uint16_t value) {
  if (index < MAX_MOTORS) g_motor[index] = value;
}
void pwmCompleteOneshotMotorUpdate(uint8_t) {}
void pwmShutdownPulsesForAllMotors(uint8_t motorCount) {
  for (uint8_t i = 0; i < motorCount && i < MAX_MOTORS; i++) g_motor[i] = 1000;
}

uint16_t bus_voltage(void) { return g_battery_dV; }
int16_t shunt_voltage(void) { return 0; }


#if __has_include("drivers/tof_manager.h")
#include "drivers/tof_manager.h"
#include "drivers/tof_manager_l1x.h"
extern "C" {
#include "common/color.h"
#include "drivers/light_ws2811strip.h"
}
bool INA219_ReadBus_mV(uint16_t *busMv) { *busMv = g_battery_mV; return true; }
bool INA219_ReadShunt_10uV(int16_t *shunt10uV) { *shunt10uV = 0; return true; }
const tofEntry_t *tofManagerEntry(tofId_e) { return nullptr; }
const tofEntry_t *tofL1xEntry(tofId_e) { return nullptr; }
void tofManagerPollDown(void) {}
void tofManagerPollSides(void) {}
void tofL1xPollDown(void) {}
void tofL1xPollSides(void) {}
bool tofDownNew(void) { return false; }
void tofDownClearNew(void) {}
bool tofDownOutOfRange(void) { return true; }
void tofDownReseed(void) {}
uint16_t tofDownFiltMm(void) { return 0; }
uint16_t tofDownRawMm(void) { return 0; }
bool tofL1xDownNew(void) { return false; }
void tofL1xDownClearNew(void) {}
bool tofL1xDownOutOfRange(void) { return true; }
uint16_t tofL1xDownRangeMm(void) { return 0; }
extern "C" {
uint8_t ledStripDMABuffer[WS2811_DMA_BUFFER_SIZE];
volatile uint8_t ws2811LedDataTransferInProgress = 0;
void ws2811LedStripDMAEnable(void) {}
}
const uint8_t multiWiiFont[][5] = {{0}};
bool i2c_OLED_send_run(uint8_t, uint8_t, uint8_t *, uint8_t) { return true; }
#endif

uint16_t pwmRead(uint8_t) { return 0; }
uint16_t ppmRead(uint8_t) { return 0; }
bool isPPMDataBeingReceived(void) { return false; }
void resetPPMDataReceivedState(void) {}
bool isPWMDataBeingReceived(void) { return false; }

serialPort_t *uartOpen(USART_TypeDef *USARTx, serialReceiveCallbackPtr, uint32_t baudRate, portMode_t mode,
                       portOptions_t options) {
  if (USARTx == USART1) return tcp_serial_open(baudRate, mode, options);
  return nullptr;
}

uint16_t i2cGetErrorCounter(void) { return 0; }
void ledOperator(uint32_t, uint32_t) {}
void i2c_OLED_set_xy(uint8_t, uint8_t) {}
void i2c_OLED_send_string(const char *) {}
void i2c_OLED_clear_display_quick(void) {}
#if __has_include("drivers/ranging_vl53l1x.h")
int16_t LaserSensor::startRanging() { return 0; }
#endif

static const flashGeometry_t kNoFlash = { 0, 0, 0, 0, 0 };
const flashGeometry_t *m25p16_getGeometry() { return &kNoFlash; }
bool m25p16_isReady() { return true; }
void m25p16_eraseCompletely() {}
void m25p16_pageProgramBegin(uint32_t) {}
void m25p16_pageProgramContinue(const uint8_t *, int) {}
void m25p16_pageProgramFinish() {}
int m25p16_readBytes(uint32_t, uint8_t *, int) { return 0; }
