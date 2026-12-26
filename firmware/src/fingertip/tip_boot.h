// Shared by the fingertip firmware and its boot stub: a clean start, and the jump into ST's ROM bootloader.
// Flash: page 0 = stub (never touched by an update), from 0x08000800 = firmware with this in its vector table's
// unused words: 0x1C magic, 0x20 length, 0x24 CRC-32 of everything but the CRC word itself (tools/tip_image.py fills them in).
#pragma once
#include "stm32g0xx.h"

extern "C" const uint32_t g_pfnVectors[];

namespace tip {
constexpr uint32_t kApp = 0x08000800, kAppMax = 62 * 1024, kMagic = 0x33504954;  // "TIP3"
constexpr uint32_t kBootWord = 0x424F4F54;                                       // "BOOT"

// The ROM bootloader's Go command and the stub leave clocks and pins changed: put them back as after power-up.
inline void resetState() {
  SysTick->CTRL = 0;
  NVIC->ICER[0] = NVIC->ICPR[0] = 0xFFFFFFFF;
  SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
  RCC->CR |= RCC_CR_HSION;
  while (!(RCC->CR & RCC_CR_HSIRDY)) {
  }
  RCC->CFGR = 0;
  while (RCC->CFGR & RCC_CFGR_SWS) {
  }
  RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSIDIV);
  while (RCC->CR & RCC_CR_PLLRDY) {
  }
  RCC->PLLCFGR = 0x1000;
  RCC->CCIPR = 0;
  FLASH->ACR &= ~(FLASH_ACR_LATENCY | FLASH_ACR_PRFTEN);  // only now: at 64 MHz the flash needs its wait states
  RCC->APBRSTR1 = RCC->APBRSTR2 = 0xFFFFFFFF;
  RCC->APBRSTR1 = RCC->APBRSTR2 = 0;
  RCC->AHBRSTR = RCC_AHBRSTR_DMA1RST, RCC->AHBRSTR = 0;
  RCC->IOPRSTR = RCC_IOPRSTR_GPIOARST | RCC_IOPRSTR_GPIOBRST | RCC_IOPRSTR_GPIOCRST, RCC->IOPRSTR = 0;
  SCB->VTOR = reinterpret_cast<uint32_t>(g_pfnVectors);
}

inline bool uartQuiet(uint32_t (*now)(), uint32_t us) {  // waits until the PC has stopped sending; false = it never did
  const uint32_t t0 = now();
  for (uint32_t t = t0; now() - t < us;) {
    if (USART1->ISR & USART_ISR_RXNE_RXFNE) (void)USART1->RDR, t = now();
    if (now() - t0 > 1000000) return false;
  }
  return true;
}

[[noreturn]] inline void jump(uint32_t table) {
  const uint32_t* v = reinterpret_cast<const uint32_t*>(table);
  const uint32_t sp = v[0], pc = v[1];
  __asm volatile("msr msp, %0 \n bx %1" ::"r"(sp), "r"(pc));
  __builtin_unreachable();
}

[[noreturn]] inline void enterRom() {  // ST's loader listens on the same UART pins. AN2606: clocks off, no interrupt pending, but enabled
  resetState();
  RCC->IOPENR = 0, RCC->APBENR1 = 0, RCC->AHBENR = RCC_AHBENR_FLASHEN;
  RCC->APBENR2 = RCC_APBENR2_SYSCFGEN;
  (void)RCC->APBENR2;
  SYSCFG->CFGR1 = SYSCFG_CFGR1_MEM_MODE_0;
  SCB->VTOR = 0;  // as after a start from system memory
  __DSB();
  __enable_irq();
  jump(0x1FFF0000);
}
}  // namespace tip
