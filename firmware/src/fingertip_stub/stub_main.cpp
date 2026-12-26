// Boot stub of the fingertip (page 0, 2 KB). It is written once and no update touches it, so a closed tip can always be updated:
// at power-up it listens 100 ms for "BOOT" (2 Mbaud), then starts the firmware if its CRC is right. If not, it keeps
// listening. KEEP IT FROZEN: the bytes that go on a tip are stub.hex. How to change it: firmware/README.md.
#include "../fingertip/tip_boot.h"

static uint32_t micros() { return TIM2->CNT; }

static uint32_t crc32(uint32_t c, const uint8_t* p, uint32_t n) {
  while (n--) {
    c ^= *p++;
    for (int k = 0; k < 8; k++) c = c >> 1 ^ (0xEDB88320 & (0u - (c & 1)));
  }
  return c;
}

// A power cut can leave a flash word that is neither old nor new. Reading it raises an NMI, whose default handler hangs for ever.
static volatile bool brokenWord;
extern "C" void NMI_Handler() {
  FLASH->ECCR = FLASH_ECCR_ECCD;
  brokenWord = true;
}

static bool appGood() {
  brokenWord = false;
  const uint32_t* v = reinterpret_cast<const uint32_t*>(tip::kApp);
  const uint32_t len = v[8];
  if (v[7] != tip::kMagic || len < 0xC0 || len > tip::kAppMax || len & 7) return false;
  if (v[0] >> 16 != 0x2000 || v[1] < tip::kApp || v[1] >= tip::kApp + len) return false;
  const uint8_t* p = reinterpret_cast<const uint8_t*>(tip::kApp);
  return ~crc32(crc32(0xFFFFFFFF, p, 0x24), p + 0x28, len - 0x28) == v[9] && !brokenWord;
}

static void listen() {  // one look at the UART; on "BOOT": answer, then into the ROM bootloader
  static uint32_t word;
  if (!(USART1->ISR & USART_ISR_RXNE_RXFNE)) return;
  word = word << 8 | (USART1->RDR & 0xFF);
  if (word != tip::kBootWord) return;
  for (const char* s = "boot\n"; *s; s++) {
    while (!(USART1->ISR & USART_ISR_TXE_TXFNF)) {
    }
    USART1->TDR = *s;
  }
  while (!(USART1->ISR & USART_ISR_TC)) {
  }
  word = 0;
  if (tip::uartQuiet(micros, 50000)) tip::enterRom();
}

int main() {
  tip::resetState();  // 16 MHz from the internal oscillator is enough
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
  RCC->APBENR1 |= RCC_APBENR1_TIM2EN;
  RCC->APBENR2 |= RCC_APBENR2_SYSCFGEN | RCC_APBENR2_USART1EN;
  (void)RCC->APBENR2;
  TIM2->PSC = 15;  // microseconds
  TIM2->ARR = 0xFFFFFFFF;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CR1 = TIM_CR1_CEN;
  SYSCFG->CFGR1 |= SYSCFG_CFGR1_PA11_RMP | SYSCFG_CFGR1_PA12_RMP;  // package pins 18/19 = PA9/PA10
  GPIOA->PUPDR |= 1u << 20;                                         // RX idles high without a cable
  GPIOA->AFR[1] |= 1u << 4 | 1u << 8;
  GPIOA->MODER = (GPIOA->MODER & ~(0xFu << 18)) | 0xAu << 18;
  USART1->BRR = 16;  // 2 Mbaud = 2 x 16 MHz / 16
  USART1->CR3 = USART_CR3_OVRDIS;
  USART1->CR1 = USART_CR1_FIFOEN | USART_CR1_OVER8;
  USART1->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
  while (micros() < 100000) listen();
  while (!appGood())
    for (const uint32_t t = micros(); micros() - t < 1000000;) listen();
  tip::resetState();
  tip::jump(tip::kApp);
}
