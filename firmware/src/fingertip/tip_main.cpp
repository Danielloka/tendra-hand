// Fingertip v3 firmware: STM32G031G8U6 inside the tip (hardware/electronics/fingertip_v3_flex).
// Reads the 8 x 11 touch grid (ADC), 4 Hall chips and the accelerometer (I2C), streams frames over the UART.
// No motors here. Silent until the PC sends a command:
//   'S' start stream   'X' stop   'I' print info   'R' reset the sensors   "BOOT" jump to ST's UART bootloader
// Updates: tendra.tip_update. The boot stub (../fingertip_stub, its own page) listens 100 ms at every power-up before this
// firmware starts, so a tip whose firmware hangs or is half written can still be updated. Don't press the pad meanwhile
// (row R3 shares a pin with the ROM's second UART).
#include <string.h>

#include <initializer_list>

#include "stm32g0xx.h"
#include "tip_boot.h"
#include "tip_frame.h"

#ifndef TIP_FAST  // 0: 400 kHz bus for bring-up. 1: 1 MHz, only after looking at the rise time on a scope
#define TIP_FAST 0
#endif
constexpr uint32_t kBaud = 2000000, kFrameUs = TIP_FAST ? 2000 : 3333, kSettleUs = 3;
constexpr uint8_t kHallAddr[4] = {0x35, 0x22, 0x78, 0x44}, kImu = 0x6A;

struct Pin {
  GPIO_TypeDef* port;
  uint8_t n;
};
// row i -> pin; must match layout.py (ROWP, ROW_ORDER), checked by software/tests/test_fingertip.py
const Pin kRow[tip::kRows] = {{GPIOC, 6}, {GPIOA, 8}, {GPIOB, 1}, {GPIOA, 3}, {GPIOA, 13}, {GPIOA, 14},
                              {GPIOA, 15}, {GPIOB, 3}, {GPIOB, 4}, {GPIOB, 5}, {GPIOB, 6}};
// columns 0..7 = ADC channels 8 7 6 5 4 2 1 0 = pins PB0 PA7 PA6 PA5 PA4 PA2 PA1 PA0, scanned backwards (PA3 has no pull-down: ST bootloaders before V5.3 would hang)

static uint32_t micros() { return TIM2->CNT; }
static void wait(uint32_t us) {
  const uint32_t t = micros();
  while (micros() - t < us) {
  }
}
static void mode(Pin p, uint32_t m) { p.port->MODER = (p.port->MODER & ~(3u << (2 * p.n))) | (m << (2 * p.n)); }
static void put(Pin p, bool v) { p.port->BSRR = v ? 1u << p.n : 1u << (p.n + 16); }
static void alt(Pin p, uint32_t af) {
  const int s = 4 * (p.n & 7);
  p.port->AFR[p.n >> 3] = (p.port->AFR[p.n >> 3] & ~(15u << s)) | (af << s);
  mode(p, 2);
}

static void clocks() {
  tip::resetState();
  FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_1 | FLASH_ACR_PRFTEN;  // 2 wait states
  while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_1) {
  }
  RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI | (8u << RCC_PLLCFGR_PLLN_Pos) | (1u << RCC_PLLCFGR_PLLR_Pos) | RCC_PLLCFGR_PLLREN;
  RCC->CR |= RCC_CR_PLLON;  // 16 MHz x 8 / 2 = 64 MHz
  while (!(RCC->CR & RCC_CR_PLLRDY)) {
  }
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_1;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_1) {
  }
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN;
  RCC->AHBENR |= RCC_AHBENR_DMA1EN;
  RCC->APBENR1 |= RCC_APBENR1_TIM2EN | RCC_APBENR1_I2C1EN;
  RCC->APBENR2 |= RCC_APBENR2_SYSCFGEN | RCC_APBENR2_USART1EN | RCC_APBENR2_ADCEN;
  (void)RCC->APBENR2;
  TIM2->PSC = 63;  // microseconds
  TIM2->ARR = 0xFFFFFFFF;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CR1 = TIM_CR1_CEN;
}

// ---------------------------------------------------------------- UART (TX by DMA, so sending costs no time)
static uint8_t txBuf[2][tip::kMaxFrame];
static void uartInit() {
  SYSCFG->CFGR1 |= SYSCFG_CFGR1_PA11_RMP | SYSCFG_CFGR1_PA12_RMP;  // package pins 18/19 = PA9/PA10
  GPIOA->PUPDR |= 1u << 20;                                         // RX idles high without a cable
  alt({GPIOA, 9}, 1), alt({GPIOA, 10}, 1);
  USART1->BRR = 64000000 / kBaud;
  USART1->CR3 = USART_CR3_DMAT | USART_CR3_OVRDIS;
  USART1->CR1 = USART_CR1_FIFOEN;  // 8 bytes: commands can arrive while a frame is being measured
  USART1->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
  DMAMUX1_Channel1->CCR = 51;  // USART1_TX
  DMA1_Channel2->CPAR = reinterpret_cast<uint32_t>(&USART1->TDR);
}
static bool txBusy() { return (DMA1_Channel2->CCR & DMA_CCR_EN) && DMA1_Channel2->CNDTR; }
static void send(const uint8_t* p, size_t n) {
  while (txBusy()) {
  }
  DMA1_Channel2->CCR = 0;
  DMA1_Channel2->CMAR = reinterpret_cast<uint32_t>(p);
  DMA1_Channel2->CNDTR = n;
  DMA1_Channel2->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;
}

// ---------------------------------------------------------------- touch grid
static uint16_t adcBuf[tip::kCols];
static bool touchOk;
template <class F>
static bool until(F done, uint32_t us) {
  const uint32_t t = micros();
  while (!done())
    if (micros() - t > us) return false;
  return true;
}
static void touchInit() {
  for (const Pin& r : kRow) put(r, false), mode(r, 1);
  GPIOA->MODER |= 0xFF3F, GPIOB->MODER |= 3;  // columns analog
  ADC1->CR = ADC_CR_ADVREGEN;
  wait(30);
  ADC1->CFGR2 = (1u << ADC_CFGR2_CKMODE_Pos) | (1u << ADC_CFGR2_OVSR_Pos) | ADC_CFGR2_OVSE;  // 32 MHz, 4 samples summed
  ADC1->CR |= ADC_CR_ADCAL;
  touchOk = until([] { return !(ADC1->CR & ADC_CR_ADCAL); }, 1000);
  wait(2);
  auto ready = [] {  // the ADC confirms every change of the scan
    touchOk &= until([] { return (ADC1->ISR & ADC_ISR_CCRDY) != 0; }, 1000);
    ADC1->ISR = ADC_ISR_CCRDY;
  };
  ADC1->ISR = ADC_ISR_CCRDY;
  ADC1->CFGR1 = ADC_CFGR1_DMAEN | ADC_CFGR1_DMACFG | ADC_CFGR1_SCANDIR;
  ready();
  ADC1->SMPR = 3;  // 12.5 clocks
  ADC1->CHSELR = 0x1F7;
  ready();
  ADC1->ISR = ADC_ISR_ADRDY;
  ADC1->CR |= ADC_CR_ADEN;
  touchOk &= until([] { return (ADC1->ISR & ADC_ISR_ADRDY) != 0; }, 1000);
  DMAMUX1_Channel0->CCR = 5;  // ADC1
  DMA1_Channel1->CPAR = reinterpret_cast<uint32_t>(&ADC1->DR);
}
static bool touchScan(uint16_t out[tip::kRows][tip::kCols]) {
  static uint32_t shortedAt;
  static bool shorted;  // metal on the bare grid: rest a second, so the pins don't carry the current all the time
  if (shorted && micros() - shortedAt < 1000000) return false;
  shorted = false;
  for (int i = 0; i < tip::kRows; i++) {
    put(kRow[i], true);  // one row at the supply, the others at ground: no ghost touches
    wait(kSettleUs);
    if (!(kRow[i].port->IDR & (1u << kRow[i].n))) {  // the pin can't pull the row up
      put(kRow[i], false);
      shorted = true, shortedAt = micros();
      return false;
    }
    DMA1_Channel1->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF1;
    DMA1_Channel1->CMAR = reinterpret_cast<uint32_t>(adcBuf);
    DMA1_Channel1->CNDTR = tip::kCols;
    DMA1_Channel1->CCR = DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_MINC | DMA_CCR_EN;
    ADC1->CR |= ADC_CR_ADSTART;
    const bool ok = until([] { return (DMA1->ISR & DMA_ISR_TCIF1) != 0; }, 200);
    put(kRow[i], false);
    if (!ok) {  // stop and clear, so the next scan starts fresh
      ADC1->CR |= ADC_CR_ADSTP;
      until([] { return !(ADC1->CR & ADC_CR_ADSTP); }, 100);
      ADC1->ISR = 0xFFFFFFFF;
      return false;
    }
    memcpy(out[i], adcBuf, sizeof adcBuf);
  }
  return true;
}

// ---------------------------------------------------------------- I2C (every wait has a limit)
constexpr Pin kSda{GPIOB, 7}, kScl{GPIOB, 8};
static void i2cInit() {
  I2C1->CR1 = 0;
  for (Pin p : {kSda, kScl}) p.port->OTYPER |= 1u << p.n, alt(p, 6);
#if TIP_FAST
  SYSCFG->CFGR1 |= SYSCFG_CFGR1_I2C_PB7_FMP | SYSCFG_CFGR1_I2C_PB8_FMP;
  I2C1->TIMINGR = (1u << 28) | (1u << 20) | (12u << 8) | 15u;  // about 0.9 MHz: high time >= 0.4 us for the Hall chips
#else
  I2C1->TIMINGR = (3u << 28) | (3u << 20) | (1u << 16) | (12u << 8) | 23u;  // about 400 kHz
#endif
  I2C1->CR1 = I2C_CR1_PE;
}
static bool waitFlag(uint32_t f) {
  const uint32_t t = micros();
  while (!(I2C1->ISR & f)) {
    if ((I2C1->ISR & (I2C_ISR_NACKF | I2C_ISR_ARLO)) || micros() - t > 400) return false;
  }
  return true;
}
static bool finish(bool ok) {
  const bool nack = I2C1->ISR & I2C_ISR_NACKF;  // the hardware then sends the stop by itself: let it
  const bool stopped = until([] { return (I2C1->ISR & I2C_ISR_STOPF) != 0; }, ok || nack ? 400 : 0);
  ok = ok && stopped && !(I2C1->ISR & I2C_ISR_NACKF);
  I2C1->ICR = 0x3F38;
  I2C1->ISR = I2C_ISR_TXE;
  if (!stopped) i2cInit();  // releases the lines
  return ok;
}
static bool i2cWrite(uint8_t a, const uint8_t* d, uint8_t n) {
  I2C1->CR2 = (a << 1) | (n << 16) | I2C_CR2_AUTOEND | I2C_CR2_START;
  bool ok = true;
  for (int i = 0; ok && i < n; i++)
    if ((ok = waitFlag(I2C_ISR_TXIS))) I2C1->TXDR = d[i];
  return finish(ok);
}
static bool i2cRead(uint8_t a, uint8_t* d, uint8_t n) {
  I2C1->CR2 = (a << 1) | (n << 16) | I2C_CR2_RD_WRN | I2C_CR2_AUTOEND | I2C_CR2_START;
  bool ok = true;
  for (int i = 0; ok && i < n; i++)
    if ((ok = waitFlag(I2C_ISR_RXNE))) d[i] = I2C1->RXDR;
  return finish(ok);
}
static bool reg(uint8_t a, uint8_t r, uint8_t v) {
  const uint8_t d[2] = {r, v};
  return i2cWrite(a, d, 2);
}
static bool regs(uint8_t a, uint8_t r, uint8_t* d, uint8_t n) { return i2cWrite(a, &r, 1) && i2cRead(a, d, n); }

static void hallBusReset() {  // user manual: S FF P, S FF P, S 00 P, S 00 P, then 30 us. Bit-banged, all chips hear it
  I2C1->CR1 = 0;
  for (Pin p : {kSda, kScl}) p.port->OTYPER |= 1u << p.n, put(p, true), mode(p, 1);
  wait(10);
  for (int k = 0; k < 4; k++) {
    put(kSda, false), wait(2), put(kScl, false), wait(2);
    for (int i = 0; i < 9; i++) put(kSda, k < 2 || i == 8), wait(2), put(kScl, true), wait(2), put(kScl, false), wait(2);
    put(kSda, false), wait(2), put(kScl, true), wait(2), put(kSda, true), wait(5);
  }
  wait(60);
  i2cInit();
}

static uint8_t found, lastFrm[4];  // found: bits 0..3 Hall chips, bit 4 IMU
static uint8_t badReads[5];        // in a row, same order
static void hallConfig(int i) {
  lastFrm[i] = 0xFF;
  // 10H: temperature on, trigger the next conversion after a read of 05H, full range (+-160 mT)
  const bool ok = reg(kHallAddr[i], 0x11, tip::hallMod1(i)) && reg(kHallAddr[i], 0x10, 0x21);
  found = ok ? found | 1u << i : found & ~(1u << i);
  uint8_t r[7];
  if (ok) i2cRead(kHallAddr[i], r, 7);  // starts the first conversion
}
static void imuConfig() {
  constexpr uint8_t odr = TIP_FAST ? 9 : 8;  // 3.33 or 1.66 kHz, +-8 g
  uint8_t id = 0;
  const bool ok = regs(kImu, 0x0F, &id, 1) && id == 0x6C && reg(kImu, 0x12, 0x44) && reg(kImu, 0x10, odr << 4 | 0x0C) &&
                  reg(kImu, 0x09, odr) && reg(kImu, 0x0A, 0x06);
  found = ok ? found | 0x10 : found & ~0x10;
}
static void sensorsInit() {
  hallBusReset();
  for (int k = 0; k < 2; k++)  // twice: a chip without its setting still pulls SCL low for 2 us per sample and can spoil a start
    for (int i = 0; i < 4; i++)
      if (!k || !(found >> i & 1)) hallConfig(i);
  imuConfig();
}
static void heal() {  // a chip that lost its setting (power dip) or was missed at start gets it again, once a second
  static uint32_t last;
  static int turn;  // everyone gets a turn, also behind a dead chip
  if (micros() - last < 1000000) return;
  for (int j = 0; j < 5; j++) {
    const int i = (turn + j) % 5;
    if (badReads[i] < 10) continue;
    last = micros();
    turn = i + 1;
    memset(badReads, 0, sizeof badReads);
    sensorsInit();  // always the bus reset too (2 ms): a Hall chip with a damaged setting lets go of the bus until it hears one
    return;  // one per second: a dead chip must not stall the stream
  }
}

static void hallRead(tip::Hall* h) {
  for (int i = 0; i < 4; i++) {
    uint8_t r[7];
    if ((found >> i & 1) && i2cRead(kHallAddr[i], r, 7)) {
      h[i] = tip::decodeHall(r, lastFrm[i]);
      lastFrm[i] = r[6] & 3;
    } else {
      h[i] = {0, 0, 0, 0, 1};
    }
    const bool bad = h[i].status == 1 || h[i].status == 2 || h[i].status == 3;
    badReads[i] = bad ? badReads[i] + (badReads[i] < 255) : 0;
  }
}
static void imuRead(tip::Frame& f) {
  uint8_t s[2];
  f.n_imu = 0;
  if (!(found & 0x10) || !regs(kImu, 0x3A, s, 2)) {
    f.flags |= 1;
    badReads[4] += badReads[4] < 255;
    return;
  }
  int n = s[0] | (s[1] & 3) << 8;
  if (s[1] & 0x40) f.flags |= 2;
  if (n > tip::kMaxImu) n = tip::kMaxImu;  // the rest comes next time
  static uint8_t b[7 * tip::kMaxImu];
  if (!n) {  // a few samples are due every frame: silence for long = it lost its setting
    badReads[4] += badReads[4] < 255;
    if (badReads[4] >= 10) f.flags |= 1;
    return;
  }
  if (!regs(kImu, 0x78, b, 7 * n)) {
    f.flags |= 2;
    badReads[4] += badReads[4] < 255;
    return;
  }
  badReads[4] = 0;
  for (int i = 0; i < n; i++)
    if (b[7 * i] >> 3 == 2) {  // tag 2 = accelerometer
      for (int k = 0; k < 3; k++) f.imu[f.n_imu][k] = b[7 * i + 1 + 2 * k] | b[7 * i + 2 + 2 * k] << 8;
      f.n_imu++;
    }
}

static void bootloader() {  // ST's ROM loader listens on the same UART pins: new firmware without opening the tip
  send(reinterpret_cast<const uint8_t*>("boot\n"), 5);  // tells the PC to stop asking
  while (txBusy() || !(USART1->ISR & USART_ISR_TC)) {
  }
  if (tip::uartQuiet(micros, 50000)) tip::enterRom();  // the ROM measures the baud rate: it must hear 0x7F first
}

static char command() {  // next command letter, 0 = none. Damaged bytes are dropped
  static uint32_t word;
  while (USART1->ISR & USART_ISR_RXNE_RXFNE) {
    const bool damaged = USART1->ISR & (USART_ISR_FE | USART_ISR_NE);
    USART1->ICR = USART_ICR_FECF | USART_ICR_NECF;  // before the read: the next byte brings its own flags
    const char c = USART1->RDR;
    word = damaged ? 0 : word << 8 | static_cast<uint8_t>(c);
    if (word == tip::kBootWord) word = 0, bootloader();
    if (!damaged && c && strchr("SXIR", c)) return c;
  }
  return 0;
}

int main() {
  clocks();
  uartInit();
  touchInit();
  sensorsInit();
  static tip::Frame f;
  bool stream = false;
  uint32_t next = micros();
  int k = 0;
  for (;;) {
    while (const char c = command()) {
      if (c == 'S') {  // throw away everything measured before the start
        hallRead(f.hall);
        reg(kImu, 0x0A, 0), reg(kImu, 0x0A, 0x06);
        wait(500);
        stream = true, next = micros();
      }
      if (c == 'X') stream = false;
      if (c == 'R') sensorsInit();
      if (c == 'I') {
        static char s[] = "tendra-tip 3.1 found=00 touch=0 rom=00\n";
        while (txBusy()) {
        }
        s[21] = "0123456789ABCDEF"[found >> 4], s[22] = "0123456789ABCDEF"[found & 15], s[30] = '0' + touchOk;
        const uint8_t rom = *reinterpret_cast<const uint8_t*>(0x1FFF1FFE);  // 54 = V5.4; below 53: PA3 (row R3) must not be low
        s[36] = "0123456789ABCDEF"[rom >> 4], s[37] = "0123456789ABCDEF"[rom & 15];
        send(reinterpret_cast<uint8_t*>(s), sizeof s - 1);
      }
    }
    if (!stream || static_cast<int32_t>(micros() - next) < 0) continue;
    next += kFrameUs;
    if (static_cast<int32_t>(micros() - next) > 0) next = micros();  // fell behind: don't try to catch up
    f.flags = 0;
    f.t_us = micros();
    if (!touchOk || !touchScan(f.touch)) {
      f.flags |= 4;
      memset(f.touch, 0, sizeof f.touch);
    }
    hallRead(f.hall);  // the field at the time of the PREVIOUS frame: each read starts the next conversion
    imuRead(f);
    f.seq++;
    send(txBuf[k], tip::pack(f, txBuf[k]));
    k ^= 1;
    heal();
  }
}
