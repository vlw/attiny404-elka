// Контроллер 2-проводной встречно-параллельной гирлянды без мерцания (5.55 кГц, 400 шагов)
// МК: ATtiny404 (megaTinyCore, 10 MHz internal, millis=disabled, attach=manual)
//
// Распиновка ATtiny404 (SOIC-14):
//   Pin 1  (VDD)  — +4.3..4.7V (W7)
//   Pin 14 (GND)  — GND
//   Pin 9  (PB0)  — TCA0 WO0 (Канал A → R14 2.2к → Q2)
//   Pin 8  (PB1)  — TCA0 WO1 (Канал B → R13 2.2к → Q1)
//   Pin 11 (PA1)  — ИК-приёмник QP (NEC 38 кГц, активный LOW)
//   Pin 12 (PA2)  — Кнопка K + зелёный LED (Pin 5 U2: LED через 1к, кнопка через 10к на GND)
//   Pin 7  (PB2)  — USART0 TXD (только при DEBUG_UART=1, 57600 бод)

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <stdint.h>

// ===================== НАСТРОЙКИ ЧАСТОТЫ И DEAD-TIME =====================
// Тактовая частота F_CPU = 10 000 000 Гц (10 MHz internal)
// TCA0 в режиме Dual-Slope (0 -> PWM_PER -> 0):
//   f_pwm = F_CPU / (2 * PWM_PER)
//   PWM_PER = 900, PWM_MAX = 400 -> 5.55 кГц, 400 шагов, dead-time = 100 тиков = 10.0 мкс
//   PWM_PER = 600, PWM_MAX = 250 -> 8.33 кГц, 250 шагов, dead-time = 100 тиков = 10.0 мкс
//   PWM_PER = 500, PWM_MAX = 210 -> 10.0 кГц, 210 шагов, dead-time =  80 тиков =  8.0 мкс
#define PWM_PER       900U
#define PWM_MAX       400U
// Сглаживание фронтов (макс. изменение яркости 0..255 за кадр 10 мс):
//   +48 -> мягкий подъём ~53 мс, -32 -> уютное послесвечение ~80 мс
#define SLEW_UP       48U
#define SLEW_DOWN     32U

static_assert((PWM_PER - 2U * PWM_MAX) >= 80U, "Dead-time слишком мал для 10 МГц!");

// ===================== КОДЫ ИК-ПУЛЬТА (NEC, addr=0x00) =====================
#define IR_ADDR      0x00U
#define CMD_ON       0x45U
#define CMD_TIMER    0x46U
#define CMD_OFF      0x47U
#define CMD_MODE1    0x44U
#define CMD_MODE2    0x43U
#define CMD_MODE3    0x07U
#define CMD_MODE4    0x09U
#define CMD_MODE5    0x16U
#define CMD_MODE6    0x0DU
#define CMD_MODE7    0x0CU
#define CMD_MODE8    0x5EU
#define CMD_DIM_DN   0x08U
#define CMD_DIM_UP   0x5AU

// ===================== ТАЙМЕР 6ч ВКЛ / 18ч ВЫКЛ =====================
#define TIMER_ON_MS   (6UL  * 3600UL * 1000UL)
#define TIMER_OFF_MS  (18UL * 3600UL * 1000UL)

// ===================== ОТЛАДКА ПО UART (PB2, 57600) =====================
#ifndef DEBUG_UART
#define DEBUG_UART 0
#endif

#if DEBUG_UART
static void uartInit(void) {
  PORTB.DIRSET = PIN2_bm;
  USART0.BAUD  = (uint16_t)((4UL * F_CPU) / 57600UL);
  USART0.CTRLB = USART_TXEN_bm;
}
static void uartPutc(char c) {
  while (!(USART0.STATUS & USART_DREIF_bm)) {}
  USART0.TXDATAL = (uint8_t)c;
}
static void uartPuts(const char *s) {
  while (*s) uartPutc(*s++);
}
static void uartHex8(uint8_t v) {
  static const char hex[] = "0123456789ABCDEF";
  uartPutc(hex[v >> 4]);
  uartPutc(hex[v & 0x0F]);
}
static void uartDec(uint16_t v) {
  char buf[6];
  uint8_t n = 0;
  do { buf[n++] = '0' + (v % 10); v /= 10; } while (v);
  while (n--) uartPutc(buf[n]);
}
#endif

// ===================== СИСТЕМНЫЙ ТАЙМЕР TCB0 (1 мс) =====================
// CLK_PER / 2 = 5.0 МГц (1 тик = 0.2 мкс); 5000 тиков = ровно 1.000 мс
#define TCB_TICKS_PER_MS  ((int32_t)(F_CPU / 2000UL))

static volatile uint32_t g_ms = 0;

ISR(TCB0_INT_vect) {
  TCB0.INTFLAGS = TCB_CAPT_bm;
  g_ms++;
}

static uint32_t getMs(void) {
  uint8_t sreg = SREG;
  cli();
  uint32_t m = g_ms;
  SREG = sreg;
  return m;
}

static void timerInit(void) {
  TCB0.CTRLA    = 0;
  TCB0.CNT      = 0;
  TCB0.INTFLAGS = TCB_CAPT_bm;
  TCB0.CCMP     = (uint16_t)(TCB_TICKS_PER_MS - 1L);
  TCB0.CTRLB    = TCB_CNTMODE_INT_gc;
  TCB0.INTCTRL  = TCB_CAPT_bm;
  TCB0.CTRLA    = TCB_CLKSEL_CLKDIV2_gc | TCB_ENABLE_bm;
}

// ===================== АППАРАТНЫЙ H-МОСТ НА TCA0 (PB0 + PB1) =====================
static void pwmInit(void) {
  PORTB.OUTCLR   = PIN0_bm;
  PORTB.OUTSET   = PIN1_bm;
  PORTB.PIN1CTRL = PORT_INVEN_bm;

  // Сброс TCA0 из SPLIT-режима (megaTinyCore init()) в SINGLE
  TCA0.SPLIT.CTRLA    = 0;
  TCA0.SPLIT.CTRLESET = TCA_SPLIT_CMD_RESET_gc | 0x03;
  TCA0.SINGLE.CTRLD   = 0;
  PORTMUX.CTRLC       = 0; // WO0 = PB0 (Pin 9), WO1 = PB1 (Pin 8)

  TCA0.SINGLE.PER     = PWM_PER;
  TCA0.SINGLE.CMP0    = 0;
  TCA0.SINGLE.CMP1    = PWM_PER + 1U;
  TCA0.SINGLE.CMP0BUF = 0;
  TCA0.SINGLE.CMP1BUF = PWM_PER + 1U;
  TCA0.SINGLE.CTRLB   = TCA_SINGLE_CMP0EN_bm | TCA_SINGLE_CMP1EN_bm | TCA_SINGLE_WGMODE_DSBOTTOM_gc;

  PORTB.DIRSET        = PIN0_bm | PIN1_bm;
  TCA0.SINGLE.CTRLA   = TCA_SINGLE_CLKSEL_DIV1_gc | TCA_SINGLE_ENABLE_bm;
}

// 8 уровней яркости: после x^2 гаммы -> ~2.5%, 6%, 12.5%, 21.5%, 34.5%, 52%, 74%, 100%
static const uint8_t kBrightScale[8] = { 42, 64, 90, 118, 150, 184, 219, 255 };

static inline uint16_t toPwm(uint8_t val, uint8_t masterScale) {
  if (val == 0) return 0;
  uint16_t scaled = (uint16_t)(((uint16_t)val * (masterScale + 1U)) >> 8);
  if (scaled == 0) scaled = 1;
  uint32_t g = (uint32_t)scaled * scaled;
  uint16_t pwm = (uint16_t)((g * (PWM_MAX + 4UL)) >> 16);
  if (pwm == 0) pwm = 1;
  if (pwm > PWM_MAX) pwm = PWM_MAX;
  return pwm;
}

static void pwmSet(uint8_t a, uint8_t b, uint8_t masterScale) {
  uint16_t pa = toPwm(a, masterScale);
  uint16_t pb = toPwm(b, masterScale);
  uint8_t sreg = SREG;
  cli();
  TCA0.SINGLE.CMP0BUF = pa;
  TCA0.SINGLE.CMP1BUF = (pb == 0) ? (PWM_PER + 1U) : (PWM_PER - pb);
  SREG = sreg;
}

static void pwmOff(void) {
  uint8_t sreg = SREG;
  cli();
  TCA0.SINGLE.CMP0BUF = 0;
  TCA0.SINGLE.CMP1BUF = PWM_PER + 1U;
  SREG = sreg;
}

// ===================== ИК-ПРИЁМНИК NEC (PA1, прерывание по спаду) =====================
#define IR_BIT_MIN     ((TCB_TICKS_PER_MS * 72L)  / 100L) // 0.72 мс
#define IR_BIT_SPLIT   ((TCB_TICKS_PER_MS * 160L) / 100L) // 1.60 мс
#define IR_BIT_MAX     ((TCB_TICKS_PER_MS * 288L) / 100L) // 2.88 мс
#define IR_REP_MIN     ((TCB_TICKS_PER_MS * 98L)  / 10L)  // 9.80 мс
#define IR_LEAD_SPLIT  ((TCB_TICKS_PER_MS * 115L) / 10L)  // 11.50 мс
#define IR_LEAD_MAX    ((TCB_TICKS_PER_MS * 158L) / 10L)  // 15.80 мс

enum IrEvent : uint8_t { IR_NONE = 0, IR_NEW = 1, IR_REPEAT = 2 };

static volatile uint8_t g_irEvent = IR_NONE;
static volatile uint8_t g_irCmd   = 0;

static uint32_t irLastMs  = 0;
static uint16_t irLastCnt = 0;
static uint8_t  irState   = 0;
static uint8_t  irBit     = 0;
static uint32_t irRaw     = 0;

ISR(PORTA_PORT_vect) {
  uint8_t flags = PORTA.INTFLAGS;
  PORTA.INTFLAGS = flags;
  if (!(flags & PIN1_bm)) return;

  uint16_t cnt = TCB0.CNT;
  uint32_t ms  = g_ms;
  if (TCB0.INTFLAGS & TCB_CAPT_bm) {
    cnt = TCB0.CNT;
    ms++;
  }

  uint32_t dms = ms - irLastMs;
  int32_t dt = 0;
  if (dms <= 20UL) {
    dt = (int32_t)dms * TCB_TICKS_PER_MS + (int32_t)cnt - (int32_t)irLastCnt;
  }
  irLastMs  = ms;
  irLastCnt = cnt;

  if (dms > 20UL || dt < IR_BIT_MIN) {
    irState = 0;
    return;
  }

  if (dt >= IR_LEAD_SPLIT && dt <= IR_LEAD_MAX) {
    irState = 1;
    irBit   = 0;
    irRaw   = 0;
    return;
  }

  if (dt >= IR_REP_MIN && dt < IR_LEAD_SPLIT) {
    irState = 0;
    if (g_irEvent == IR_NONE) g_irEvent = IR_REPEAT;
    return;
  }

  if (irState == 1) {
    if (dt >= IR_BIT_MIN && dt <= IR_BIT_MAX) {
      if (dt >= IR_BIT_SPLIT) irRaw |= (1UL << irBit);
      irBit++;
      if (irBit == 32) {
        irState = 0;
        uint8_t addr    = (uint8_t)(irRaw & 0xFF);
        uint8_t addrInv = (uint8_t)((irRaw >> 8) & 0xFF);
        uint8_t cmd     = (uint8_t)((irRaw >> 16) & 0xFF);
        uint8_t cmdInv  = (uint8_t)((irRaw >> 24) & 0xFF);
        if (addr == IR_ADDR && (uint8_t)(addr ^ addrInv) == 0xFF && (uint8_t)(cmd ^ cmdInv) == 0xFF) {
          g_irCmd   = cmd;
          g_irEvent = IR_NEW;
        }
      }
    } else {
      irState = 0;
    }
  }
}

static void irInit(void) {
  PORTA.DIRCLR   = PIN1_bm;
  PORTA.INTFLAGS = PIN1_bm;
  PORTA.PIN1CTRL = PORT_PULLUPEN_bm | PORT_ISC_FALLING_gc;
}

// ===================== ЧЕТВЕРТЬВОЛНА СИНУСА (истинный 0..255) =====================
static const uint8_t kSinQ[65] = {
    0,   6,  13,  19,  25,  31,  38,  44,  50,  56,  62,  68,  74,  80,  86,  92,
   98, 104, 109, 115, 121, 126, 132, 137, 142, 147, 152, 157, 162, 167, 172, 177,
  181, 185, 190, 194, 198, 202, 206, 209, 213, 216, 220, 223, 226, 229, 231, 234,
  237, 239, 241, 243, 245, 247, 248, 250, 251, 252, 253, 254, 254, 255, 255, 255, 255
};

// Возвращает 0..255: phase=0 -> 0 (чистый ноль), phase=128 -> 255
static uint8_t waveSin(uint8_t phase) {
  if (phase < 64)       return (uint8_t)(127U - (kSinQ[64 - phase] >> 1));
  else if (phase < 128) return (uint8_t)(128U + (kSinQ[phase - 64] >> 1));
  else if (phase < 192) return (uint8_t)(128U + (kSinQ[192 - phase] >> 1));
  else                  return (uint8_t)(127U - (kSinQ[phase - 192] >> 1));
}

// Интерполированный синус по 9-битной фазе 0..511 (полные 100 FPS без шагов по 20 мс)
static uint8_t waveSin9(uint16_t p9) {
  uint8_t hi = (uint8_t)((p9 >> 1) & 0xFF);
  uint8_t v0 = waveSin(hi);
  if (p9 & 1U) {
    uint8_t v1 = waveSin((uint8_t)(hi + 1U));
    return (uint8_t)(((uint16_t)v0 + v1) >> 1);
  }
  return v0;
}

// Сглаживание фронтов (убирает резкий «удар по глазам» на вспышках и переключениях)
static uint8_t slewStep(uint8_t cur, uint8_t target) {
  if (target > cur) {
    uint8_t diff = target - cur;
    return (diff > SLEW_UP) ? (uint8_t)(cur + SLEW_UP) : target;
  } else {
    uint8_t diff = cur - target;
    return (diff > SLEW_DOWN) ? (uint8_t)(cur - SLEW_DOWN) : target;
  }
}

// ===================== СОСТОЯНИЕ И EEPROM =====================
#define EE_MAGIC 0xE4U

static uint8_t  g_mode       = 8;
static uint8_t  g_brightIdx  = 7;
static uint8_t  g_powerOn    = 1;
static uint8_t  g_timerEn    = 0;
static uint8_t  g_timerSleep = 0;
static uint32_t g_timerRefMs = 0;

static uint8_t  g_curA       = 0;
static uint8_t  g_curB       = 0;

static uint8_t  g_dirty      = 0;
static uint32_t g_dirtyMs    = 0;
static uint8_t  g_lastCmd    = 0;
static uint32_t g_lastIrMs   = 0;
static uint32_t g_lastRepMs  = 0;

static uint8_t  g_blinkRem   = 0;
static uint32_t g_blinkMs    = 0;

static void eeLoad(void) {
  if (eeprom_read_byte((const uint8_t *)0) == EE_MAGIC) {
    uint8_t m = eeprom_read_byte((const uint8_t *)1);
    uint8_t b = eeprom_read_byte((const uint8_t *)2);
    uint8_t p = eeprom_read_byte((const uint8_t *)3);
    if (m >= 1 && m <= 8) g_mode = m;
    if (b <= 7)           g_brightIdx = b;
    g_powerOn = p ? 1 : 0;
  }
}

static void eeSaveNow(void) {
  eeprom_update_byte((uint8_t *)0, EE_MAGIC);
  eeprom_update_byte((uint8_t *)1, g_mode);
  eeprom_update_byte((uint8_t *)2, g_brightIdx);
  eeprom_update_byte((uint8_t *)3, g_powerOn);
  g_dirty = 0;
}

static void markDirty(uint32_t now) {
  g_dirty   = 1;
  g_dirtyMs = now;
}

static void triggerBlink(uint8_t count, uint32_t now) {
  g_blinkRem = (uint8_t)(count * 2U);
  g_blinkMs  = now;
}

// ===================== 8 РЕЖИМОВ СВЕЧЕНИЯ (100 FPS) =====================
static uint16_t g_animTick = 0;
static uint8_t  g_comboSub = 2;
static uint16_t g_comboCnt = 0;

static void renderMode(uint8_t m, uint16_t t, uint8_t *outA, uint8_t *outB) {
  switch (m) {
    case 2: { // In Waves — плавные волны с меняющейся скоростью
      uint8_t speedSel = (uint8_t)((t >> 9) & 0x03);
      uint8_t step = (speedSel == 0) ? 2 : (speedSel == 1 ? 3 : (speedSel == 2 ? 5 : 3));
      uint16_t p9 = (uint16_t)((t * step) & 0x1FF);
      *outA = waveSin9(p9);
      *outB = waveSin9((uint16_t)((p9 + 256U) & 0x1FF));
      break;
    }
    case 3: { // Sequential — поочерёдное переключение (фронты мягко сглажены slewStep)
      uint8_t cycle = (uint8_t)((t >> 8) & 0x03);
      uint8_t div = (cycle == 0) ? 44 : (cycle == 1 ? 26 : (cycle == 2 ? 15 : 26));
      uint8_t slot = (uint8_t)((t / div) & 1U);
      *outA = slot ? 255 : 0;
      *outB = slot ? 0 : 255;
      break;
    }
    case 4: { // Slo-Glo — медленное бархатное перетекание A <-> B (~5.1 с)
      uint16_t p9 = t & 0x1FF;
      *outA = waveSin9(p9);
      *outB = waveSin9((uint16_t)((p9 + 256U) & 0x1FF));
      break;
    }
    case 5: { // Chasing / Flash — мягкие двойные вспышки A-A-B-B и бегущий огонёк
      uint8_t step = (uint8_t)((t / 13U) & 0x0F); // шаг 130 мс
      if (step < 8) {
        *outA = (step == 0 || step == 2) ? 255 : 0;
        *outB = (step == 4 || step == 6) ? 255 : 0;
      } else {
        *outA = (step & 1U) ? 255 : 0;
        *outB = (step & 1U) ? 0 : 255;
      }
      break;
    }
    case 6: { // Slow Fade — совместное бархатное «дыхание» до чистого нуля (~5.1 с)
      uint8_t v = waveSin9(t & 0x1FF);
      *outA = v;
      *outB = v;
      break;
    }
    case 7: { // Twinkle / Flash — тёплый фон + мягкие искорки
      uint8_t phase = (uint8_t)((t / 10U) & 0x1F); // 32 шага по 100 мс
      uint8_t side  = (phase >= 16);
      uint8_t sub   = phase & 0x0F;
      uint8_t spark = (sub == 0 || sub == 2 || sub == 5 || sub == 9 || sub == 12) ? 255 : 75;
      uint8_t base  = 110;
      *outA = side ? base : spark;
      *outB = side ? spark : base;
      break;
    }
    case 8:
    default: { // Steady On — ровное постоянное свечение без мерцания
      *outA = 255;
      *outB = 255;
      break;
    }
  }
}

// ===================== ОБРАБОТКА КОМАНД ИК И КНОПКИ =====================
static void applyCmd(uint8_t cmd, uint8_t isRepeat, uint32_t now) {
  if (isRepeat) {
    // Игнорируем NEC REPEAT от чужих пультов, если наш пульт молчал дольше 400 мс
    if ((uint32_t)(now - g_lastIrMs) > 400UL) return;
    g_lastIrMs = now;
    if (cmd != CMD_DIM_UP && cmd != CMD_DIM_DN) return;
    if ((uint32_t)(now - g_lastRepMs) < 180UL) return;
    g_lastRepMs = now;
  } else {
    g_lastCmd   = cmd;
    g_lastIrMs  = now;
    g_lastRepMs = now;
  }

  switch (cmd) {
    case CMD_ON:
      g_powerOn    = 1;
      g_timerSleep = 0;
      if (g_timerEn) g_timerRefMs = now;
      markDirty(now);
      break;
    case CMD_OFF:
      g_powerOn    = 0;
      g_timerEn    = 0;
      g_timerSleep = 0;
      g_blinkRem   = 0;
      markDirty(now);
      break;
    case CMD_TIMER:
      g_timerEn    = !g_timerEn;
      g_timerSleep = 0;
      g_timerRefMs = now;
      if (g_timerEn) g_powerOn = 1;
      triggerBlink(g_timerEn ? 3 : 1, now);
      break;
    case CMD_DIM_UP:
      if (!g_powerOn) g_powerOn = 1;
      if (g_brightIdx < 7) { g_brightIdx++; markDirty(now); }
      break;
    case CMD_DIM_DN:
      if (!g_powerOn) g_powerOn = 1;
      if (g_brightIdx > 0) { g_brightIdx--; markDirty(now); }
      break;
    case CMD_MODE1: g_mode = 1; g_powerOn = 1; g_timerSleep = 0; g_comboSub = 2; g_comboCnt = 0; markDirty(now); break;
    case CMD_MODE2: g_mode = 2; g_powerOn = 1; g_timerSleep = 0; markDirty(now); break;
    case CMD_MODE3: g_mode = 3; g_powerOn = 1; g_timerSleep = 0; markDirty(now); break;
    case CMD_MODE4: g_mode = 4; g_powerOn = 1; g_timerSleep = 0; markDirty(now); break;
    case CMD_MODE5: g_mode = 5; g_powerOn = 1; g_timerSleep = 0; markDirty(now); break;
    case CMD_MODE6: g_mode = 6; g_powerOn = 1; g_timerSleep = 0; markDirty(now); break;
    case CMD_MODE7: g_mode = 7; g_powerOn = 1; g_timerSleep = 0; markDirty(now); break;
    case CMD_MODE8: g_mode = 8; g_powerOn = 1; g_timerSleep = 0; markDirty(now); break;
    default:
      return;
  }

#if DEBUG_UART
  uartPuts(isRepeat ? "REP " : "CMD 0x");
  if (!isRepeat) uartHex8(cmd);
  uartPuts(" -> pwr=");  uartDec(g_powerOn);
  uartPuts(" mode=");    uartDec(g_mode);
  uartPuts(" br=");      uartDec(g_brightIdx + 1);
  uartPuts("/8 tmr=");   uartDec(g_timerEn);
  uartPuts("\r\n");
#endif
}

// ===================== КНОПКА K + ЗЕЛЁНЫЙ LED НА PA2 (Pin 12 -> Pin 5 U2) =====================
// На плате на Pin 5 U2 сидят вместе: зелёный LED (1 кОм -> GND) и кнопка K (10 кОм -> GND).
// Опрос кнопки делаем через ADC0 (AIN2) за ~45 мкс раз в 20 мс — в темноте LED не тлеет,
// а при горящем LED нажатие кнопки через 10 кОм полностью безопасно (0.45 мА).
static void btnLedInit(void) {
  PORTA.OUTCLR   = PIN2_bm;
  PORTA.DIRSET   = PIN2_bm;
  PORTA.PIN2CTRL = 0;

  ADC0.CTRLC  = ADC_PRESC_DIV16_gc | ADC_REFSEL_VDDREF_gc | ADC_SAMPCAP_bm;
  ADC0.MUXPOS = ADC_MUXPOS_AIN2_gc;
  ADC0.CTRLA  = ADC_RESSEL_10BIT_gc | ADC_ENABLE_bm;
}

static uint8_t btnLedWanted(uint32_t now) {
  if (!g_powerOn || g_timerSleep) return 0; // ночью в выключенном/спящем состоянии не светит
  if (g_timerEn) return ((now >> 10) & 1UL) ? 1 : 0; // таймер 6/18ч — медленно мигает ~1с/1с
  return 1; // включена — горит постоянно (100% DC, без мерцания)
}

static uint8_t btnReadPressed(uint8_t ledOn) {
  PORTA.DIRCLR   = PIN2_bm;
  PORTA.PIN2CTRL = PORT_PULLUPEN_bm;
  for (volatile uint8_t d = 0; d < 40; d++) {}

  ADC0.INTFLAGS = ADC_RESRDY_bm;
  ADC0.COMMAND  = ADC_STCONV_bm;
  while (!(ADC0.INTFLAGS & ADC_RESRDY_bm)) {}
  uint16_t adc = ADC0.RES;

  PORTA.PIN2CTRL = 0;
  if (ledOn) PORTA.OUTSET = PIN2_bm;
  else       PORTA.OUTCLR = PIN2_bm;
  PORTA.DIRSET = PIN2_bm;

  // Нажата (0..10 кОм против ~35 кОм pull-up): ADC ~0..330; отпущена (LED / висит): ~450..1023
  return (adc < 360U) ? 1 : 0;
}

static uint8_t  btnPrev     = 0; // 1 = нажата
static uint8_t  btnWasOff   = 0;
static uint8_t  btnLongDone = 0;
static uint32_t btnDownMs   = 0;

static void btnPoll(uint32_t now) {
  uint8_t ledOn = btnLedWanted(now);
  uint8_t pressed = btnReadPressed(ledOn);

  if (!btnPrev && pressed) {
    btnDownMs   = now;
    btnLongDone = 0;
    btnWasOff   = (!g_powerOn || g_timerSleep) ? 1 : 0;
  } else if (pressed && !btnLongDone && (uint32_t)(now - btnDownMs) >= 1200UL) {
    btnLongDone = 1;
    if (btnWasOff) {
      applyCmd(CMD_ON, 0, now);
    } else {
      applyCmd(CMD_OFF, 0, now);
    }
  } else if (btnPrev && !pressed && !btnLongDone && (uint32_t)(now - btnDownMs) >= 40UL) {
    if (btnWasOff) {
      applyCmd(CMD_ON, 0, now);
    } else {
      g_mode = (g_mode >= 8) ? 1 : (uint8_t)(g_mode + 1U);
      if (g_mode == 1) { g_comboSub = 2; g_comboCnt = 0; }
      markDirty(now);
    }
  }
  btnPrev = pressed;
}

// ===================== MAIN =====================
void setup() {
  eeLoad();
  btnLedInit();
  timerInit();
  pwmInit();
  irInit();
#if DEBUG_UART
  uartInit();
  uartPuts("ELKA ATtiny404 ready (10MHz, 5.55kHz, 400 steps)\r\n");
#endif
  sei();
}

void loop() {
  static uint32_t lastFrameMs = 0;
  uint32_t now = getMs();

  // 1. Атомарное чтение ИК-событий из прерывания
  uint8_t ev = IR_NONE, cmd = 0;
  cli();
  if (g_irEvent != IR_NONE) {
    ev        = g_irEvent;
    cmd       = g_irCmd;
    g_irEvent = IR_NONE;
  }
  sei();
  if (ev == IR_NEW)         applyCmd(cmd, 0, now);
  else if (ev == IR_REPEAT) applyCmd(g_lastCmd, 1, now);

  // 2. Таймер 6ч ВКЛ / 18ч ВЫКЛ
  if (g_timerEn && g_powerOn) {
    uint32_t elapsed = now - g_timerRefMs;
    if (!g_timerSleep && elapsed >= TIMER_ON_MS) {
      g_timerSleep = 1;
      g_timerRefMs = now;
    } else if (g_timerSleep && elapsed >= TIMER_OFF_MS) {
      g_timerSleep = 0;
      g_timerRefMs = now;
    }
  }

  // 3. Отложенная запись в EEPROM (через 5 с тишины)
  if (g_dirty && (uint32_t)(now - g_dirtyMs) >= 5000UL) {
    eeSaveNow();
  }

  // 4. Обновление эффектов и сглаживания фронтов (100 FPS), опрос кнопки/LED (50 Гц)
  static uint8_t btnDiv = 0;
  if ((uint32_t)(now - lastFrameMs) >= 10UL) {
    lastFrameMs = now;
    btnDiv ^= 1U;
    if (btnDiv) btnPoll(now);

    uint8_t targetA = 0, targetB = 0;
    uint8_t masterScale = kBrightScale[g_brightIdx];

    if (g_blinkRem > 0) {
      if ((uint32_t)(now - g_blinkMs) >= 150UL) {
        g_blinkMs = now;
        g_blinkRem--;
      }
      targetA = targetB = (g_blinkRem & 1U) ? 255 : 0;
      masterScale = 255;
    } else if (g_powerOn && !g_timerSleep) {
      g_animTick++;
      uint8_t activeMode = g_mode;
      if (g_mode == 1) {
        g_comboCnt++;
        if (g_comboCnt >= 1200U) {
          g_comboCnt = 0;
          g_comboSub = (g_comboSub >= 7) ? 2 : (uint8_t)(g_comboSub + 1U);
        }
        activeMode = g_comboSub;
      }
      renderMode(activeMode, g_animTick, &targetA, &targetB);
    }

    // Мягкое сглаживание фронтов (включая плавное включение/выключение и смену режимов)
    g_curA = slewStep(g_curA, targetA);
    g_curB = slewStep(g_curB, targetB);

    if (g_curA == 0 && g_curB == 0) {
      pwmOff();
    } else {
      pwmSet(g_curA, g_curB, masterScale);
    }
  }
}
