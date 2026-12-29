// IR-сниффер для ATtiny404 (megaTinyCore, 5 MHz internal)
// ИК-приёмник (OUT): PA1 (Pin 11)
// UART TX:           PB2 (Pin 7), 57600 бод

static uint32_t waitLevel(bool high, uint32_t timeoutUs) {
  uint32_t t0 = micros();
  while (((PORTA.IN & PIN1_bm) != 0) == high) {
    if ((uint32_t)(micros() - t0) > timeoutUs) return 0;
  }
  return (uint32_t)(micros() - t0);
}

static void printHex8(uint8_t v) {
  if (v < 0x10) Serial.print('0');
  Serial.print(v, HEX);
}

void setup() {
  PORTA.DIRCLR = PIN1_bm;
  PORTA.PIN1CTRL = PORT_PULLUPEN_bm;
  Serial.begin(57600);
  delay(200);
  Serial.println(F("ATtiny404 IR sniffer ready (57600)"));
}

static uint32_t lastBeat = 0;

void loop() {
  uint32_t now = millis();
  if ((uint32_t)(now - lastBeat) >= 1500) {
    lastBeat = now;
    Serial.print(F("ALIVE PA1="));
    Serial.println((PORTA.IN & PIN1_bm) ? 1 : 0);
  }

  if (PORTA.IN & PIN1_bm) return;

  uint32_t tLow = waitLevel(false, 15000);
  if (tLow == 0) {
    // PA1 зажат в 0 дольше 15 мс — не спамим, ждём отпускания или heartbeat
    return;
  }
  if (tLow < 200) return;

  uint32_t tHigh = waitLevel(true, 10000);

  if (tLow >= 6000 && tLow <= 11500) {
    if (tHigh >= 1800 && tHigh <= 3000) {
      waitLevel(false, 2000);
      Serial.println(F("NEC REPEAT"));
      return;
    }
    if (tHigh >= 3500 && tHigh <= 5500) {
      uint32_t raw = 0;
      bool ok = true;
      for (uint8_t i = 0; i < 32; i++) {
        uint32_t m = waitLevel(false, 2000);
        uint32_t s = waitLevel(true, 3000);
        if (m < 200 || s < 200) { ok = false; break; }
        if (s > 1100) raw |= (1UL << i);
      }
      waitLevel(false, 2000);

      if (ok) {
        uint8_t addr    = raw & 0xFF;
        uint8_t addrInv = (raw >> 8) & 0xFF;
        uint8_t cmd     = (raw >> 16) & 0xFF;
        uint8_t cmdInv  = (raw >> 24) & 0xFF;
        Serial.print(F("NEC addr=0x")); printHex8(addr);
        if ((uint8_t)(addr ^ addrInv) != 0xFF) {
          Serial.print(F(" addr2=0x")); printHex8(addrInv);
        }
        Serial.print(F(" cmd=0x")); printHex8(cmd);
        if ((uint8_t)(cmd ^ cmdInv) != 0xFF) Serial.print(F(" [BAD CHK]"));
        Serial.println();
        return;
      }
    }
  }

  Serial.print(F("RAW low=")); Serial.print(tLow);
  Serial.print(F(" high="));   Serial.println(tHigh);
}
