// OmegaBot: Arduino Uno / Nano.
#include <Arduino.h>
#include <avr/interrupt.h>

void initializeBoard();
void boardTick();

// ============================================================================
// Основной цикл
// ============================================================================

void setup() {
  initializeBoard();
}

void loop() {
  boardTick();
}

// ============================================================================
// Датчик, моторы и I²C
// ============================================================================


// Arduino Uno / Nano, ATmega328P, 16 МГц. I²C адрес 0x12.
const byte TRIG = A0, ECHO = A1;
volatile unsigned int rangeMm = 0xffff;
volatile unsigned long lastCommand;
volatile bool moving;

byte crc8(const byte *p, byte n) {
  byte crc = 0;
  while (n--) {
    crc ^= *p++;
    for (byte i = 0; i < 8; i++)
      crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
  }
  return crc;
}

void motors(int left, int right) {
  digitalWrite(4, left > 0);
  digitalWrite(7, right > 0);
  analogWrite(5, abs(left));
  analogWrite(6, abs(right));
  moving = left || right;
}

// Аппаратный I²C. Команда 131 задаёт ШИМ, 233 запрашивает расстояние.
ISR(TWI_vect) {
  static byte rx[7], tx[3], n, pos;
  switch (TWSR & 0xf8) {
    case 0x60: case 0x68:                       // Начало записи
      n = 0;
      break;
    case 0x80:                                  // Байт от Raspberry Pi
      if (n < 7) rx[n++] = TWDR;
      else n = 8;
      break;
    case 0xa0:                                  // STOP или повторный START
      if (n == 7 && rx[0] == 131 && rx[1] == 5 && crc8(rx + 2, 4) == rx[6]) {
        motors(int(rx[2]) - rx[3], int(rx[4]) - rx[5]);
        lastCommand = millis();
      }
      break;
    case 0xa8: case 0xb0:                       // Начало чтения
      tx[0] = highByte(rangeMm);
      tx[1] = lowByte(rangeMm);
      tx[2] = crc8(tx, 2);
      pos = (n == 1 && rx[0] == 233) ? 0 : 3;
      TWDR = pos < 3 ? tx[pos++] : 0xff;
      break;
    case 0xb8:                                  // Следующий байт
      TWDR = pos < 3 ? tx[pos++] : 0xff;
      break;
  }
  TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWIE) | _BV(TWEA);
}

void initializeBoard() {
  for (byte pin = 4; pin <= 7; pin++) pinMode(pin, OUTPUT);
  motors(0, 0);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // Сервопривод камеры в нейтрали на D10. Импульс 1,5 мс каждые 20 мс.
  pinMode(10, OUTPUT);
  TCCR1B = 0;
  TCCR1A = _BV(COM1B1) | _BV(WGM11) | _BV(WGM10);
  TCNT1 = 0;
  OCR1A = 39999;
  OCR1B = 3000;
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);

  TWAR = 0x12 << 1;
  TWCR = _BV(TWEN) | _BV(TWIE) | _BV(TWEA);
}

void boardTick() {
  noInterrupts();
  if (moving && millis() - lastCommand >= 350) motors(0, 0);
  interrupts();

  static unsigned long lastPing;
  if (millis() - lastPing < 65) return;
  lastPing = millis();
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long mm = (pulseIn(ECHO, HIGH, 25000UL) * 10 + 29) / 58;
  noInterrupts();
  rangeMm = (mm >= 20 && mm <= 4000) ? mm : 0xffff;
  interrupts();
}
