#include "MorseTable.h"
#include <avr/pgmspace.h>

// Порядок символов: A-Z, затем 0-9.
// Формат байта: [длина: 3 бита][точки/тире: 5 бит].
// Первый элемент расположен в бите 4. 0 = точка, 1 = тире.
static const uint8_t morseData[] PROGMEM = {
  // A-Z
  0x48, // A .-
  0x90, // B -...
  0x94, // C -.-.
  0x70, // D -..
  0x20, // E .
  0x84, // F ..-.
  0x78, // G --.
  0x80, // H ....
  0x40, // I ..
  0x8E, // J .---
  0x74, // K -.-
  0x88, // L .-..
  0x58, // M --
  0x50, // N -.
  0x7C, // O ---
  0x8C, // P .--.
  0x9A, // Q --.-
  0x68, // R .-.
  0x60, // S ...
  0x30, // T -
  0x64, // U ..-
  0x82, // V ...-
  0x6C, // W .--
  0x92, // X -..-
  0x96, // Y -.--
  0x98, // Z --..

  // 0-9
  0xBF, // 0 -----
  0xAF, // 1 .----
  0xA7, // 2 ..---
  0xA3, // 3 ...--
  0xA1, // 4 ....-
  0xA0, // 5 .....
  0xB0, // 6 -....
  0xB8, // 7 --...
  0xBC, // 8 ---..
  0xBE  // 9 ----.
};

// Начальный индекс каждого символа и завершающее смещение.
// Сейчас каждый знак занимает один байт.
// Для будущего длинного кода можно добавить несколько байтов в morseData
// и увеличить соответствующие смещения: формат самого байта не меняется.
static const uint8_t morseOffsets[] PROGMEM = {
   0,  1,  2,  3,  4,  5,  6,  7,  8,  9,
  10, 11, 12, 13, 14, 15, 16, 17, 18, 19,
  20, 21, 22, 23, 24, 25, 26, 27, 28, 29,
  30, 31, 32, 33, 34, 35, 36
};

bool morseGetCodeRange(char symbol, uint8_t &firstByte, uint8_t &byteCount) {
  uint8_t symbolIndex;

  if (symbol >= 'a' && symbol <= 'z') symbol -= ('a' - 'A');

  if (symbol >= 'A' && symbol <= 'Z') {
    symbolIndex = (uint8_t)(symbol - 'A');
  }
  else if (symbol >= '0' && symbol <= '9') {
    symbolIndex = (uint8_t)(26 + symbol - '0');
  }
  else {
    firstByte = 0;
    byteCount = 0;
    return false;
  }

  // Проверяем индекс и диапазон данных до чтения таблиц смещений.
  if (symbolIndex >= (sizeof(morseOffsets) - 1U)) {
    firstByte = 0;
    byteCount = 0;
    return false;
  }

  const uint8_t start = pgm_read_byte(&morseOffsets[symbolIndex]);
  const uint8_t end = pgm_read_byte(&morseOffsets[symbolIndex + 1U]);

  if (end < start || end > sizeof(morseData)) {
    firstByte = 0;
    byteCount = 0;
    return false;
  }

  firstByte = start;
  byteCount = (uint8_t)(end - start);
  return byteCount != 0;
}

bool morseFindNextCode(const char *text, uint16_t startPos,
                       uint16_t &nextPos, uint8_t &firstByte,
                       uint8_t &byteCount, bool *wordGap) {
  if (wordGap) *wordGap = false;
  if (!text) return false;

  for (uint16_t pos = startPos; text[pos] != '\0'; pos++) {
    if (text[pos] == ' ') {
      if (wordGap) *wordGap = true;
      continue;
    }

    if (morseGetCodeRange(text[pos], firstByte, byteCount)) {
      nextPos = pos + 1U;
      return true;
    }
  }

  firstByte = 0;
  byteCount = 0;
  return false;
}

uint8_t morseReadCodeByte(uint8_t index) {
  return pgm_read_byte(&morseData[index]);
}
