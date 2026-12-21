#ifndef MORSE_TABLE_H
#define MORSE_TABLE_H

#include <stdint.h>

// Возвращает диапазон байтов кода символа в morseData.
// Поддерживаются латинские A-Z, a-z и цифры 0-9.
// Пробел и неподдерживаемые символы возвращают false.
bool morseGetCodeRange(char symbol, uint8_t &firstByte, uint8_t &byteCount);

// Читает один байт кода из таблицы PROGMEM.
// В каждом байте: биты 7..5 — число элементов (1..5),
// биты 4..0 — элементы слева направо: 0 = точка, 1 = тире.
// Несколько байтов одного символа идут подряд без межбуквенной паузы.
uint8_t morseReadCodeByte(uint8_t index);

#endif
