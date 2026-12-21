#ifndef MORSE_TABLE_H
#define MORSE_TABLE_H

#include <stdint.h>

// Возвращает диапазон байтов кода одного символа в morseData.
// Пробел и символы, которых нет в таблице, возвращают false.
bool morseGetCodeRange(char symbol, uint8_t &firstByte, uint8_t &byteCount);

// Ищет следующий символ, присутствующий в таблице.
// Неизвестные символы пропускаются; пробелы отмечаются через wordGap.
// nextPos — позиция сразу после найденного символа или составного токена.
bool morseFindNextCode(const char *text, uint16_t startPos,
                       uint16_t &nextPos, uint8_t &firstByte,
                       uint8_t &byteCount, bool *wordGap = 0);

// Читает один байт кода из таблицы PROGMEM.
// В каждом байте: биты 7..5 — число элементов (1..5),
// биты 4..0 — элементы слева направо: 0 = точка, 1 = тире.
// Несколько байтов одного символа идут подряд без межбуквенной паузы.
uint8_t morseReadCodeByte(uint8_t index);

#endif
