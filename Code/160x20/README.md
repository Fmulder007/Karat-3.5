# Karat-3.5 — прошивка 160x20

## Сборка

Прошивка рассчитана на ATmega328P с внешним кварцем 16 МГц.

Профиль Arduino IDE / GyverCore:

| Параметр | Значение |
|---|---|
| Board | ATmega328 based |
| GyverCore | 2.0.4 |
| Bootloader | Without bootloader |
| Clock | External 16 MHz |
| Serial | GyverUART |
| Compiler | AVR-GCC 8.3.0 |
| System timer | Enable |
| Initialization | Enable |
| Save EEPROM | Enable |
| BOD | 2.7 V |
| Clock out | Disable |

FQBN для Arduino CLI:

```text
GyverCore:avr:nano:boot=no,clock=external_16,serial=gyverUart,compiler_version=avrgcc8,timers=yes_millis,init=enable,es=enabled,bod=bod_2_7,co=disabled
```

Установка ядра и локальная сборка:

```powershell
arduino-cli core update-index --additional-urls https://alexgyver.github.io/package_GyverCore_index.json
arduino-cli core install GyverCore:avr@2.0.4 --additional-urls https://alexgyver.github.io/package_GyverCore_index.json
arduino-cli compile --fqbn "GyverCore:avr:nano:boot=no,clock=external_16,serial=gyverUart,compiler_version=avrgcc8,timers=yes_millis,init=enable,es=enabled,bod=bod_2_7,co=disabled" --output-dir build/160x20 Code/160x20
```

GitHub Actions выполняет такую же сборку для изменений в `main`, Pull Request в `main` и по ручному запуску. Готовый HEX публикуется в Actions Artifact. Сборка выполняется на Windows runner: дистрибутив AVR-GCC 8.3.0, поставляемый GyverCore 2.0.4, содержит Windows-инструменты `.exe`.

## Фьюзы перед программированием ATmega328P

Эти значения соответствуют указанному профилю GyverCore 2.0.4:

| Байт | Значение | Назначение |
|---|---:|---|
| LOCK | `0xFF` | Все Lock Bits не запрограммированы; защита Flash/EEPROM не включена |
| EXTENDED | `0xFD` | BODLEVEL = `101`, номинальный порог 2,7 В |
| HIGH | `0xD7` | EESAVE = 0 — EEPROM сохраняется при Chip Erase; BOOT = `111` — загрузчик не используется |
| LOW | `0xFF` | Внешний тактовый источник 16 МГц; CKDIV8 и CKOUT выключены |

**LOCK — отдельный байт блокировок, а не fuse byte.** Значение `0xFF` оставляет микроконтроллер незаблокированным.

HEX-файл не содержит и не записывает фьюзы. Фьюзы задаются отдельно программатором. При выборе **Without bootloader** обычная загрузка через UART-загрузчик не используется — прошивку записывают через ISP или другой подходящий программатор.

> Перед записью проверь фактическое чтение фьюзов программатором и убедись, что микроконтроллер действительно ATmega328P и на плате установлен внешний кварц 16 МГц. Неверный выбор источника тактирования может сделать МК недоступным для обычной ISP-связи до подачи подходящего тактового сигнала.

Параметры платы: [GyverCore 2.0.4 boards.txt](https://github.com/AlexGyver/GyverCore/blob/GyverCore-2.0.4/GyverCore/boards.txt). Таблица BODLEVEL: [даташит ATmega328P, таблица 28-5](https://docs.arduino.cc/resources/datasheets/ATmega328P-datasheet.pdf).
