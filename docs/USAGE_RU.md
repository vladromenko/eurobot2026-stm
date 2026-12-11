> Для текущего демо-релиза основной пульт — `./start.sh`: меню устройств, настройки, включение/выключение и пошаговая подстройка по SSH.
> Полная инструкция и таблица клавиш находятся в [README](../README.md#демо-меню-управления-по-ssh).
> Разделы ниже описывают также старые команды; старый пульт запускается напрямую как `python3 tools/teleop.py --port /dev/ttyUSB0`.

# Прошивка Eurobot 2025: сборка и загрузка

## Быстрый старт

```bash
make check
```

Команда настраивает Debug, собирает `firmware.elf/.hex/.bin/.map` и проверяет структуру образа. Release:

```bash
make check-release
```

## Путь сборки

```text
cmake/sources.cmake + CMakeLists.txt
        ↓
CMake preset → Ninja → arm-none-eabi-gcc
        ↓
GNU startup + GCC-порт FreeRTOS + linker script
        ↓
firmware.elf → firmware.hex / firmware.bin / firmware.map
        ↓
cmake/check_firmware.py
        ↓
OpenOCD → ST-LINK → STM32F407VGTx
```

## Основные команды

| Команда | Назначение |
|---|---|
| `make` | собрать Debug |
| `make release` | собрать Release |
| `make check` | собрать и проверить Debug |
| `make check-release` | собрать и проверить Release |
| `make flash` | записать Debug, verify, reset |
| `make flash-release` | записать Release, verify, reset |
| `make flash-remote` | отправить Release HEX на удалённый программатор |
| `make reset` | software reset через OpenOCD |
| `make monitor` | read-only проверка работающей прошивки по SWD |
| `make clean` | удалить каталог `build/` |

## Первая прошивка платы

Перед записью рекомендуется сохранить Flash:

```bash
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
  -c "init; dump_image backup-flash.bin 0x08000000 0x100000; exit"
```

Затем:

```bash
make flash
```

Ожидаемые сообщения OpenOCD: `Verified OK` и `Resetting Target`.

## Проверка после загрузки

```bash
make monitor
```

Проверка требует, чтобы Flash платы совпадал с локальным Debug-образом. Ожидается:

- `SystemCoreClock = 168000000`;
- FreeRTOS scheduler работает;
- создано не менее 7 задач с idle-задачей;
- tick увеличивается примерно на 1000 в секунду.

UART1 проверяется без команд движения:

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install pyserial
python3 tools/serial_read_test.py --list
python3 tools/serial_read_test.py --port /dev/cu.НУЖНЫЙ_ПОРТ --command speed
```

## VS Code

- `Cmd+Shift+B` — Debug build;
- `Terminal → Run Task` — Release, Flash и Clean;
- `F5` — прошивка и запуск Cortex-Debug;
- `Attach (OpenOCD)` — подключение без перепрошивки.

Для IntelliSense сначала выполните `make`, чтобы появился `build/debug/compile_commands.json`.

## Импеллер (турбинка): демо-релиз

Управление перенесено из `origin/lymunt-2026`, коммит `c48bca8`.
PWM8/PA3 работает от TIM9_CH2: 1 кГц, push-pull 0–3,3 В, заполнение 0–100%.
PWM5–PWM7 остаются на TIM5. GPIO5/PA8, RC-фильтр и подтяжка к 5 В не используются.
Это интерфейс прямого PWM-входа контроллера, а не замена потенциометра напряжением.

Штатную ручку отсоединить; жёлтый сигнальный вход контроллера соединить через
1 кОм с сигнальным контактом PWM8, землю — с GND. Красный +5 В контроллера
изолировать; +6 В разъёма PWM8 не подключать. Это назначение проводов относится
к контроллеру, описанному в lymunt-2026, и требует сверки с реальным устройством.
Силовое питание турбины отдельное, по её паспорту. Совместимость входа с 3,3 В
и остановка при 0% в исходной ветке отмечены как не подтверждённые измерениями.

Коды демо-ветки сохранены:

| Команда | Код | Данные |
|---|---|---|
| Включить | 0x0D | нет или 1 байт 0–100% |
| Выключить | 0x0E | нет |
| Состояние | 0x0F | нет |
| Задать заполнение | 0x10 | 1 байт 0–100% |

Ответ: `[принято, состояние, текущее заполнение, целевое заполнение]`.
Состояния: 0 выключено, 2 включено. Команда применяется задачей раз в 10 мс;
ответ может ещё содержать предыдущее состояние. После сброса выход низкий;
старт без параметра использует 75%. Чтение состояния не измеряет обороты.

```bash
python3 tools/teleop.py --port /dev/ttyUSB0 --impeller on --impeller-duty 50
python3 tools/teleop.py --port /dev/ttyUSB0 --impeller off
python3 tools/teleop.py --port /dev/ttyUSB0 --impeller status
python3 tools/teleop.py --port /dev/ttyUSB0 --impeller-duty 60
```

Проверка без нагрузки: после сброса и OFF — низкий уровень;
50% — 500 мкс высокого и 500 мкс низкого уровня. Тест логики на компьютере:
`python3 tools/test_impeller.py`. Никакие порты или отладчики этот тест не открывает.

## Насосы и клапаны: демо-релиз

Карта lymunt-2026: насосы PO1/3/5/7, клапаны PO2/4/6/8.
Команды 0x21 (насосы), 0x22 (клапаны), два байта `[номер гриппера 1 или 2, маска 0..15]`.
Оба номера адресуют один набор физических выходов, как в исходной ветке.
Бит 0 — первая пара PO1/2, бит 1 — PO3/4, бит 2 — PO5/6, бит 3 — PO7/8.
Бит 1 включает соответствующий выход, 0 выключает. Ответ: 1 принято, 0 неверные данные.
Невыбранные нагрузки не включаются даже кратковременно.
Старые 0x0B/0x0C сохранены: включить первые три насоса / выключить все четыре.

```bash
python3 tools/teleop.py --port /dev/ttyUSB0 --pump-mask 1       # только первый насос
python3 tools/teleop.py --port /dev/ttyUSB0 --pump-mask 7       # три насоса
python3 tools/teleop.py --port /dev/ttyUSB0 --pump-mask 0       # выключить насосы
python3 tools/teleop.py --port /dev/ttyUSB0 --valve-mask 7     # включить катушки трёх клапанов
python3 tools/teleop.py --port /dev/ttyUSB0 --valve-mask 0     # выключить катушки клапанов
```

Клавиатура: P/O — три насоса вкл/выкл, N/Z — три катушки клапанов вкл/выкл.
Открыт или закрыт клапан при включённой катушке, определяется типом клапана.
В основном пульте команда stop отключает все механизмы. В старом пульте клавиша
пробел останавливает только базу; не использовать его параллельно с проверкой.

## Ограничения

Сборка и статический аудит образов проверены. Фактический запуск прошивки 2025 года на плате после переноса, периферия и движение робота пока не квалифицированы. Полный чек-лист и известные предупреждения находятся в отчёте о переносе в [CHANGELOG.md](CHANGELOG.md).
