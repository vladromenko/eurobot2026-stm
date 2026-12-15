# OdometryLab2027

Стенд для основного робота Eurobot 2027. В каталоге находятся отдельная сборка STM32, Python-тестер, симулятор, оценка ручных замеров и модуль записи Vive.

## Быстрый запуск на Mac

```zsh
cd "/Users/owner/Desktop/Sk/Eurobot/OdometryLab2027"
export PYTHONPATH="$PWD/tools"
../.venv/bin/python -m odometry_lab list
../.venv/bin/python -m odometry_lab --simulate run E-xp-1000
../.venv/bin/python -m odometry_lab --simulate run F-n-360
../.venv/bin/python -m odometry_lab report results results/report
python3 -m unittest discover -s tests -v
```

Для запуска на другом компьютере нужен Python 3.10+, а для UART также `pyserial` из `requirements.txt`. Симулятор и HTML-отчёт используют стандартную библиотеку. Синтетические прогоны помечаются в журнале.

## Сборка STM32 на Mac

```zsh
cd "/Users/owner/Desktop/Sk/Eurobot/OdometryLab2027/firmware"
export PATH="$PWD/../../.venv/bin:$PWD/../../.tools/arm-gnu-toolchain-13.3.rel1-darwin-arm64-arm-none-eabi/bin:$PATH"
cmake --preset odometry-bench
cmake --build --preset odometry-bench --target check
shasum -a 256 build/odometry-bench/firmware.bin
```

Результат сборки находится в `firmware/build/odometry-bench/`. Сборка и аудит работают локально. Для испытаний нужен ST-LINK, способ запуска платы после записи и проверенный штатный образ для восстановления. Выбрать адаптер по серийному номеру, сверить способ Reset конкретной RESET и записать только согласованный файл по адресу `0x08000000` штатной процедурой команды. Предыдущий образ на физической плате и разводка NRST для этого стенда пока не подтверждены.

## Старт на роботе

1. Вывесить колёса и подготовить физическое отключение питания приводов. На UART работает один клиент. Остановить сервис `communication` только на время подключения тестера.
2. Проверить `inspect`. Стенд отвечает сигнатурой `OD27`, возвращает конфигурацию и ошибки связи. На штатной сборке эта же команда пробует только чтение позы и скорости.
3. Запустить `diagnostics`, `probe-bus` и выполнить испытания C на вывешенном шасси. Проверить, что при Disable ступица вращается и энкодер остаётся доступен.
4. Проверить `watchdog` на вывешенном шасси. Машинная отметка подтверждает переход из разрешения движения и запрет запоздалой команды. Оператор отдельно подтверждает остановку колеса.
5. Перейти к пассивным перемещениям D, затем к пробному медленному проезду и ручной приёмке.

```sh
export PYTHONPATH="$PWD/tools"
python3 -m odometry_lab --port /dev/ttyUSB0 inspect
python3 -m odometry_lab --port /dev/ttyUSB0 diagnostics
python3 -m odometry_lab --port /dev/ttyUSB0 probe-bus
python3 -m odometry_lab --port /dev/ttyUSB0 watchdog --allow-motion
python3 -m odometry_lab --port /dev/ttyUSB0 run C-w1-+10 --repeat 3
python3 -m odometry_lab --port /dev/ttyUSB0 run C-tpm --wheel 1 --tpm 200000 --seconds 3 --bus separate --allow-motion
python3 -m odometry_lab --port /dev/ttyUSB0 run D-xp-1000 --measure --condition calibration
python3 -m odometry_lab --port /dev/ttyUSB0 run E-xp-100 --allow-motion --measure
python3 -m odometry_lab --port /dev/ttyUSB0 run F-p-360 --allow-motion --measure
```

`Ctrl+C` завершает запись и запрашивает остановку. При потере заданий стенд снимает разрешение движения после таймаута 250 мс и посылает ноль и Disable. Фактическую задержку по RS-485, время остановки, режим Disable и поведение при обрыве шины нужно подтвердить на подставке. Программная остановка зависит от доступности Maxon.

## Документация

- [Ветка Git и сборка на бортовом Ubuntu](docs/DEPLOY_RU.md)
- [Методика и контрольные заезды](experiments/METHOD_RU.md)
- [Протокол, поля и режимы RS-485](docs/PROTOCOL_RU.md)
- [Vive и привязка ко времени](docs/VIVE_RU.md)
- [Калибровка](calibration/README.md)
- [Перенос телеметрии в штатную прошивку](integration/README.md)
- [Контекст проекта](CODEX.md)
