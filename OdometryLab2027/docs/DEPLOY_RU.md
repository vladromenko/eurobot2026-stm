# Ветка одометрии и сборка на бортовом Ubuntu

Рабочее имя ветки — `odometry-bench`. В ветку добавляется каталог `OdometryLab2027/` целиком. Прошивка в корне репозитория остаётся доступной как рабочая версия робота. В тестовом проекте лежат собственные исходники STM32, Python-тестер, тесты и документация. Результаты измерений, окружения Python и сборки хранятся локально.

## Mac

Выполнить из существующего репозитория. Отдельная рабочая копия относится к той же локальной Git-базе.

```zsh
cd "/Users/owner/Desktop/Sk/Eurobot/eurobot2026-stm"
git remote get-url origin
git log -1 --oneline main

bench_checkout="$HOME/.codex/worktrees/odometry-bench/eurobot2026-stm"
mkdir -p "$(dirname "$bench_checkout")"
git worktree add -b odometry-bench "$bench_checkout" main
cd "$bench_checkout"

mkdir -p OdometryLab2027
rsync -av \
  --exclude='.git' --exclude='.DS_Store' --exclude='build/' \
  --exclude='results/' --exclude='.venv/' --exclude='__pycache__/' \
  "/Users/owner/Desktop/Sk/Eurobot/OdometryLab2027/" OdometryLab2027/

git add -- OdometryLab2027/
git diff --cached --stat
git diff --cached --name-only
```

Список должен содержать только пути под `OdometryLab2027/`. Для проверки соответствия корня ветки исходной копии можно запустить `shasum -a 256 -c OdometryLab2027/baseline.sha256` из корня worktree. Если основной `main` обновился после создания снимка, его новые файлы могут отличаться. Это фиксирует различие версий. Стенд собирается из собственной копии исходников.

```zsh
git commit -m "Add Eurobot 2027 odometry test bench"
git push -u origin odometry-bench
```

Если ветка с таким именем уже существует, проверить, где она открыта, через `git worktree list`. Для продолжения работы использовать существующую копию. Для push понадобятся права записи в remote. Если коллега выдал отдельный URL с доступом на запись, использовать его и для клонирования ниже.

## Ubuntu на роботе

Эти команды создают отдельный checkout. Использовать URL, в который отправлена ветка. В примере указан исторический origin проекта.

```bash
cd ~/eurobot2027
git clone --branch odometry-bench --single-branch \
  https://github.com/vladromenko/eurobot2026-stm.git eurobot2026-stm-odometry
cd eurobot2026-stm-odometry/OdometryLab2027
git rev-parse --short HEAD

python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt "cmake==3.31.6" "ninja==1.13.0"
command -v arm-none-eabi-gcc
```

Если на Ubuntu уже есть отдельный ARM GNU Toolchain, указать каталог с `arm-none-eabi-gcc` через переменную `ARM_TOOLCHAIN_BIN` или CMake-параметр `-DARM_TOOLCHAIN_BIN=/абсолютный/путь/bin`. При полном отсутствии компилятора понадобятся пакеты Ubuntu `gcc-arm-none-eabi`, `binutils-arm-none-eabi` и `libnewlib-arm-none-eabi`. При отсутствии модуля venv понадобится `python3-venv`. Рабочий CMake стенда версии 3.24 или новее.

Сборка из каталога `OdometryLab2027` при активной среде:

```bash
cd firmware
cmake --preset odometry-bench
cmake --build --preset odometry-bench --target check
sha256sum build/odometry-bench/firmware.bin
cd ..

export PYTHONPATH="$PWD/tools"
python -m odometry_lab list
```

Клонирование и сборка готовят файл `OdometryLab2027/firmware/build/odometry-bench/firmware.bin` на Ubuntu. Установить BIN на STM32 штатной процедурой команды и начать с [проверки связи и испытаний на подставке](../README.md#старт-на-роботе). При повторной сборке сохранять Git-коммит и хеш BIN в журнале заезда. Хеш с другого компилятора может отличаться даже при совпадении исходников.
