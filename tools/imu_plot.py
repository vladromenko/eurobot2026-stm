#!/usr/bin/env python3
"""Real-time plots of the MPU-6050 data polled over USART1 with BOARD_GET_IMU (0x18).

Usage: .venv/bin/python3 tools/imu_plot.py [--port /dev/PORT] [--rate 10] [--window 10] [--csv imu.csv]
Without a display (plain ssh) it only records: .venv/bin/python3 tools/imu_plot.py --csv imu.csv
Needs pyserial and matplotlib: .venv/bin/python3 -m pip install pyserial matplotlib
"""
import argparse
import collections
import struct
import sys
import threading
import time

from teleop import BOARD_GET_IMU, Robot, imu_diag


class ImuReader(threading.Thread):
    """Polls the board in the background so a slow redraw does not drop samples."""

    def __init__(self, robot, rate, window, csv_file):
        super().__init__(daemon=True)
        self.robot = robot
        self.period = 1.0 / rate
        self.csv_file = csv_file
        size = int(rate * window) + 1
        self.t = collections.deque(maxlen=size)
        self.values = [collections.deque(maxlen=size) for _ in range(7)]
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.samples = 0
        self.errors = 0
        self.not_ready = 0
        self.last_error = ''
        self.diag = ''

    def run(self):
        start = time.monotonic()
        next_time = start
        while not self.stop_event.is_set():
            try:
                data = self.robot.request(BOARD_GET_IMU)
                if len(data) not in (29, 31):
                    raise RuntimeError(f'длина данных IMU {len(data)} вместо 31')
                now = time.monotonic() - start
                self.diag = imu_diag(data)
                if data[0]:
                    sample = struct.unpack('<7f', data[1:29])
                    with self.lock:
                        self.t.append(now)
                        for queue, value in zip(self.values, sample):
                            queue.append(value)
                        self.samples += 1
                    if self.csv_file:
                        self.csv_file.write(f'{now:.4f},' + ','.join(f'{v:.5f}' for v in sample) + '\n')
                else:
                    self.not_ready += 1
            except RuntimeError as error:
                self.errors += 1
                self.last_error = str(error)
                self.robot.port.reset_input_buffer()
            except OSError as error:
                # SerialException is an OSError: a USB-UART glitch must not kill the polling thread
                self.errors += 1
                self.last_error = f'порт: {error}'
                self.reopen()
            next_time += self.period
            delay = next_time - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_time = time.monotonic()

    def reopen(self):
        port = self.robot.port
        try:
            port.close()
        except OSError:
            pass
        while not self.stop_event.wait(0.5):
            try:
                port.open()
                port.reset_input_buffer()
                return
            except OSError as error:
                self.last_error = f'порт: {error}'

    def snapshot(self):
        with self.lock:
            return list(self.t), [list(queue) for queue in self.values]


def find_port(list_ports):
    names = ('usbserial', 'usbmodem', 'wchusbserial', 'SLAB_USBtoUART', 'ttyUSB', 'ttyACM')
    ports = [port.device for port in list_ports.comports() if any(name in port.device for name in names)]
    if len(ports) != 1:
        found = ', '.join(ports) if ports else 'нет'
        raise RuntimeError(f'не удалось выбрать порт (найдены: {found}), укажите --port')
    return ports[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port')
    parser.add_argument('--baudrate', type=int, default=921600)
    parser.add_argument('--timeout', type=float, default=0.1, help='ожидание ответа, с')
    parser.add_argument('--rate', type=float, default=10, help='частота опроса, Гц (датчик обновляется на 100 Гц)')
    parser.add_argument('--window', type=float, default=10, help='ширина окна графика, с')
    parser.add_argument('--csv', help='сохранять выборки в CSV: t, ax, ay, az, gx, gy, gz, temp')
    parser.add_argument('--no-plot', action='store_true', help='без окна: только запись в --csv до Ctrl+C')
    args = parser.parse_args()
    if not 0 < args.rate <= 200 or args.window <= 0:
        parser.error('--rate должна быть 0..200 Гц, --window > 0')
    try:
        import serial
        from serial.tools import list_ports
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
    except ImportError as error:
        raise RuntimeError(f'{error}. Установите: .venv/bin/python3 -m pip install pyserial matplotlib')
    # Over plain ssh there is no display: matplotlib falls back to a file backend and show() returns at once
    headless = args.no_plot or plt.get_backend().lower() in ('agg', 'pdf', 'ps', 'svg', 'pgf', 'cairo', 'template')
    if headless and not args.csv:
        raise RuntimeError('нет экрана для графиков (обычный ssh). Варианты: ssh -X и запуск снова, '
                           'или запись без окна: tools/imu_plot.py --csv imu.csv (Ctrl+C — стоп)')

    port_name = args.port or find_port(list_ports)
    print(f'Порт: {port_name}')
    csv_file = open(args.csv, 'w') if args.csv else None
    if csv_file:
        csv_file.write('t,ax,ay,az,gx,gy,gz,temp\n')

    with serial.Serial(port_name, args.baudrate, bytesize=8, parity='N', stopbits=1,
                       timeout=0.01, write_timeout=1, xonxoff=False, rtscts=False, dsrdtr=False,
                       exclusive=True) as port:
        port.reset_input_buffer()
        reader = ImuReader(Robot(port, args.timeout), args.rate, args.window, csv_file)
        reader.start()

        if headless:
            print(f'Без окна: запись в {args.csv}, Ctrl+C — стоп')
            try:
                while True:
                    time.sleep(1)
                    t, values = reader.snapshot()
                    last = ('a=({:+.2f} {:+.2f} {:+.2f}) g  w=({:+.1f} {:+.1f} {:+.1f}) °/с  {:.1f} °C'
                            .format(*[v[-1] for v in values]) if t else 'нет данных')
                    print(f'{last}   выборок {reader.samples}, не готов {reader.not_ready}, ошибок {reader.errors}'
                          + (f' ({reader.last_error})' if reader.last_error else '') + reader.diag, flush=True)
            except KeyboardInterrupt:
                pass
            finally:
                reader.stop_event.set()
                reader.join(timeout=1)
                csv_file.close()
            print(f'Записано выборок: {reader.samples} в {args.csv}')
            return

        fig, (ax_acc, ax_gyro, ax_temp) = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
        fig.canvas.manager.set_window_title('MPU-6050')
        groups = [
            (ax_acc, 'ускорение, g', ('ax', 'ay', 'az'), (0, 1, 2)),
            (ax_gyro, 'угловая скорость, °/с', ('gx', 'gy', 'gz'), (3, 4, 5)),
            (ax_temp, 'температура, °C', ('temp',), (6,)),
        ]
        lines = []
        for axis, title, labels, indices in groups:
            for label, index in zip(labels, indices):
                line, = axis.plot([], [], label=label)
                lines.append((line, index))
            axis.set_ylabel(title)
            axis.grid(True, alpha=0.3)
            axis.legend(loc='upper left')
        ax_temp.set_xlabel('время, с')
        status = fig.text(0.01, 0.005, '', fontsize=9)
        fig.tight_layout(rect=(0, 0.06, 1, 1))

        def update(_frame):
            t, values = reader.snapshot()
            if t:
                for line, index in lines:
                    line.set_data(t, values[index])
                right = max(t[-1], args.window)
                for axis, _title, _labels, indices in groups:
                    axis.set_xlim(right - args.window, right)
                    visible = [v for index in indices for v in values[index]]
                    low, high = min(visible), max(visible)
                    margin = max((high - low) * 0.1, 0.05)
                    axis.set_ylim(low - margin, high + margin)
                last = [values[i][-1] for i in range(7)]
                text = ('a=({:+.2f} {:+.2f} {:+.2f}) g  w=({:+.1f} {:+.1f} {:+.1f}) °/с  {:.1f} °C'
                        .format(*last))
            else:
                text = 'нет данных'
            text += f'   выборок {reader.samples}, датчик не готов {reader.not_ready}, ошибок {reader.errors}'
            if reader.diag:
                text += f'\n{reader.diag.lstrip(": ,")}'
            if reader.last_error:
                text += f' ({reader.last_error})'
            status.set_text(text)
            return [line for line, _ in lines] + [status]

        animation = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
        try:
            plt.show()
        finally:
            reader.stop_event.set()
            reader.join(timeout=1)
            if csv_file:
                csv_file.close()
        del animation


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as error:
        print('FAIL: ' + str(error), file=sys.stderr)
        sys.exit(1)
