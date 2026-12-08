import inspect
import tkinter as tk
from tkinter import messagebox, ttk

from pymodbus.client import ModbusTcpClient


DRIVE_COUNT = 3
REG_MODE = 0
REG_TEMPERATURE_C = 6
REG_HEAT = 7
REG_FILL = 8
REG_BASKET_BASE = 100
REG_BASKET_STRIDE = 100
REG_BASKET_TIME_OFFSET = 6
INPUT_BASKET_BASE = 100
INPUT_BASKET_STRIDE = 100
REG_VALVES_EXTENSION = 406
REG_SERVICE_EXTENSION = 407
INPUT_UPPER_LEVEL_EXTENSION = 495
INPUT_DRAIN_EXTENSION = 477
INPUT_ALARM_RESET_EXTENSION = 498

STAGE_NAMES = {
    0: "ожидание",
    1: "ожидание воды",
    2: "опускание",
    3: "варка",
    4: "подъём со встряхиванием",
    5: "завершено",
    7: "досрочный подъём",
    99: "ошибка",
}
HEAT_NAMES = {
    0: "выключен",
    11: "разогрев",
    19: "уставка достигнута",
    99: "ошибка",
}


class App:
    def __init__(self, root):
        self.root = root
        self.root.title("Пельменеварка — Modbus TCP")
        self.root.geometry("1100x680")
        self.root.minsize(1000, 620)
        self.client = None
        self.connected = False
        self.host = tk.StringVar(value="192.168.86.105")
        self.port = tk.StringVar(value="502")
        self.unit = tk.StringVar(value="1")
        self.connection_status = tk.StringVar(value="Не подключено")
        self.global_status = tk.StringVar(value="Нет данных")
        self.temperature = tk.StringVar(value="98")
        self.basket_status = [
            tk.StringVar(value="Нет данных") for _ in range(DRIVE_COUNT)
        ]
        self.basket_time = [
            tk.StringVar(value="20") for _ in range(DRIVE_COUNT)
        ]
        self.controls = []
        self.basket_controls = []
        self.basket_entries = []
        self._build_ui()
        self._set_connected(False)
        self._poll_timer()

    def _build_ui(self):
        frame = ttk.Frame(self.root, padding=12)
        frame.pack(fill="both", expand=True)
        frame.columnconfigure(0, weight=1)

        connection = ttk.LabelFrame(frame, text="Подключение", padding=8)
        connection.grid(row=0, column=0, sticky="ew")
        connection.columnconfigure(1, weight=1)
        ttk.Label(connection, text="IP").grid(row=0, column=0)
        ttk.Entry(connection, textvariable=self.host).grid(
            row=0, column=1, sticky="ew", padx=6
        )
        ttk.Label(connection, text="Порт").grid(row=0, column=2)
        ttk.Entry(connection, textvariable=self.port, width=7).grid(
            row=0, column=3, padx=6
        )
        ttk.Label(connection, text="Unit ID").grid(row=0, column=4)
        ttk.Entry(connection, textvariable=self.unit, width=5).grid(
            row=0, column=5, padx=6
        )
        ttk.Button(connection, text="Подключить", command=self.connect).grid(
            row=0, column=6, padx=4
        )
        ttk.Button(connection, text="Отключить", command=self.disconnect).grid(
            row=0, column=7, padx=4
        )
        ttk.Label(
            connection, textvariable=self.connection_status
        ).grid(row=1, column=0, columnspan=8, sticky="w", pady=(6, 0))

        water = ttk.LabelFrame(frame, text="Вода и нагрев", padding=8)
        water.grid(row=1, column=0, sticky="ew", pady=8)
        ttk.Label(water, textvariable=self.global_status).grid(
            row=0, column=0, columnspan=7, sticky="w"
        )
        self._button(water, "Открыть залив", 1, 0,
                     lambda: self.write(REG_FILL, 1))
        self._button(water, "Закрыть залив", 1, 1,
                     lambda: self.write(REG_FILL, 0))
        self._button(water, "Включить нагрев", 1, 2,
                     lambda: self.write(REG_HEAT, 1))
        self._button(water, "Выключить нагрев", 1, 3,
                     lambda: self.write(REG_HEAT, 0))
        ttk.Label(water, text="Уставка, °C").grid(row=1, column=4, padx=6)
        self.temperature_entry = ttk.Entry(
            water, textvariable=self.temperature, width=6
        )
        self.temperature_entry.grid(row=1, column=5)
        self._button(water, "Задать", 1, 6, self.write_temperature)
        self._button(water, "Открыть слив", 2, 0,
                     lambda: self.set_drain(False))
        self._button(water, "Закрыть слив", 2, 1,
                     lambda: self.set_drain(True))
        self.reset_button = self._button(
            water, "Сбросить аварию", 2, 2, self.reset_alarm
        )
        self._button(water, "Сохранить настройки", 2, 3,
                     lambda: self.write(REG_SERVICE_EXTENSION, 4))

        baskets = ttk.Frame(frame)
        baskets.grid(row=2, column=0, sticky="nsew")
        frame.rowconfigure(2, weight=1)
        for index in range(DRIVE_COUNT):
            baskets.columnconfigure(index, weight=1)
            panel = ttk.LabelFrame(
                baskets, text=f"Корзина № {index + 1}", padding=8
            )
            panel.grid(row=0, column=index, sticky="nsew", padx=4)
            ttk.Label(
                panel, textvariable=self.basket_status[index],
                justify="left"
            ).grid(row=0, column=0, columnspan=2, sticky="w")
            ttk.Label(panel, text="Время, с").grid(
                row=1, column=0, sticky="w", pady=(12, 0)
            )
            entry = ttk.Entry(
                panel, textvariable=self.basket_time[index], width=8
            )
            entry.grid(row=1, column=1, sticky="w", pady=(12, 0))
            self.basket_entries.append(entry)
            base = REG_BASKET_BASE + index * REG_BASKET_STRIDE
            self._basket_button(
                panel, "Задать время", 2, base,
                lambda basket=index: self.write_basket_time(basket)
            )
            self._basket_button(
                panel, "Начать варку", 3, base,
                lambda address=base: self.write(address, 11)
            )
            self._basket_button(
                panel, "Поднять досрочно", 4, base,
                lambda address=base: self.write(address, 12)
            )
            self._basket_button(
                panel, "Подтвердить готовность", 5, base,
                lambda address=base: self.write(address, 1)
            )

    def _button(self, parent, label, row, column, command):
        button = ttk.Button(parent, text=label, command=command)
        button.grid(row=row, column=column, padx=4, pady=4, sticky="w")
        self.controls.append(button)
        return button

    def _basket_button(self, parent, label, row, address, command):
        button = ttk.Button(parent, text=label, command=command)
        button.grid(row=row, column=0, columnspan=2, pady=4, sticky="ew")
        self.basket_controls.append((button, address, row))

    def _set_connected(self, connected):
        self.connected = connected
        for button in self.controls:
            button.state(["!disabled"] if connected else ["disabled"])
        for button, _, _ in self.basket_controls:
            button.state(["!disabled"] if connected else ["disabled"])
        if not connected:
            self.global_status.set("Нет данных")
            for status in self.basket_status:
                status.set("Нет данных")

    def connect(self):
        self.disconnect()
        try:
            host = self.host.get().strip()
            port = int(self.port.get())
            unit = int(self.unit.get())
            if not host or not 1 <= port <= 65535 or not 1 <= unit <= 247:
                raise ValueError("Проверьте IP, порт и Unit ID")
            self.client = ModbusTcpClient(host, port=port, timeout=1)
            if not self.client.connect():
                raise ConnectionError("TCP-соединение не установлено")
            self._read(False, REG_MODE, 2)
            self._set_connected(True)
            self.connection_status.set(f"Подключено: {host}:{port}")
            self.poll()
        except Exception as error:
            self.disconnect()
            self.connection_status.set(f"Ошибка: {error}")

    def disconnect(self):
        if self.client is not None:
            self.client.close()
        self.client = None
        self._set_connected(False)
        self.connection_status.set("Отключено")

    def _call(self, method, *args, **kwargs):
        parameters = inspect.signature(method).parameters
        key = next(
            (name for name in ("device_id", "slave", "unit")
             if name in parameters), None
        )
        if key:
            kwargs[key] = int(self.unit.get())
        return method(*args, **kwargs)

    def _read(self, input_registers, address, count):
        method = (
            self.client.read_input_registers if input_registers
            else self.client.read_holding_registers
        )
        response = self._call(method, address, count=count)
        if response.isError():
            raise RuntimeError(str(response))
        return response.registers

    def write(self, address, value):
        if not self.connected:
            return
        try:
            if not 0 <= value <= 65535:
                raise ValueError("Значение вне диапазона 0…65535")
            response = self._call(
                self.client.write_register, address, value
            )
            if response.isError():
                raise RuntimeError(str(response))
            self.poll()
        except Exception as error:
            messagebox.showerror("Modbus", str(error))

    def write_temperature(self):
        try:
            value = int(self.temperature.get())
            if not 30 <= value <= 100:
                raise ValueError("Уставка: 30…100 °C")
            self.write(REG_TEMPERATURE_C, value)
        except ValueError as error:
            messagebox.showerror("Температура", str(error))

    def write_basket_time(self, index):
        try:
            value = int(self.basket_time[index].get())
            if not 1 <= value <= 65535:
                raise ValueError("Время: 1…65535 секунд")
            address = REG_BASKET_BASE + index * REG_BASKET_STRIDE
            self.write(address + REG_BASKET_TIME_OFFSET, value)
        except ValueError as error:
            messagebox.showerror("Время", str(error))

    def set_drain(self, closed):
        try:
            bits = self._read(False, REG_VALVES_EXTENSION, 1)[0]
            value = bits | 2 if closed else bits & ~2
            self.write(REG_VALVES_EXTENSION, value)
        except Exception as error:
            messagebox.showerror("Слив", str(error))

    def reset_alarm(self):
        if messagebox.askyesno("Сброс аварии", "Причина аварии устранена?"):
            self.write(REG_SERVICE_EXTENSION, 6)

    def poll(self):
        if not self.connected:
            return
        mode, error = self._read(False, REG_MODE, 2)
        setpoint, heat_enable, fill_enable = self._read(
            False, REG_TEMPERATURE_C, 3
        )
        values = self._read(True, 0, 8)
        upper = self._read(True, INPUT_UPPER_LEVEL_EXTENSION, 1)[0]
        drain = self._read(True, INPUT_DRAIN_EXTENSION, 1)[0]
        reset_ready = self._read(
            True, INPUT_ALARM_RESET_EXTENSION, 1
        )[0]
        temperature_text = (
            "N/A" if values[2] == 0x8000 else f"{values[2] / 10:.1f}"
        )
        self.global_status.set(
            f"Режим {mode}; ошибка {error}; нагрев "
            f"{HEAT_NAMES.get(values[6], values[6])}; "
            f"ошибка нагрева {values[7]}\n"
            f"Температура {temperature_text} °C; уставка {setpoint} °C; "
            f"вода {'готова' if values[5] else 'не готова'}\n"
            f"Нижний уровень {values[3]}; верхний {upper}; "
            f"залив {fill_enable}; слив "
            f"{'закрыт' if drain else 'открыт'}; "
            f"термостат {heat_enable}; моточасы {values[1]}"
        )
        if self.root.focus_get() != self.temperature_entry:
            self.temperature.set(str(setpoint))
        self.reset_button.state(
            ["!disabled"] if reset_ready else ["disabled"]
        )
        for index in range(DRIVE_COUNT):
            base = REG_BASKET_BASE + index * REG_BASKET_STRIDE
            basket_mode, basket_error = self._read(False, base, 2)
            basket_time = self._read(
                False, base + REG_BASKET_TIME_OFFSET, 1
            )[0]
            stage, remaining, top, bottom = self._read(
                True, INPUT_BASKET_BASE +
                index * INPUT_BASKET_STRIDE, 4
            )
            self.basket_status[index].set(
                f"Режим {basket_mode}; ошибка {basket_error}\n"
                f"Этап: {STAGE_NAMES.get(stage, stage)}\n"
                f"Осталось: {remaining} с\n"
                f"Верх: {top}; низ: {bottom} (по времени)"
            )
            if self.root.focus_get() != self.basket_entries[index]:
                self.basket_time[index].set(str(basket_time))
            for button, address, row in self.basket_controls:
                if address != base:
                    continue
                enabled = (
                    (row == 2 and stage not in (1, 2, 3, 4, 7))
                    or (row == 3 and basket_mode == 1 and heat_enable == 1)
                    or (row == 4 and basket_mode != 99)
                    or (row == 5 and basket_mode in (1, 19))
                )
                button.state(["!disabled"] if enabled else ["disabled"])

    def _poll_timer(self):
        if self.connected:
            try:
                self.poll()
            except Exception as error:
                self.disconnect()
                self.connection_status.set(f"Ошибка связи: {error}")
        self.root.after(1000, self._poll_timer)


if __name__ == "__main__":
    window = tk.Tk()
    App(window)
    window.mainloop()
