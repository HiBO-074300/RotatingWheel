#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""RotatingWheel RS485 Modbus RTU 调试上位机。

依赖：pyserial
运行：python modbus_gui.py
"""

import struct
import threading
import time
import tkinter as tk
from queue import Queue, Empty
from tkinter import ttk, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    messagebox.showerror(
        "缺少依赖",
        "当前 Python 环境没有可用的 pyserial。\n\n"
        "请执行：\n"
        "python -m pip uninstall -y serial\n"
        "python -m pip install --force-reinstall pyserial"
    )
    raise SystemExit(1)

if not hasattr(serial, "Serial"):
    messagebox.showerror(
        "pyserial 被错误包覆盖",
        "检测到当前导入的 serial 不是 pyserial，没有 Serial 类。\n\n"
        "通常是安装了名为 serial 的错误包。请执行：\n\n"
        "python -m pip uninstall -y serial\n"
        "python -m pip install --force-reinstall pyserial\n\n"
        "然后重新运行本程序。"
    )
    raise SystemExit(1)


# ---------------- Modbus RTU 基础 ----------------

def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def hexs(data: bytes) -> str:
    return " ".join("%02X" % byte for byte in data)


def reg_u16(value: int) -> int:
    return value & 0xFFFF


def reg_i16(value: int) -> int:
    return value & 0xFFFF


def regs_i32(value: int):
    value &= 0xFFFFFFFF
    return [(value >> 16) & 0xFFFF, value & 0xFFFF]


def to_i16(value: int) -> int:
    return value - 0x10000 if value >= 0x8000 else value


def to_i32(high: int, low: int) -> int:
    value = (high << 16) | low
    return value - 0x100000000 if value >= 0x80000000 else value


def append_u16(frame: bytearray, value: int):
    """按 Modbus 大端格式追加一个 16 位寄存器值。"""
    value &= 0xFFFF
    frame.append((value >> 8) & 0xFF)
    frame.append(value & 0xFF)


class ModbusError(Exception):
    pass


class ModbusMaster:
    """最小 Modbus RTU 主站，只实现 0x03 / 0x06 / 0x10。"""

    def __init__(self):
        self.ser = None
        self.timeout = 0.3
        self.inter_frame_delay = 0.03
        self.raw_log = None

    @property
    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def open(self, port: str, baudrate: int = 9600):
        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.timeout,
        )
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def close(self):
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
        self.ser = None

    @staticmethod
    def _append_crc(frame: bytearray) -> bytes:
        crc = crc16(frame)
        frame.append(crc & 0xFF)
        frame.append((crc >> 8) & 0xFF)
        return bytes(frame)

    def _read_exact(self, count: int) -> bytes:
        data = bytearray()
        deadline = time.monotonic() + self.timeout
        while len(data) < count and time.monotonic() < deadline:
            chunk = self.ser.read(count - len(data))
            if not chunk:
                break
            data.extend(chunk)
        return bytes(data)

    def _transact(self, request: bytes, expected_len: int = None,
                  expect_response: bool = True):
        if not self.is_open:
            raise ModbusError("串口未连接")
        time.sleep(self.inter_frame_delay)
        self.ser.reset_input_buffer()
        if self.raw_log is not None:
            self.raw_log("TX " + hexs(request))
        self.ser.write(request)
        if not expect_response:
            return None

        head = self._read_exact(3)
        if self.raw_log is not None:
            self.raw_log("RX " + (hexs(head) if head else "<timeout>"))
        if len(head) < 3:
            raise ModbusError("响应超时")
        if head[1] & 0x80:
            tail = self._read_exact(2)
            response = head + tail
        else:
            if expected_len is None:
                expected_len = 8
            tail = self._read_exact(expected_len - 3)
            if self.raw_log is not None:
                self.raw_log("RX " + (hexs(tail) if tail else "<timeout>"))
            response = head + tail
        if len(response) < 5:
            raise ModbusError("响应过短")

        recv_crc = response[-2] | (response[-1] << 8)
        if crc16(response[:-2]) != recv_crc:
            raise ModbusError("CRC 校验失败")
        if response[1] & 0x80:
            raise ModbusError("Modbus 异常码 0x%02X" % response[2])
        return response

    def read_registers(self, slave: int, start: int, quantity: int):
        frame = bytearray([slave, 0x03])
        append_u16(frame, start)
        append_u16(frame, quantity)
        request = self._append_crc(frame)
        response = self._transact(request, expected_len=5 + 2 * quantity)
        count = response[2]
        if count != quantity * 2:
            raise ModbusError("读取寄存器数量不匹配")
        values = []
        for i in range(quantity):
            values.append((response[3 + i * 2] << 8) | response[4 + i * 2])
        return values

    def write_single(self, slave: int, address: int, value: int,
                     broadcast: bool = False):
        frame = bytearray([slave, 0x06])
        append_u16(frame, address)
        append_u16(frame, value)
        request = self._append_crc(frame)
        self._transact(request, expected_len=8, expect_response=not broadcast)

    def write_registers(self, slave: int, start: int, values,
                        broadcast: bool = False):
        frame = bytearray([slave, 0x10])
        append_u16(frame, start)
        append_u16(frame, len(values))
        frame.append(len(values) * 2)
        for value in values:
            append_u16(frame, value)
        request = self._append_crc(frame)
        self._transact(request, expected_len=8, expect_response=not broadcast)


# ---------------- GUI ----------------

class App:
    def __init__(self, root):
        self.root = root
        self.root.title("RotatingWheel Modbus 调试上位机")
        self.master = ModbusMaster()
        self.poll_after = None
        self.log_lock = threading.Lock()

        self.task_queue = Queue()
        self.result_queue = Queue()
        self.master.raw_log = self.raw_log_callback
        self.worker_stop = threading.Event()
        self.worker = threading.Thread(target=self.worker_loop, daemon=True)
        self.poll_enabled = False
        self.poll_pending = 0
        self.last_poll_error_log = 0.0

        self.slave_id = tk.IntVar(value=1)
        self.status_text = tk.StringVar(value="未连接")
        self.dev_id = tk.StringVar(value="-")
        self.fw_ver = tk.StringVar(value="-")
        self.status_reg = tk.StringVar(value="-")
        self.fault = tk.StringVar(value="-")
        self.wheel_speed = tk.StringVar(value="-")
        self.wheel_pos = tk.StringVar(value="-")
        self.wheel_done = tk.StringVar(value="-")
        self.steer_angle = tk.StringVar(value="-")
        self.steer_home = tk.StringVar(value="-")
        self.steer_home_err = tk.StringVar(value="-")
        self.steer_done = tk.StringVar(value="-")
        self.cmd_result = tk.StringVar(value="-")

        self.speed_set = tk.IntVar(value=500)
        self.dist_set = tk.IntVar(value=1000)
        self.pos_speed = tk.IntVar(value=300)
        self.steer_abs = tk.IntVar(value=90)
        self.steer_rel = tk.IntVar(value=-45)
        self.cfg_max_speed = tk.IntVar(value=1000)
        self.cfg_stop_band = tk.IntVar(value=5)
        self.cfg_steer_band = tk.IntVar(value=2)
        self.cfg_dev_id = tk.IntVar(value=1)
        self.wheel_decay = tk.StringVar(value="快衰减")
        self.steer_decay = tk.StringVar(value="快衰减")

        self.build_ui()
        self.refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.worker.start()
        self.root.after(50, self.drain_results)

    def build_ui(self):
        main = ttk.Frame(self.root, padding=8)
        main.grid(row=0, column=0, sticky="nsew")
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)

        conn = ttk.LabelFrame(main, text="串口连接", padding=6)
        conn.grid(row=0, column=0, columnspan=3, sticky="ew", pady=(0, 6))
        ttk.Label(conn, text="端口").grid(row=0, column=0)
        self.port_combo = ttk.Combobox(conn, width=22, state="readonly")
        self.port_combo.grid(row=0, column=1, padx=4)
        ttk.Button(conn, text="刷新", command=self.refresh_ports).grid(row=0, column=2)
        ttk.Label(conn, text="波特率").grid(row=0, column=3, padx=(8, 2))
        ttk.Label(conn, text="9600").grid(row=0, column=4)
        ttk.Label(conn, text="从机ID").grid(row=0, column=5, padx=(8, 2))
        ttk.Entry(conn, textvariable=self.slave_id, width=6).grid(row=0, column=6)
        self.btn_connect = ttk.Button(conn, text="连接", command=self.toggle_connect)
        self.btn_connect.grid(row=0, column=7, padx=(8, 2))
        self.btn_scan = ttk.Button(conn, text="扫描ID", command=self.scan_ids)
        self.btn_scan.grid(row=0, column=8, padx=(2, 2))
        ttk.Label(conn, textvariable=self.status_text, foreground="blue").grid(
            row=1, column=0, columnspan=8, sticky="w", pady=(4, 0))

        status = ttk.LabelFrame(main, text="状态监控", padding=6)
        status.grid(row=1, column=0, sticky="nw", padx=(0, 6), pady=(0, 6))
        rows = [
            ("设备ID", self.dev_id), ("固件版本", self.fw_ver),
            ("STATUS", self.status_reg), ("FAULT", self.fault),
            ("车轮速度 mm/s", self.wheel_speed), ("车轮位置 mm", self.wheel_pos),
            ("车轮到位", self.wheel_done), ("转向角度", self.steer_angle),
            ("转向回零", self.steer_home), ("转向错误", self.steer_home_err),
            ("转向到位", self.steer_done), ("命令结果", self.cmd_result),
        ]
        for i, (label, var) in enumerate(rows):
            ttk.Label(status, text=label, width=16).grid(row=i, column=0, sticky="w")
            ttk.Label(status, textvariable=var, width=12).grid(row=i, column=1, sticky="w")

        wheel = ttk.LabelFrame(main, text="车轮控制", padding=6)
        wheel.grid(row=1, column=1, sticky="nw", padx=(0, 6), pady=(0, 6))
        ttk.Label(wheel, text="恒速 mm/s").grid(row=0, column=0)
        ttk.Entry(wheel, textvariable=self.speed_set, width=10).grid(row=0, column=1)
        ttk.Button(wheel, text="执行", command=lambda: self.wheel_speed_cmd(True)).grid(row=0, column=2)
        ttk.Button(wheel, text="预载", command=lambda: self.wheel_speed_cmd(False)).grid(row=0, column=3)

        ttk.Label(wheel, text="距离 mm").grid(row=1, column=0)
        ttk.Entry(wheel, textvariable=self.dist_set, width=10).grid(row=1, column=1)
        ttk.Label(wheel, text="速度 mm/s").grid(row=2, column=0)
        ttk.Entry(wheel, textvariable=self.pos_speed, width=10).grid(row=2, column=1)
        ttk.Button(wheel, text="执行", command=lambda: self.wheel_pos_cmd(True)).grid(row=1, column=2, rowspan=2)
        ttk.Button(wheel, text="预载", command=lambda: self.wheel_pos_cmd(False)).grid(row=1, column=3, rowspan=2)

        ttk.Button(wheel, text="车轮停止", command=lambda: self.global_cmd(2)).grid(row=3, column=0, pady=(6, 0))
        ttk.Button(wheel, text="位置清零", command=lambda: self.global_cmd(6)).grid(row=3, column=1, pady=(6, 0))

        steer = ttk.LabelFrame(main, text="转向控制", padding=6)
        steer.grid(row=1, column=2, sticky="nw", pady=(0, 6))
        ttk.Label(steer, text="绝对角 0~359").grid(row=0, column=0)
        ttk.Entry(steer, textvariable=self.steer_abs, width=10).grid(row=0, column=1)
        ttk.Button(steer, text="执行", command=lambda: self.steer_abs_cmd(True)).grid(row=0, column=2)
        ttk.Button(steer, text="预载", command=lambda: self.steer_abs_cmd(False)).grid(row=0, column=3)

        ttk.Label(steer, text="相对角 +/-").grid(row=1, column=0)
        ttk.Entry(steer, textvariable=self.steer_rel, width=10).grid(row=1, column=1)
        ttk.Button(steer, text="执行", command=lambda: self.steer_rel_cmd(True)).grid(row=1, column=2)
        ttk.Button(steer, text="预载", command=lambda: self.steer_rel_cmd(False)).grid(row=1, column=3)

        ttk.Button(steer, text="转向回零", command=lambda: self.global_cmd(3)).grid(row=2, column=0, pady=(6, 0))
        ttk.Button(steer, text="转向停止", command=self.steer_stop).grid(row=2, column=1, pady=(6, 0))

        sync = ttk.LabelFrame(main, text="同步 / 全局", padding=6)
        sync.grid(row=2, column=0, columnspan=3, sticky="ew", pady=(0, 6))
        ttk.Button(sync, text="广播同步执行", command=self.broadcast_sync).grid(row=0, column=0)
        ttk.Button(sync, text="急停", command=lambda: self.global_cmd(2)).grid(row=0, column=1, padx=4)
        ttk.Button(sync, text="清故障", command=lambda: self.global_cmd(4)).grid(row=0, column=2, padx=4)
        ttk.Button(sync, text="读取配置", command=self.read_config).grid(row=0, column=3, padx=4)
        ttk.Button(sync, text="保存配置", command=lambda: self.global_cmd(5)).grid(row=0, column=4, padx=4)

        cfg = ttk.LabelFrame(main, text="配置写入", padding=6)
        cfg.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(0, 6))
        ttk.Label(cfg, text="最大速度 mm/s").grid(row=0, column=0)
        ttk.Entry(cfg, textvariable=self.cfg_max_speed, width=10).grid(row=0, column=1)
        ttk.Button(cfg, text="写", command=self.write_max_speed).grid(row=0, column=2)
        ttk.Label(cfg, text="车轮到位带 mm").grid(row=0, column=3, padx=(8, 0))
        ttk.Entry(cfg, textvariable=self.cfg_stop_band, width=10).grid(row=0, column=4)
        ttk.Button(cfg, text="写", command=self.write_stop_band).grid(row=0, column=5)
        ttk.Label(cfg, text="转向到位带 °").grid(row=1, column=0)
        ttk.Entry(cfg, textvariable=self.cfg_steer_band, width=10).grid(row=1, column=1)
        ttk.Button(cfg, text="写", command=self.write_steer_band).grid(row=1, column=2)
        ttk.Label(cfg, text="新从机ID").grid(row=1, column=3, padx=(8, 0))
        ttk.Entry(cfg, textvariable=self.cfg_dev_id, width=10).grid(row=1, column=4)
        ttk.Button(cfg, text="写", command=self.write_dev_id).grid(row=1, column=5)
        ttk.Label(cfg, text="车轮衰减").grid(row=2, column=0)
        ttk.Combobox(cfg, textvariable=self.wheel_decay,
                     values=("快衰减", "慢衰减"), state="readonly",
                     width=8).grid(row=2, column=1)
        ttk.Button(cfg, text="写", command=self.write_wheel_decay).grid(row=2, column=2)
        ttk.Label(cfg, text="转向衰减").grid(row=2, column=3, padx=(8, 0))
        ttk.Combobox(cfg, textvariable=self.steer_decay,
                     values=("快衰减", "慢衰减"), state="readonly",
                     width=8).grid(row=2, column=4)
        ttk.Button(cfg, text="写", command=self.write_steer_decay).grid(row=2, column=5)

        log = ttk.LabelFrame(main, text="日志", padding=6)
        log.grid(row=4, column=0, columnspan=3, sticky="nsew")
        main.rowconfigure(4, weight=1)
        self.log_text = tk.Text(log, height=10, width=100)
        self.log_text.grid(row=0, column=0, sticky="nsew")
        log.rowconfigure(0, weight=1)
        log.columnconfigure(0, weight=1)

    def log(self, message: str):
        with self.log_lock:
            stamp = time.strftime("%H:%M:%S")
            self.log_text.insert(tk.END, "[%s] %s\n" % (stamp, message))
            self.log_text.see(tk.END)

    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports:
            self.port_combo.current(0)

    def raw_log_callback(self, text):
        self.result_queue.put((self._append_raw_log, text, None))

    def _append_raw_log(self, text, error):
        self.log(text)

    def worker_loop(self):
        while not self.worker_stop.is_set():
            try:
                task = self.task_queue.get(timeout=0.2)
            except Empty:
                continue
            if task is None:
                self.task_queue.task_done()
                break
            func, args, kwargs, done = task
            try:
                result = func(*args, **kwargs)
                self.result_queue.put((done, result, None))
            except Exception as exc:
                self.result_queue.put((done, None, str(exc)))
            finally:
                self.task_queue.task_done()

    def submit(self, func, *args, done=None, **kwargs):
        self.task_queue.put((func, args, kwargs, done))

    def drain_results(self):
        try:
            while True:
                done, result, error = self.result_queue.get_nowait()
                if done is not None:
                    done(result, error)
        except Empty:
            pass
        self.root.after(50, self.drain_results)

    def toggle_connect(self):
        self.btn_connect.config(state="disabled")
        if self.master.is_open:
            self.poll_enabled = False
            self.stop_poll()
            self.submit(self.master.close, done=lambda r, e: self.on_disconnected())
            return
        port = self.port_combo.get()
        if not port:
            self.btn_connect.config(state="normal")
            messagebox.showwarning("提示", "请先选择串口")
            return
        self.status_text.set("连接中...")
        self.submit(lambda: self.master.open(port, 9600),
                    done=lambda r, e: self.on_connected(port, e))

    def on_connected(self, port, error):
        self.btn_connect.config(state="normal")
        if error:
            self.status_text.set("连接失败")
            messagebox.showerror("连接失败", error)
            return
        self.btn_connect.config(text="断开")
        self.status_text.set("已连接 %s @9600" % port)
        self.log("已连接 %s" % port)
        self.start_poll()

    def on_disconnected(self):
        self.btn_connect.config(state="normal")
        self.btn_connect.config(text="连接")
        self.status_text.set("已断开")
        self.log("串口已断开")

    def scan_ids(self):
        if not self.master.is_open:
            messagebox.showwarning("提示", "请先连接串口")
            return
        self.poll_enabled = False
        self.stop_poll()
        self.btn_scan.config(state="disabled")
        self.status_text.set("正在扫描从机 ID 1~32...")
        self.log("开始扫描从机 ID 1~32")
        self.submit(self._scan_worker, 1, 32, done=self.on_scan_done)

    def _scan_worker(self, start_id, end_id):
        old_timeout = self.master.timeout
        self.master.timeout = 0.15
        found = []
        try:
            for slave in range(start_id, end_id + 1):
                try:
                    self.master.read_registers(slave, 0x0000, 1)
                    found.append(slave)
                except Exception:
                    pass
        finally:
            self.master.timeout = old_timeout
        return found

    def on_scan_done(self, found, error):
        self.btn_scan.config(state="normal")
        if error:
            self.log("扫描失败: %s" % error)
            self.status_text.set("扫描失败")
        elif found:
            self.slave_id.set(found[0])
            self.cfg_dev_id.set(found[0])
            self.status_text.set("找到从机 ID %d" % found[0])
            self.log("找到从机 ID: %s" % ", ".join(str(x) for x in found))
        else:
            self.status_text.set("未找到从机")
            self.log("未找到从机（扫描 1~32）")
        if self.master.is_open:
            self.start_poll()

    def start_poll(self):
        self.stop_poll()
        self.poll_enabled = True
        self.schedule_poll()

    def stop_poll(self):
        self.poll_enabled = False
        if self.poll_after is not None:
            self.root.after_cancel(self.poll_after)
            self.poll_after = None

    def schedule_poll(self):
        if not self.poll_enabled:
            return
        if self.master.is_open and self.poll_pending == 0:
            self.submit_poll()
        self.poll_after = self.root.after(200, self.schedule_poll)

    def submit_poll(self):
        slave = int(self.slave_id.get())
        self.poll_pending = 4
        self.submit(self.master.read_registers, slave, 0x0000, 4,
                    done=lambda r, e, k=0: self.on_poll_done(k, r, e))
        self.submit(self.master.read_registers, slave, 0x0030, 4,
                    done=lambda r, e, k=1: self.on_poll_done(k, r, e))
        self.submit(self.master.read_registers, slave, 0x0050, 4,
                    done=lambda r, e, k=2: self.on_poll_done(k, r, e))
        self.submit(self.master.read_registers, slave, 0x0060, 2,
                    done=lambda r, e, k=3: self.on_poll_done(k, r, e))

    def on_poll_done(self, kind, result, error):
        try:
            if error:
                now = time.monotonic()
                if (now - self.last_poll_error_log) > 2.0:
                    self.log("轮询错误: %s" % error)
                    self.last_poll_error_log = now
            elif result:
                if kind == 0:
                    self.dev_id.set(str(result[0]))
                    self.fw_ver.set("0x%04X" % result[1])
                    self.status_reg.set("0x%04X" % result[2])
                    self.fault.set(str(result[3]))
                elif kind == 1:
                    self.wheel_speed.set(str(to_i16(result[0])))
                    self.wheel_pos.set(str(to_i32(result[1], result[2])))
                    self.wheel_done.set("是" if result[3] else "否")
                elif kind == 2:
                    self.steer_angle.set(str(result[0]))
                    self.steer_home.set(["失败", "回零中", "完成"][min(result[1], 2)])
                    self.steer_home_err.set(str(result[2]))
                    self.steer_done.set("是" if result[3] else "否")
                elif kind == 3:
                    self.cmd_result.set(str(result[1]))
        finally:
            if self.poll_pending > 0:
                self.poll_pending -= 1

    def command_done(self, success_message):
        def _done(result, error):
            if error:
                self.log("命令失败: %s" % error)
            else:
                self.log(success_message)
        return _done

    def wheel_speed_cmd(self, trigger: bool):
        slave = int(self.slave_id.get())
        speed = int(self.speed_set.get())
        values = [1, reg_i16(speed), 0, 0, 0, 1 if trigger else 0]
        message = "车轮恒速 %d mm/s，%s" % (speed, "执行" if trigger else "预载")
        self.submit(self.master.write_registers, slave, 0x0020, values,
                    done=self.command_done(message))

    def wheel_pos_cmd(self, trigger: bool):
        slave = int(self.slave_id.get())
        distance = int(self.dist_set.get())
        speed = int(self.pos_speed.get())
        values = [2, 0] + regs_i32(distance) + [speed, 1 if trigger else 0]
        message = "车轮定距 %d mm @ %d mm/s，%s" % (
            distance, speed, "执行" if trigger else "预载")
        self.submit(self.master.write_registers, slave, 0x0020, values,
                    done=self.command_done(message))

    def steer_abs_cmd(self, trigger: bool):
        slave = int(self.slave_id.get())
        angle = int(self.steer_abs.get()) % 360
        values = [1, reg_u16(angle), 1 if trigger else 0]
        message = "转向绝对 %d°，%s" % (angle, "执行" if trigger else "预载")
        self.submit(self.master.write_registers, slave, 0x0040, values,
                    done=self.command_done(message))

    def steer_rel_cmd(self, trigger: bool):
        slave = int(self.slave_id.get())
        angle = int(self.steer_rel.get())
        values = [2, reg_i16(angle), 1 if trigger else 0]
        message = "转向相对 %+d°，%s" % (angle, "执行" if trigger else "预载")
        self.submit(self.master.write_registers, slave, 0x0040, values,
                    done=self.command_done(message))

    def steer_stop(self):
        slave = int(self.slave_id.get())
        self.submit(self.master.write_registers, slave, 0x0040, [0, 0, 1],
                    done=self.command_done("转向停止"))

    def global_cmd(self, command: int):
        slave = int(self.slave_id.get())
        names = {2: "急停", 3: "转向回零", 4: "清故障", 5: "保存配置", 6: "位置清零"}
        message = "全局命令: %s" % names.get(command, str(command))
        self.submit(self.master.write_single, slave, 0x0060, command,
                    done=self.command_done(message))

    def broadcast_sync(self):
        self.submit(self.master.write_single, 0, 0x0060, 1,
                    broadcast=True,
                    done=self.command_done("广播同步执行"))

    def read_config(self):
        slave = int(self.slave_id.get())

        def done_speed(result, error):
            if error:
                self.log("读取配置失败: %s" % error)
            elif result:
                self.cfg_max_speed.set(result[0])
                self.cfg_stop_band.set(result[1])

        def done_steer(result, error):
            if error:
                self.log("读取配置失败: %s" % error)
            elif result:
                self.cfg_steer_band.set(result[0])

        def done_id(result, error):
            if error:
                self.log("读取配置失败: %s" % error)
            elif result:
                self.cfg_dev_id.set(result[0])

        def done_wheel_decay(result, error):
            if error:
                self.log("读取配置失败: %s" % error)
            elif result:
                self.wheel_decay.set("慢衰减" if result[0] else "快衰减")

        def done_steer_decay(result, error):
            if error:
                self.log("读取配置失败: %s" % error)
            elif result:
                self.steer_decay.set("慢衰减" if result[0] else "快衰减")
                self.log("已读取配置")

        self.submit(self.master.read_registers, slave, 0x0012, 2, done=done_speed)
        self.submit(self.master.read_registers, slave, 0x0016, 1, done=done_steer)
        self.submit(self.master.read_registers, slave, 0x07F0, 1, done=done_id)
        self.submit(self.master.read_registers, slave, 0x0026, 1, done=done_wheel_decay)
        self.submit(self.master.read_registers, slave, 0x0043, 1, done=done_steer_decay)

    def write_max_speed(self):
        value = int(self.cfg_max_speed.get())
        self.submit(self.master.write_single, int(self.slave_id.get()),
                    0x0012, value,
                    done=self.command_done("写最大速度 %d mm/s（需保存）" % value))

    def write_stop_band(self):
        value = int(self.cfg_stop_band.get())
        self.submit(self.master.write_single, int(self.slave_id.get()),
                    0x0013, value,
                    done=self.command_done("写车轮到位带 %d mm（需保存）" % value))

    def write_steer_band(self):
        value = int(self.cfg_steer_band.get())
        self.submit(self.master.write_single, int(self.slave_id.get()),
                    0x0016, value,
                    done=self.command_done("写转向到位带 %d°" % value))

    def write_dev_id(self):
        value = int(self.cfg_dev_id.get())
        self.submit(self.master.write_single, int(self.slave_id.get()),
                    0x07F0, value,
                    done=self.command_done("写新从机ID %d（需保存，建议重启）" % value))

    @staticmethod
    def _decay_value(var):
        return 1 if var.get() == "慢衰减" else 0

    def write_wheel_decay(self):
        value = self._decay_value(self.wheel_decay)
        self.submit(self.master.write_single, int(self.slave_id.get()),
                    0x0026, value,
                    done=self.command_done("车轮衰减: %s" % self.wheel_decay.get()))

    def write_steer_decay(self):
        value = self._decay_value(self.steer_decay)
        self.submit(self.master.write_single, int(self.slave_id.get()),
                    0x0043, value,
                    done=self.command_done("转向衰减: %s" % self.steer_decay.get()))

    def on_close(self):
        self.stop_poll()
        self.worker_stop.set()
        self.task_queue.put(None)
        self.worker.join(timeout=1.0)
        try:
            self.master.close()
        except Exception:
            pass
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
