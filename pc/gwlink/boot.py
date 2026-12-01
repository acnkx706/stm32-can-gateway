# -*- coding: utf-8 -*-
"""串口 Bootloader 升级协议：Z 探测、E 擦除、D 数据、X 校验。

线协议和超时时间照抄 杂项文件\\PC工具\\flash_app.py，那一版在真板上跑过。
与它的差别只有一处：库不打印过程信息，只把结果和最后一行原文交回去。
"""

import time

try:
    import serial
except ImportError as exc:  # 打包成独立 exe 时缺 pyserial 会走到这里
    raise ImportError("gwlink.boot 需要 pyserial，先 pip install pyserial") from exc

from .crc import crc16_kermit

__all__ = [
    "APP_BASE",
    "APP_SIZE",
    "BLOCK_BYTES",
    "SerialBoot",
    "auto_upgrade",
]

# 分区常量和 Boot/boot_config.h 一致（flash_app.py 第 90 到 92 行）
APP_BASE = 0x08004000
APP_SIZE = 108 * 1024
BLOCK_BYTES = 128

# 心跳、横幅、调试回显，一律不算回复（flash_app.py 第 216 到 228 行）
IGNORE_PREFIX = ("WAIT", "RX[", "=== BOOT ===", "BOOT:", "APP:", "TIME ", "\x00")
NOISY_PREFIX = ("REC,", "STAT ", "SD:", "SD ", "I2C", "MPU", "OLED", "CSV")


class _LineReader:
    """串口行读取，有数据就立刻返回，不干等 read() 的超时。"""

    def __init__(self, ser):
        self.ser = ser
        self.buf = b""

    def readline(self, timeout: float = 3.0):
        """返回一行（已去掉行尾换行）；超时返回 None。"""
        deadline = time.time() + timeout
        while True:
            if b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                return line.rstrip(b"\r").decode("ascii", "replace")
            remain = deadline - time.time()
            if remain <= 0:
                return None
            self.ser.timeout = min(0.02, max(0.005, remain))
            # 不能用 read(256)：回复只有 7 个字节，会干等满超时
            waiting = self.ser.in_waiting
            chunk = self.ser.read(waiting if waiting else 1)
            if chunk:
                self.buf += chunk


class SerialBoot:
    """串口升级客户端。打开串口失败抛 RuntimeError。"""

    def __init__(self, port: str, baud: int = 115200):
        """打开端口并清空接收缓冲。

        端口被占是常态（Keil 的 UART 窗口、串口助手、上一个脚本），
        所以照 flash_app.py 的做法每秒重试一次，最多 10 秒。
        """
        self.port = port
        self.baud = baud
        self.block_timeout = 3.0
        self.last_reply = ""
        self.ser = None
        for _attempt in range(10):
            try:
                self.ser = serial.Serial(port, baud, timeout=0.05, write_timeout=5)
                break
            except serial.SerialException:
                time.sleep(1.0)
        if self.ser is None:
            raise RuntimeError(
                f"{port} 打不开（等 10 秒仍未成功）。常见原因："
                "Keil 的 UART 窗口开着、串口助手开着、或上一个脚本没退干净")
        self._reader = _LineReader(self.ser)
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def _send(self, text: str) -> None:
        """发一行 ASCII，自动补回车换行。"""
        self.ser.write(text.encode("ascii") + b"\r\n")
        self.ser.flush()

    def _wait(self, prefixes, timeout: float):
        """等一行以 prefixes 之一开头，读到 FAIL 立刻返回；超时返回 (None, None)。

        不认识的行走 IGNORE_PREFIX 和 NOISY_PREFIX，不当成回复。
        认出来的那一行记在 last_reply 里，失败原因可以回给界面。
        """
        deadline = time.time() + timeout
        while True:
            remain = deadline - time.time()
            if remain <= 0:
                return None, None
            line = self._reader.readline(remain)
            if line is None:
                return None, None
            if not line.strip("\x00 \t"):
                continue
            if line.startswith(NOISY_PREFIX):
                continue
            if line.startswith("FAIL"):
                self.last_reply = line
                return "FAIL", line
            for prefix in prefixes:
                if line.startswith(prefix):
                    self.last_reply = line
                    return prefix, line
            if line.startswith(IGNORE_PREFIX):
                continue

    def probe(self) -> bool:
        """发未知命令 Z，回 FAIL 说明对面就是 Bootloader 升级模式。

        App 的解析器只认 T<数字> 和 U，Z 会被安静丢掉，所以“没回应”不代表故障。
        """
        self._send("Z")
        prefix, _line = self._wait(("FAIL",), timeout=1.5)
        return prefix == "FAIL"

    def _ensure_bootloader(self) -> bool:
        """确认板子在升级模式；App 在跑就先发 U 让它软复位进 Boot。

        U 是 App 的文本命令，不是 Boot 的 Z/E/D/X 线协议。
        最多三轮，和 flash_app.ensure_bootloader 一致。
        """
        for _attempt in range(3):
            if self.probe():
                return True
            self._send("U")
            prefix, _line = self._wait(("=== BOOT ===", "FAIL"), timeout=6.0)
            if prefix == "=== BOOT ===":
                time.sleep(0.3)
                continue
            if prefix == "FAIL":
                continue
            time.sleep(0.5)
        return False

    def erase(self, size: int) -> bool:
        """发 E<十进制字节数> 声明总长度，回 E0 表示接受。"""
        size = int(size)
        if size <= 0:
            return False
        self._send(f"E{size}")
        prefix, _line = self._wait(("E0", "E1"), timeout=8.0)
        return prefix == "E0"

    def write(self, data: bytes, progress=None) -> bool:
        """按 D<4 位块号><hex 数据> 停等发送，每块最多 128 字节。

        记录仪擦写 Flash 时串口收不到字节，所以必须一块一确认：
        K<块号> 表示已写进 Flash，N<块号> 表示要从那一块重发。
        progress 每块调用一次，参数是 (已写字节, 总字节)。
        """
        total = len(data)
        if total == 0:
            return False
        n_blocks = (total + BLOCK_BYTES - 1) // BLOCK_BYTES
        index = 0
        rewinds = 0
        while index < n_blocks:
            block = data[index * BLOCK_BYTES:(index + 1) * BLOCK_BYTES]
            tries = 0
            while True:
                tries += 1
                self._send(f"D{index:04X}{block.hex().upper()}")
                prefix, line = self._wait(("K", "N"), timeout=self.block_timeout)
                if prefix == "K":
                    try:
                        got = int(line[1:5], 16)
                    except (TypeError, ValueError):
                        return False
                    if got != index:
                        return False
                    break
                if prefix == "N":
                    try:
                        want = int(line[1:5], 16)
                    except (TypeError, ValueError):
                        return False
                    if want >= n_blocks:
                        return False
                    rewinds += 1
                    if rewinds > 200:
                        return False
                    index = want
                    block = data[index * BLOCK_BYTES:(index + 1) * BLOCK_BYTES]
                    tries = 0
                    continue
                if prefix == "FAIL":
                    return False
                if tries >= 5:
                    return False
            index += 1
            if progress is not None:
                progress(min(index * BLOCK_BYTES, total), total)
        return True

    def finish(self, crc: int) -> bool:
        """发 X<4 位十六进制整体 CRC>，回 PASS 表示校验通过并已写回第 0 页。"""
        self._send(f"X{int(crc) & 0xFFFF:04X}")
        prefix, _line = self._wait(("PASS",), timeout=10.0)
        return prefix == "PASS"

    def upgrade(self, data: bytes, progress=None) -> tuple[bool, str]:
        """完整升级，返回 (是否成功, 给界面显示的说明文字)。

        流程：确认 Bootloader（必要时发 U）、E 声明长度、D 逐块、X 校验。
        失败说明会指出卡在哪一步，并带上 MCU 最后一行回复。
        """
        if not data:
            return False, "镜像为空"
        if len(data) > APP_SIZE:
            return False, f"镜像 {len(data)} 字节，超过 App 区上限 {APP_SIZE} 字节"
        if not self._ensure_bootloader():
            return False, "没确认板子在升级模式：查供电，或者 App 卡死收不到 U"
        if not self.erase(len(data)):
            return False, f"E 长度声明没被接受（最后回复：{self.last_reply or '超时'}）"
        if not self.write(data, progress=progress):
            return False, f"数据块传输失败（最后回复：{self.last_reply or '超时'}）"
        if not self.finish(crc16_kermit(data)):
            return False, f"X 整体校验没通过（最后回复：{self.last_reply or '超时'}）"
        return True, "PASS，第 0 页已写回并跳转"

    def close(self) -> None:
        """关串口，可以重复调用。"""
        if self.ser is not None:
            try:
                self.ser.close()
            except (OSError, serial.SerialException):
                pass
            self.ser = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


def auto_upgrade(port: str, data: bytes, baud: int = 115200, progress=None) -> tuple[bool, str]:
    """串口升级的高层入口，界面只需要调这一个。

    打开串口后先发 Z 探测。如果对面是 App 在跑，就裸发一行 U 请它进 Boot，
    等 Boot 横幅或再探一次，直到 Z 回 FAIL cmd，再走 E、D、X。
    串口是独占的，调用方必须先把主界面那条连接断掉再调。
    """
    boot = None
    try:
        boot = SerialBoot(port, baud)
        return boot.upgrade(data, progress=progress)
    except (RuntimeError, OSError) as exc:
        return False, str(exc)
    finally:
        if boot is not None:
            boot.close()
