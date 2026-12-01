#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""工业记录仪上位机（串口 + 经网关双通道）

依赖 Python 3.8 以上自带的 tkinter，加上 pyserial。没有第三个第三方包。

两条传输：

串口 COMxx 保留旧版全部能力：自由文本日志、一键命令、自动对时、十一通道曲线、
REC 落 CSV、串口 Boot 升级向导。

经网关走 192.168.1.100:5000 的 TCP 行协议，再经 ISO-TP 到 CAN 上的 UDS。
它是一问一答的行协议，没有异步推送，所以日志页改成用 CAP 与 CAPQ 轮询抓帧，
按帧展示并解码。

协议细节全部在 gwlink（crc / tcpchan / uds / boot / recparse）。
本文件只负责界面、线程和编排。

自检（不连硬件）：python recorder_gui.pyw --selftest
"""

import os
import re
import sys
import csv
import time
import math
import queue
import contextlib
import threading
import subprocess
from datetime import datetime

import tkinter as tk
from tkinter import ttk, filedialog, messagebox

HERE = os.path.dirname(os.path.abspath(__file__))
STM32_DIR = os.path.dirname(HERE)
OLD_TOOLS = os.path.join(HERE, "legacy")   # 旧版工具目录（可选；不存在时相关分支自动跳过）

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    raise SystemExit("缺少 pyserial：请先  pip install pyserial")

# gwlink 由同事并行实现，接口冻结在 design.md 第 4 节。这里按契约导入，
# 缺失时不炸：界面照常起来，只是把"经网关"和"Boot 升级"标成不可用。
GW = False
GW_ERR = ""
Chan = Uds = SerialBoot = None
gw_parse_rec = gw_parse_kv = gw_classify = gw_classify_pair = None
gw_crc16 = None
gw_auto_upgrade = None
try:
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    from gwlink.tcpchan import Chan
    from gwlink.uds import Uds
    from gwlink.boot import SerialBoot
    from gwlink.recparse import parse_rec as gw_parse_rec
    from gwlink.recparse import parse_kv as gw_parse_kv
    from gwlink.recparse import classify as gw_classify
    try:
        from gwlink.recparse import classify_pair as gw_classify_pair
    except Exception:
        gw_classify_pair = None
    try:
        from gwlink.crc import crc16_kermit as gw_crc16
    except Exception:
        gw_crc16 = None
    try:
        from gwlink.boot import auto_upgrade as gw_auto_upgrade
    except Exception:
        gw_auto_upgrade = None
    GW = True
except Exception as _exc:                  # 接口没落地或落地了一半，都当"未就绪"
    GW_ERR = repr(_exc)

VERSION = "2026-11-28 双通道首版"

# ---------------------------------------------------------------------------
# 常量
# ---------------------------------------------------------------------------
DEFAULT_BAUD = 115200
APP_SIZE = 108 * 1024                 # App 区上限，超了不发（分区约束，不是协议）
DEFAULT_HOST = "192.168.1.100"
DEFAULT_PORT = 5000
MAX_LOG_LINES = 4000                  # Text 缓冲上限，超出裁最老的
MAX_FRAME_ROWS = 500                  # 抓帧表保留行数
CURVE_POINTS = 300                    # 每通道保留点数

PROJECT_DIR = os.path.join(STM32_DIR, "项目1：工业记录仪", "工业记录仪")
DEFAULT_AXF = os.path.join(PROJECT_DIR, "Objects", "Project.axf")
FROMELF_CANDIDATES = [
    os.environ.get("KEIL_FROMELF", ""),
    r"C:\Keil_v5\ARM\ARM_Compiler_5.06u7\BIN\fromelf.exe",
    r"C:\Keil_v5\ARM\ARM_Compiler_5.06u7\bin64\fromelf.exe",
    r"C:\Keil_v5\ARM\BIN\fromelf.exe",
]
LOG_DIR = os.path.join(HERE, "logs")

# REC 行的 16 个字段，顺序与固件 printf 一致；CSV 表头也用它
REC_FIELDS = ("seq", "tick", "press", "rtc", "ax", "ay", "az", "gx", "gy", "gz",
              "temp_ds", "temp_chip", "humi", "light", "vbat", "crc")

# 记录仪上报用的 CAN ID。0x101 到 0x105 是业务帧，0x0A0 是网关下发的对时帧。
CAN_ROTATE = (0x101, 0x102, 0x103, 0x104, 0x105)
CAN_ID_TIMESYNC = 0x0A0
CAN_TS_MAGIC = 0xA7
CAN_TS_SRC = {0: "网关也没准", 1: "PC", 2: "SNTP", 3: "ESP32"}
CAN_LAYOUT_VER = 3                    # 0x102 第 4 字节；3 = 五帧拼一行

# 0x102 状态位，含义抄自 freertos_demo.c 的组帧处
CAN_ST_BITS = (("温度有效", 0x01), ("湿度有效", 0x02), ("气压有效", 0x04),
               ("姿态有效", 0x08), ("SD 正常", 0x10), ("RTC 已校", 0x20),
               ("保留", 0x40))

DISPLAY_MONO = ("Consolas", 10)


def unix_now():
    """标准 Unix 秒，UTC 口径。"""
    return int(time.time())


def fmt_diff(sec):
    """把秒差写成 +3s / -12s 这种形式；None 表示还不知道。"""
    if sec is None:
        return "-"
    return "%+ds" % int(sec)


def hex_to_bytes(text):
    """把十六进制输入转成 bytes，允许空格、冒号、逗号、0x 前缀。

    非法输入抛 ValueError，调用方负责把话说到界面上。
    """
    s = re.sub(r"0[xX]", "", text or "")
    s = re.sub(r"[\s,:;_\-]", "", s)
    if not s:
        raise ValueError("没有输入十六进制")
    if len(s) % 2:
        raise ValueError("十六进制位数必须是偶数（现在 %d 位）" % len(s))
    if re.search(r"[^0-9A-Fa-f]", s):
        raise ValueError("只能包含 0 到 9 和 A 到 F")
    return bytes.fromhex(s)


def bytes_hex(data):
    """字节串转成 '10 02' 形态，None 显示成 "无响应"。"""
    if data is None:
        return "无响应"
    if isinstance(data, (bytes, bytearray)):
        return " ".join("%02X" % b for b in data)
    return str(data)


# ---------------------------------------------------------------------------
# 行解析：优先用 gwlink.recparse，没有就退到本文件里的同语义实现
# ---------------------------------------------------------------------------
RE_REC = re.compile(r"(\w+)<(-?\d+)>")
RE_KV = re.compile(r"(\w+)=(-?\d+)")
RE_IDLE = re.compile(r"IDLE:\s*(\d+)/1000\s*ms\s*hook\s*(\d+)/s\s*blank\s*(\d+)")
RE_TIME_OK = re.compile(r"TIME OK ->.*\(unix=(\d+)\)")
RE_RTC_NOW = re.compile(r"RTC now = .*\(unix=(\d+)\)")
RE_IMG_VER = re.compile(r"APP:\s*img\s*ver=(\d+)\s*build=(\d+)")
RE_PARAM = re.compile(r"PARAM:\s*img=(\d+)\s*boot=(\d+)\s*seq=(\d+)\s*flags=([0-9A-Fa-f]+)\s*min=(\d+)")


def _rec_builtin(line):
    """REC,seq<1>,tick<2> 这种行转 dict；字段不全返回 None。"""
    d = dict(RE_REC.findall(line))
    if not d or any(k not in d for k in REC_FIELDS):
        return None
    return {k: int(d[k]) for k in REC_FIELDS}


def _kv_builtin(line):
    """STAT acq=1 proc=2 这种行转 dict，包括 IDLE 行的 hook= 和 blank=。"""
    return {k: int(v) for k, v in RE_KV.findall(line)}


def parse_rec(line):
    """REC 行转 dict；优先用 gwlink 的实现，它不在时用本地等价实现。"""
    if gw_parse_rec is not None:
        try:
            d = gw_parse_rec(line)
            if d:
                return d
        except Exception:
            pass
    return _rec_builtin(line)


def parse_kv(line):
    """通用 k=v 解析；优先用 gwlink 的实现。"""
    if gw_parse_kv is not None:
        try:
            d = gw_parse_kv(line)
            if d:
                return d
        except Exception:
            pass
    return _kv_builtin(line)


CAT_TAG = {"REC": "rec", "STAT": "stat", "ERR": "err", "BOOT": "boot", "SD": "sd",
           "TIME": "time", "UDS": "uds", "DBG": "dbg", "INFO": "info", "TXT": "txt"}


def _classify_builtin(line):
    """本地分类：返回 (颜色标签, 类别)。"""
    s = line.strip()
    if not s:
        return None, None
    if s.startswith("REC,"):
        return "rec", "REC"
    if s.startswith(("STAT", "IDLE")):
        return "stat", "STAT"
    if s.startswith(("!!!", "!!", "FAIL", "* BAD")) or "FAILED" in s:
        return "err", "ERR"
    if s.startswith(("GOLD", "DROP", "BOOT:", "=== BOOT", "APP:", "G:")):
        return "boot", "BOOT"
    if s.startswith(("SD:", "SD ", "W25")):
        return "sd", "SD"
    if s.startswith(("TIME ", "CLK:")):
        return "time", "TIME"
    if s.startswith(("[UDS]", "UDS")):
        return "uds", "UDS"
    if s.startswith(("DISP", "SONAR", "OLED", "I2C", "MPU", "WIRE", "DHT")):
        return "dbg", "DBG"
    return "txt", "TXT"


def classify(line):
    """行分类，返回 (颜色标签, 类别)。

    gwlink 同时提供 classify 和 classify_pair：后者就是旧版那个返回元组的接口，
    这里优先用它，省得把类别到颜色的映射抄两遍。gwlink 不在时才走本地实现。
    """
    if gw_classify_pair is not None:
        try:
            return gw_classify_pair(line)
        except Exception:
            pass
    if gw_classify is not None:
        try:
            cat = gw_classify(line)
            if not cat:
                return None, None
            cat = str(cat).upper()
            return CAT_TAG.get(cat, "txt"), cat
        except Exception:
            pass
    return _classify_builtin(line)


# ---------------------------------------------------------------------------
# CAN 帧解码（只做显示用的一维查表，不含拆帧、CRC、重传）
# ---------------------------------------------------------------------------
def _u16(b, o):
    return b[o] | (b[o + 1] << 8)


def _i16(b, o):
    v = _u16(b, o)
    return v - 0x10000 if v & 0x8000 else v


def _u32(b, o):
    return b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24)


def decode_can_frame(can_id, data):
    """把一帧 CAN 载荷解成字段子集，返回 dict；长度不够返回 None。

    布局来源是记录仪固件 freertos_demo.c 的组帧处（2026-11-27 版本）：
    0x101 温度/湿度/气压，0x102 序号/状态/布局版本/RTC，
    0x103 三轴加速度/电池，0x104 三轴角速度/光照，0x105 芯片温度/距离/tick。
    气压在原帧里是 Pa，这里乘 10 换成本工程统一的"×10 Pa"口径（和串口 REC 一致）。
    """
    if not data:
        return None
    d = bytes(data)
    if can_id == 0x101:
        if len(d) < 8:
            return None
        return {"temp_ds": _i16(d, 0), "humi": _u16(d, 2), "press": _u32(d, 4) * 10}
    if can_id == 0x102:
        if len(d) < 8:
            return None
        return {"seq": _u16(d, 0), "st": d[2], "ver": d[3], "rtc": _u32(d, 4)}
    if can_id == 0x103:
        if len(d) < 8:
            return None
        return {"ax": _i16(d, 0), "ay": _i16(d, 2), "az": _i16(d, 4), "vbat": _u16(d, 6)}
    if can_id == 0x104:
        if len(d) < 8:
            return None
        return {"gx": _i16(d, 0), "gy": _i16(d, 2), "gz": _i16(d, 4), "light": _u16(d, 6)}
    if can_id == 0x105:
        if len(d) < 8:
            return None
        return {"temp_chip": _i16(d, 0), "sonar": _u16(d, 2), "tick": _u32(d, 4)}
    if can_id == CAN_ID_TIMESYNC:
        if len(d) < 8 or d[0] != CAN_TS_MAGIC:
            return None
        return {"ts_seq": d[1], "ts_unix": _u32(d, 2), "ts_src": d[6]}
    return None


def norm_gw_time(d):
    """网关 TIME 的回复统一成 dict，五个字段都转 int，缺的给 None。

    gwlink 的 time() 按契约回 dict，但字段可能是字符串，也可能整条回的是原文，
    所以两种形态都在这里收口，界面只认 int。
    """
    if isinstance(d, str):
        d = {k: v for k, v in re.findall(r"(\w+)=(\d+)", d)}
    if not isinstance(d, dict):
        return {}
    out = {}
    for k in ("unix", "src", "cnt", "trust", "rec"):
        v = d.get(k)
        try:
            out[k] = int(str(v).strip())
        except Exception:
            out[k] = None
    return out


def parse_capq(r):
    """CAPQ 的返回统一成 (ID 或 None, 8 字节或 None)。

    gwlink 的 capq() 按契约回 bytes；旧固件的文本是 "RX 101 02 08 ..."。
    两种都认：接口实现细节变化时，界面不该跟着坏。
    """
    if r is None:
        return None, None
    if isinstance(r, (bytes, bytearray)):
        data = bytes(r)
        return None, (data if data else None)
    s = str(r).strip()
    if not s or "EMPTY" in s.upper():
        return None, None
    parts = s.split()
    hint = None
    if parts and parts[0].upper() == "RX":
        if len(parts) < 2:
            return None, None
        try:
            hint = int(parts[1], 16)
        except ValueError:
            hint = None
        parts = parts[2:]
    try:
        data = bytes(int(p, 16) for p in parts)
    except ValueError:
        return None, None
    return hint, (data if data else None)


# ---------------------------------------------------------------------------
# 无效值的判定（显示层，不动协议、不动 CSV 的原始字节）
# ---------------------------------------------------------------------------
# 判据用量程而不是只认某个哨兵数：和网关上位机 gateway_gui.pyw 的 DATA_LIMITS 同一口径，
# 这里换成 REC 的原始整数单位（温度乘 100、湿度乘 10、气压乘 10 Pa）。
# 三处依据都在记录仪源码里：
# 温度：DS18B20 量程 -55 到 125 摄氏度，读失败写 DS18B20_INVALID(-32768)，
#   换算后 -327.68 摄氏度，落在量程外。
# 湿度：DHT22 量程 0 到 100 %RH，未接或读失败写 0xFFFF，换算后 6553.5 %RH，
#   落在量程外。
# 气压：BMP280 读失败时 rec.press 置 0；记录仪 STAT 判气压有效用的就是
#   300000 到 1100000（乘 10 Pa，即 300 到 1100 hPa）。
# 为什么用量程：将来固件再加同族哨兵，界面不改也不会把它画成正常值。
RAW_LIMITS = {
    "temp_ds": (-5500, 12500),      # 摄氏度乘 100
    "humi": (0, 1000),              # %RH 乘 10
    "press": (300000, 1100000),     # Pa 乘 10（300 到 1100 hPa）
}


def raw_ok(field, raw):
    """原始值是不是有效测量值；没有量程约定的字段一律算有效。

    注意 sonar 和 light 不在表里：sonar 的 0 是"无回波"的约定值，
    light 的 0 是全暗，两者都是合法读数，不能当故障。
    """
    limits = RAW_LIMITS.get(field)
    if limits is None:
        return True
    try:
        value = int(raw)
    except (TypeError, ValueError):
        return False
    return limits[0] <= value <= limits[1]


def curve_series(field, raw_values, fn):
    """把原始序列转成绘图序列：无效位置留 None，也不参与定标。

    为什么留 None 而不是直接剔除：剔除会让前后两个有效点直接连起来，
    中间那段"没读到"被一条直线抹掉，看起来比显示 0 更像真的。
    """
    out = []
    for value in raw_values:
        if not raw_ok(field, value):
            out.append(None)
            continue
        try:
            out.append(fn(value))
        except Exception:
            out.append(None)
    return out


def split_segments(series):
    """按 None 把绘图序列切成若干段，每段是 [(下标, 值)]。

    None 处断开，所以无效点两侧不会连成一条线。
    """
    segments = []
    current = []
    for index, value in enumerate(series):
        if value is None:
            if current:
                segments.append(current)
                current = []
            continue
        current.append((index, value))
    if current:
        segments.append(current)
    return segments


def chart_value_label(fmt, series):
    """图表右上角的文字：当前值 [最小 ~ 最大]；没有数据返回 None。

    当前这一拍无效时，当前值显示 --，区间仍按历史有效点算，
    这样"刚断了一下"和"一直是坏的"能区分开。
    """
    good = [value for value in series if value is not None]
    if not good:
        return "--（全部无效）" if series else None
    low, high = min(good), max(good)
    if series[-1] is None:
        return "--  [%.12s ~ %.12s]" % (fmt % low, fmt % high)
    return "%s  [%.12s ~ %.12s]" % (fmt % series[-1], fmt % low, fmt % high)


# 每帧的字段说明表，抓帧表的"解析"列和界面上的图例都用它
FRAME_FIELDS = {
    0x101: (("temp_ds", "温度", "%.2f C", lambda v: v / 100.0),
            ("humi", "湿度", "%.1f %%", lambda v: v / 10.0),
            ("press", "气压", "%.2f hPa", lambda v: v / 1000.0)),
    0x102: (("seq", "序号", "%d", lambda v: v),
            ("rtc", "RTC", "%d", lambda v: v),
            ("st", "状态", "0x%02X", lambda v: v),
            ("ver", "布局", "%d", lambda v: v)),
    0x103: (("ax", "ax", "%.2f g", lambda v: v / 2048.0),
            ("ay", "ay", "%.2f g", lambda v: v / 2048.0),
            ("az", "az", "%.2f g", lambda v: v / 2048.0),
            ("vbat", "电压", "%.2f V", lambda v: v * 3.3 / 4095.0 * 3.0)),
    0x104: (("gx", "gx", "%.1f d/s", lambda v: v / 16.4),
            ("gy", "gy", "%.1f d/s", lambda v: v / 16.4),
            ("gz", "gz", "%.1f d/s", lambda v: v / 16.4),
            ("light", "光照", "%.0f %%", lambda v: 100.0 - v / 4095.0 * 100.0)),
    0x105: (("temp_chip", "芯片温度", "%.2f C", lambda v: v / 100.0),
            ("sonar", "距离", "%d mm", lambda v: v),
            ("tick", "tick", "%d ms", lambda v: v)),
    CAN_ID_TIMESYNC: (("ts_unix", "Unix", "%d", lambda v: v),
                      ("ts_src", "来源", "%s", lambda v: CAN_TS_SRC.get(v, str(v))),
                      ("ts_seq", "序号", "%d", lambda v: v)),
}


def describe_frame(can_id, fields):
    """把一帧的解码结果写成一行人话，给抓帧表的解析列用。

    无效哨兵在这里就显示成 --：抓帧表是用户判断"传感器到底读到没有"的第一现场，
    把 0xFFFF 印成 6553.5 %RH 会让人以为湿度爆表。
    """
    if not fields:
        return ""
    spec = FRAME_FIELDS.get(can_id, ())
    out = []
    for key, name, fmt, fn in spec:
        if key not in fields:
            continue
        if not raw_ok(key, fields[key]):
            out.append("%s=--" % name)
            continue
        try:
            text = fmt % fn(fields[key])
        except Exception:
            out.append("%s=%r" % (name, fields[key]))
            continue
        if key == "sonar" and fields[key] == 0:
            text += "（无回波，正常约定）"
        out.append("%s=%s" % (name, text))
    return "  ".join(out)


# 曲线通道表：(REC 字段, 标题, 原始值到物理量, 当前值格式)
# 气压换算改过一次：旧版除以 100 得到 10235，比真值大十倍；
# 固件注释写明 hPa 等于 Pa 除以 100，而 REC 里的 press 是 Pa 乘 10，所以是除以 1000。
CHARTS = [
    ("temp_ds", "温度 DS18B20 (C)", lambda v: v / 100.0, "%.2f"),
    ("humi", "湿度 DHT22 (%RH)", lambda v: v / 10.0, "%.1f"),
    ("press", "气压 BMP280 (hPa)", lambda v: v / 1000.0, "%.2f"),
    ("vbat", "电池电压 (V, 三分压回算)", lambda v: v * 3.3 / 4095.0 * 3.0, "%.2f"),
    ("light", "光敏亮度 (%, 反向, 未 lux 标定)", lambda v: 100.0 - v / 4095.0 * 100.0, "%.0f"),
    ("ax", "加速度 X (g)", lambda v: v / 2048.0, "%.2f"),
    ("ay", "加速度 Y (g)", lambda v: v / 2048.0, "%.2f"),
    ("az", "加速度 Z (g)", lambda v: v / 2048.0, "%.2f"),
    ("gx", "角速度 X (d/s)", lambda v: v / 16.4, "%.1f"),
    ("gy", "角速度 Y (d/s)", lambda v: v / 16.4, "%.1f"),
    ("gz", "角速度 Z (d/s)", lambda v: v / 16.4, "%.1f"),
    ("roll", "倾角 Roll (度) 融合", lambda v: float(v), "%.1f"),
    ("pitch", "倾角 Pitch (度) 融合", lambda v: float(v), "%.1f"),
]

# 仪表盘两套格子：串口能拿到 STAT 的内部计数，经网关只能拿到帧上带的东西
DASH_SERIAL = [("acq", "采集"), ("proc", "处理"), ("drop", "丢帧"), ("qmax", "队列峰"),
               ("sd_err", "SD 错误"), ("sd_last", "SD 末次"), ("idle_ms", "空闲 ms"),
               ("blank", "空白页"), ("i2c_max", "I2C 峰 us"), ("up_s", "运行 s"),
               ("rtc", "RTC"), ("t_sync", "对时"), ("img", "镜像 ver"), ("min", "版本下限")]
DASH_GATEWAY = [("seq", "序号"), ("tick", "tick ms"), ("rtc", "RTC"), ("st", "状态位"),
                ("frames", "抓帧数"), ("hz", "每通道 Hz"), ("ver", "布局版本"),
                ("ts", "0x0A0 对时"), ("sonar", "距离 mm"), ("temp_chip", "芯片 C")]


class LineReader:
    """按行读串口：有数据立刻返回，没数据最多等 timeout 秒。"""

    def __init__(self, ser):
        self.ser = ser
        self.buf = b""

    def readline(self, timeout=0.2):
        deadline = time.time() + timeout
        while True:
            if b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                return line.rstrip(b"\r").decode("ascii", "replace")
            remain = deadline - time.time()
            if remain <= 0:
                return None
            self.ser.timeout = min(0.02, max(0.005, remain))
            n = self.ser.in_waiting
            chunk = self.ser.read(n if n else 1)
            if chunk:
                self.buf += chunk


# ---------------------------------------------------------------------------
# 两条链路
# ---------------------------------------------------------------------------
class SerialLink:
    """串口链路：一个读线程把每一行送进主队列，写操作留在界面线程。"""

    def __init__(self, app, port, baud):
        self.app = app
        self.port = port
        self.baud = int(baud)
        self.ser = None
        self.alive = False
        self.rx = 0
        self.tx = 0
        self._thread = None

    def open(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=5)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.alive = True
        self._thread = threading.Thread(target=self._reader, daemon=True, name="serial-rx")
        self._thread.start()

    def _reader(self):
        lr = LineReader(self.ser)
        while self.alive:
            try:
                line = lr.readline(0.15)
            except Exception as exc:
                if self.alive:
                    self.app.post("warn", "读串口失败：%r" % (exc,))
                break
            if line is None:
                continue
            self.rx += len(line) + 2
            self.app.post("line", line)

    def send(self, text):
        """发一行纯 ASCII 命令；失败返回 False 并把原因送到界面。"""
        if not self.ser:
            return False
        try:
            self.ser.write(text.encode("ascii") + b"\r\n")
            self.ser.flush()
        except Exception as exc:
            self.app.post("warn", "写串口失败：%r" % (exc,))
            return False
        self.tx += len(text) + 2
        self.app.post("tx", text)
        return True

    def close(self):
        self.alive = False
        if self.ser:
            try:
                self.ser.write(b"P0\r\n")
                self.ser.flush()
            except Exception:
                pass
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None


class GatewayLink:
    """经网关链路：TCP 一问一答，所有 Chan 调用都在同一把锁里。

    为什么必须串行：TCP 5000 是一行命令一行的流，两个线程同时收发会把
    请求和回包配错。抓帧线程和 UDS 操作因此共用 self.lock。

    为什么抓帧要轮转：CAP 只认一个 ID，而且会清掉上一轮的抓帧计数，
    所以每个 ID 必须连续 CAPQ 直到拿到帧，中间不能插别的 CAP。
    """

    def __init__(self, app, host, port, chan=None):
        self.app = app
        self.host = host
        self.port = int(port)
        self._chan_override = chan
        self.chan = None
        self.lock = threading.RLock()
        self.pause = threading.Event()          # UDS 独占时置位，抓帧线程让路
        self.ui_pause = threading.Event()       # 界面上的"暂停抓帧"
        self.alive = False
        self.wait_s = 0.30                      # 单个 ID 最多等这么久
        self.rx_frames = 0
        self.rounds = 0
        self.id_mismatch = 0
        self.counts = {cid: 0 for cid in CAN_ROTATE}
        self.counts[CAN_ID_TIMESYNC] = 0
        self.rate = {}
        self.last_error = ""
        self._spin = 0
        self._a0_until = 0.0
        self._thread = None
        self._last_report = time.monotonic()
        self._last_total = 0
        self._last_counts = {}

    # ---- 生命周期 ----
    def open(self):
        """建链。失败抛异常（设计契约要求构造时就 AUTH，不许静默继续）。"""
        if self._chan_override is not None:
            self.chan = self._chan_override
            self.alive = True
            return
        self.chan = Chan(self.host, self.port)
        self.alive = True

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._loop, daemon=True, name="gw-poll")
        self._thread.start()

    def close(self):
        self.alive = False
        if self._chan_override is None and self.chan is not None:
            try:
                self.chan.close()
            except Exception:
                pass
        self.chan = None

    # ---- 锁与独占 ----
    @contextlib.contextmanager
    def exclusive(self):
        """UDS 这类多步操作独占通道：抓帧线程一次都插不进来。"""
        self.pause.set()
        self.lock.acquire()
        try:
            yield self
        finally:
            self.lock.release()
            self.pause.clear()

    # ---- 抓帧 ----
    def arm_a0(self, seconds=3.0):
        """接下来这段时间优先只抓 0x0A0（对时帧），抓到一个就自动回到轮转。"""
        self._a0_until = time.monotonic() + float(seconds)

    def _read_capq(self):
        """读一次抓帧槽，返回 (ID 或 None, 数据 或 None)。

        优先用 capq_full：它把固件报的 CAN ID 一起带回来，可以和布置的 ID 对一遍。
        gwlink 还没这个接口时退回 capq()，那时只能信"布置的是哪个就是哪个"。
        """
        fn = getattr(self.chan, "capq_full", None)
        if fn is not None:
            got = fn()
            if not got:
                return None, None
            return int(got[0]), bytes(got[1])
        return parse_capq(self.chan.capq())

    def poll_once(self):
        """抓一帧就返回 (ID, 8 字节) 或 None。线程循环和自检都直接用它。"""
        now = time.monotonic()
        a0_mode = now < self._a0_until
        can_id = CAN_ID_TIMESYNC if a0_mode else CAN_ROTATE[self._spin % len(CAN_ROTATE)]
        if not a0_mode:
            self._spin += 1
            self.rounds += 1
        data = None
        hint = None
        with self.lock:
            self.chan.cap(can_id)
            # 一次 poll 持锁的时间必须有上限：对时、读 Q、UDS 都在等这把锁。
            # 0x0A0 是低频帧，靠每轮重新布置 CAP 保持长期布防，单轮只等两个周期。
            deadline = time.monotonic() + (2.0 * self.wait_s if a0_mode else self.wait_s)
            while True:
                hint, data = self._read_capq()
                if data or not self.alive:
                    break
                if time.monotonic() >= deadline:
                    data = None
                    break
                time.sleep(0.012)
        if not data:
            return None
        if hint is not None and int(hint) != int(can_id):
            # 布置的是 A 抓到的是 B：固件在 CAP 和接收中断之间有过竞态，
            # 这种帧宁可丢掉也不能画进曲线，否则界面显示的是别的设备的数据。
            self.id_mismatch += 1
            self.app.post("warn", "抓到的帧 ID 0x%03X 与布置的 0x%03X 不符，已丢弃（累计 %d 次）"
                                  % (hint, can_id, self.id_mismatch))
            return None
        can_id = int(hint) if hint is not None else int(can_id)
        if a0_mode and can_id == CAN_ID_TIMESYNC:
            self._a0_until = 0.0
        self.counts[can_id] = self.counts.get(can_id, 0) + 1
        self.rx_frames += 1
        self.app.post("a0" if can_id == CAN_ID_TIMESYNC else "frame",
                      can_id, data, time.time())
        return can_id, data

    def _loop(self):
        err_streak = 0
        while self.alive:
            try:
                if self.pause.is_set() or self.ui_pause.is_set():
                    time.sleep(0.05)
                    continue
                self.poll_once()
                err_streak = 0
                now = time.monotonic()
                if now - self._last_report >= 1.0:
                    self._report_rate(now)
            except Exception as exc:
                # 单次抓帧出错先忍，连续三次才认输：W5500 偶尔会回一行不认识的包，
                # 一次就断开会让整个抓帧页莫名其妙停掉。
                err_streak += 1
                self.last_error = repr(exc)
                self.app.post("warn", "抓帧出错第 %d 次：%r" % (err_streak, exc))
                if err_streak >= 3:
                    self.alive = False
                    self.app.post("gw_error", self.last_error)
                    return
                time.sleep(0.2)
        self.app.post("gw_closed")

    def _report_rate(self, now):
        """每秒报一次各 ID 的实测抓帧速率。

        必须用两次上报之间的计数增量，不能拿累计值除以 1 秒：
        后者会随时间一直变大，把 2 Hz 显示成 20 Hz，正是界面最不该撒的谎。
        """
        dt = now - self._last_report
        self._last_report = now
        total = self.rx_frames
        rate = {}
        if dt > 0:
            for cid in list(self.counts) + [CAN_ID_TIMESYNC]:
                cur = self.counts.get(cid, 0)
                prev = self._last_counts.get(cid, cur)
                if cid != CAN_ID_TIMESYNC:
                    rate[cid] = max(0.0, (cur - prev) / dt)
                self._last_counts[cid] = cur
        self._last_total = total
        self.rate = rate
        self.app.post("gw_status", {"rate": rate, "total": total,
                                    "rounds": self.rounds, "dt": dt})

    # ---- 一问一答的便捷接口（界面线程不要直接调，放子线程） ----
    def read_clock(self):
        with self.lock:
            return norm_gw_time(self.chan.time())

    def set_time(self, unix_s):
        with self.lock:
            return self.chan.set_time(int(unix_s))

    def q(self):
        with self.lock:
            return self.chan.q()

    def devices(self):
        """读设备表，返回 (槽位总数, 已占, [dict])。id 已转成十进制整数。"""
        with self.lock:
            total = self.chan.dev_max()
            used = self.chan.dev_used()
            out = []
            for slot in range(int(total)):
                try:
                    d = self.chan.dev(slot)
                except Exception:
                    continue
                if isinstance(d, dict):
                    for k in ("slot", "id_lo", "id_hi", "frames", "units",
                              "rate_x10", "has_info", "dev_class", "type"):
                        v = d.get(k)
                        if v is None:
                            continue
                        try:
                            d[k] = int(str(v).strip())
                        except Exception:
                            pass
                    out.append(d)
        return int(total), int(used), out

    def uds(self):
        """复用这条连接的 Uds 实例；构造失败抛异常。"""
        if Uds is None:
            raise RuntimeError("gwlink.uds 未就绪：%s" % GW_ERR)
        return Uds(self.chan)


# UDS 服务名与负响应码，只用于把回包翻译成人话
UDS_NAME = {0x10: "诊断会话", 0x11: "ECU 复位", 0x22: "读数据", 0x27: "安全访问",
            0x28: "通信控制", 0x31: "例程控制", 0x34: "请求下载", 0x35: "请求上传",
            0x36: "传输数据", 0x37: "传输退出", 0x3E: "待机握手", 0x85: "DTC 设置"}
NRC_TEXT = {0x10: "通用拒绝", 0x11: "服务不支持", 0x12: "子功能或长度不支持",
            0x13: "长度错", 0x21: "忙，稍后再试", 0x22: "条件不满足",
            0x24: "请求顺序错（比如没求种子就送密钥）", 0x31: "请求超出范围",
            0x33: "安全访问未通过，先解锁", 0x35: "密钥不对",
            0x36: "尝试次数超限", 0x37: "延时未到，等几秒再试",
            0x72: "编程失败（擦或写）", 0x78: "响应挂起，设备还在算",
            0x7E: "当前会话不支持这个子功能", 0x7F: "当前会话不支持这个服务"}


def describe_uds(r):
    """把 UDS 响应的首字节翻译成人话，负响应直接给出 NRC 含义。"""
    if not r:
        return "无响应（超时）"
    if r[0] == 0x7F and len(r) >= 3:
        return "负响应 NRC 0x%02X（%s）" % (r[2], NRC_TEXT.get(r[2], "未知原因"))
    sid = r[0] - 0x40
    return "正响应 0x%02X（%s）" % (sid, UDS_NAME.get(sid, "未知服务"))


def describe_connect_error(exc, host, port):
    """把连网关的异常翻译成能照着做的提示。

    网关的 TCP 5000 一次只接受一条连接（design.md 第 9.1 节）：
    socket 0 被别的上位机占着时，新连接会直接被 RST，
    对端关闭后还会在 FinWait2 停最多约 20 秒，这期间重连一样被拒。
    """
    raw = "%s:%d -> %r" % (host, port, exc)
    low = str(exc).lower()
    if ("10061" in str(exc) or "refused" in low or "拒绝" in str(exc)
            or "reset" in low or "10054" in str(exc)):
        return (raw + "\n\n网关的命令通道一次只接受一条连接。\n"
                       "请先关掉另一个上位机（或断开它的连接），等 20 秒再试。\n"
                       "连接刚关闭时对端停在 FinWait2，这段时间重连也会被拒。")
    if "timed out" in low or "timeout" in low or "超时" in str(exc):
        return raw + "\n\n连接超时：查网关供电、网线，以及 PC 是不是在 192.168.1.x 网段。"
    if "认证" in str(exc) or "auth" in low or "token" in low:
        return raw + ("\n\n网关在线但认证没过：固件里的 AUTH TOKEN 和 gwlink 的 TOKEN 不一致，"
                      "要么固件改过 token，要么用到了旧版 gwlink。")
    return raw


# ---------------------------------------------------------------------------
# 主窗口
# ---------------------------------------------------------------------------
class App(tk.Tk):
    """记录仪上位机。界面只用一条主队列收子线程的消息，主线程不阻塞。"""

    def __init__(self):
        super().__init__()
        self.title("工业记录仪上位机  ·  STM32F103C8T6 记录仪  ·  串口 / 经网关")
        self.geometry("1180x760")
        self.minsize(1100, 720)
        self._set_icon()
        self._set_dpi()

        # ---- 运行时状态 ----
        self.q = queue.Queue()
        self.transport = "serial"
        self.link = None
        self.connected = False
        self.cur_page = "log"
        self.disabled_pages = set()
        self.time_ok_state = "-"
        self.session_fh = None
        self.csv_fh = None
        self._csv_file = None
        self.csv_path = None
        self.curves = {c[0]: [] for c in CHARTS}
        self.dash = {}
        self.dash_cells = {}
        self.latest = {}
        self.gw_clock = {}
        self.gw_rate = {}
        self.frame_paused = False
        self.frame_seq = 0
        self.frame_counts = {}
        self._gw_hz = 0.0
        self._up_busy = False
        self._up_t0 = 0.0

        # 姿态解算（互补滤波：陀螺积分为主，加速度计拉回重力方向）
        self.att_roll = 0.0
        self.att_pitch = 0.0
        self.att_init = False
        self.att_last_tick = None

        self._build_ui()
        self.refresh_ports()
        self.set_transport("serial")
        self.after(60, self._poll)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    # ------------------------------------------------------------------ 杂项 --
    def _set_icon(self):
        for path in (os.path.join(HERE, "recorder.ico"),
                     os.path.join(HERE, "assets", "recorder.ico"),
                     os.path.join(OLD_TOOLS, "recorder.ico")):
            try:
                if os.path.isfile(path):
                    self.iconbitmap(path)
                    return
            except Exception:
                pass

    def _set_dpi(self):
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass

    def post(self, kind, *args):
        """子线程往界面送消息的唯一入口。"""
        self.q.put((kind,) + args)

    def _confirm(self, title, msg):
        return messagebox.askyesno(title, msg, icon="warning", parent=self)

    # ------------------------------------------------------------------ 界面 --
    def _build_ui(self):
        style = ttk.Style(self)
        try:
            style.theme_use("vista")
        except Exception:
            pass

        # 状态条先建：各页在构造时就会往里写
        self.status = ttk.Label(self, text="就绪", relief="sunken", anchor="w")
        self.status.pack(fill="x", side="bottom")

        self._build_top()

        body = ttk.Frame(self)
        body.pack(fill="both", expand=True, padx=8, pady=4)
        self.nav = ttk.Frame(body, width=136)
        self.nav.pack(side="left", fill="y", padx=(0, 8))
        self.nav.pack_propagate(False)
        self.stack = ttk.Frame(body)
        self.stack.pack(side="left", fill="both", expand=True)

        self.pages = {}
        self.nav_btns = {}
        for name, title in (("log", "日志 / 帧"), ("data", "实时数据"), ("cmd", "命令"),
                            ("upgrade", "升级"), ("diag", "诊断"), ("sd", "SD 卡分析")):
            fr = ttk.Frame(self.stack)
            self.pages[name] = fr
            rb = ttk.Radiobutton(self.nav, text=title, value=name, style="Toolbutton",
                                 variable=self.page_var, command=self._select_page, width=13)
            rb.pack(fill="x", pady=1)
            self.nav_btns[name] = rb
        ttk.Separator(self.nav).pack(fill="x", pady=6)
        gw_color = "#1b7f3b" if GW else "#c01c28"
        ttk.Label(self.nav, text="gwlink " + ("已就绪" if GW else "未就绪"),
                  foreground=gw_color, wraplength=120, justify="left").pack(anchor="w", padx=4)
        ttk.Label(self.nav, text="版本 " + VERSION, foreground="#777",
                  wraplength=120, justify="left").pack(anchor="w", padx=4, pady=(2, 0))

        self._build_page_log()
        self._build_page_data()
        self._build_page_cmd()
        self._build_page_upgrade()
        self._build_page_diag()
        self._build_page_sd()
        self._select_page()

    def _build_top(self):
        top = ttk.Frame(self)
        top.pack(fill="x", padx=8, pady=(8, 4))

        ttk.Label(top, text="传输").pack(side="left")
        self.transport_var = tk.StringVar(value="serial")
        ttk.Radiobutton(top, text="串口", value="serial", variable=self.transport_var,
                        command=lambda: self.set_transport("serial")).pack(side="left", padx=(4, 0))
        ttk.Radiobutton(top, text="经网关", value="gateway", variable=self.transport_var,
                        command=lambda: self.set_transport("gateway")).pack(side="left", padx=(2, 10))

        # 串口目标
        self.frm_serial = ttk.Frame(top)
        self.frm_serial.pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(self.frm_serial, textvariable=self.port_var,
                                    width=9, state="readonly")
        self.port_cb.pack(side="left")
        ttk.Button(self.frm_serial, text="刷新", width=5,
                   command=self.refresh_ports).pack(side="left", padx=(3, 8))
        ttk.Label(self.frm_serial, text="波特率").pack(side="left")
        self.baud_var = tk.StringVar(value=str(DEFAULT_BAUD))
        ttk.Combobox(self.frm_serial, textvariable=self.baud_var, width=7, state="readonly",
                     values=("9600", "38400", "57600", "115200", "230400", "460800")
                     ).pack(side="left", padx=(3, 8))

        # 网关目标
        self.frm_gw = ttk.Frame(top)
        self.gw_target = tk.StringVar(value="%s:%d" % (DEFAULT_HOST, DEFAULT_PORT))
        ttk.Label(self.frm_gw, text="目标").pack(side="left")
        ttk.Entry(self.frm_gw, textvariable=self.gw_target, width=22).pack(side="left", padx=3)

        self.btn_conn = ttk.Button(top, text="连接", width=8, command=self.toggle_conn)
        self.btn_conn.pack(side="left", padx=(6, 10))
        self.auto_sync_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="连上就对时", variable=self.auto_sync_var).pack(side="left", padx=(0, 8))

        self.led = tk.Canvas(top, width=16, height=16, highlightthickness=0)
        self.led_id = self.led.create_oval(2, 2, 14, 14, fill="#999")
        self.led.pack(side="left")
        ttk.Label(top, text="时钟:").pack(side="left", padx=(8, 2))
        self.lbl_sync = ttk.Label(top, text="-", foreground="#555")
        self.lbl_sync.pack(side="left", padx=(0, 8))
        self.lbl_io = ttk.Label(top, text="", foreground="#555")
        self.lbl_io.pack(side="right")
        self.page_var = tk.StringVar(value="log")

    def _select_page(self):
        name = self.page_var.get()
        if name in self.disabled_pages:
            self.page_var.set(self.cur_page)
            return
        for key, fr in self.pages.items():
            if key == name:
                fr.pack(fill="both", expand=True)
            else:
                fr.pack_forget()
        self.cur_page = name

    def _page_name(self):
        return self.cur_page

    # ---------------------------------------------------------------- 日志页 --
    def _build_page_log(self):
        page = self.pages["log"]

        # 串口日志（自由文本）
        self.ser_log = ttk.Frame(page)
        bar = ttk.Frame(self.ser_log)
        bar.pack(fill="x")
        self.hide_cat = set()
        for cat, text, on in (("REC", "REC", True), ("STAT", "STAT", True),
                              ("DBG", "调试", False), ("SD", "SD", True)):
            var = tk.BooleanVar(value=on)
            if not on:
                self.hide_cat.add(cat)
            var.trace_add("write", lambda *a, c=cat, v=var: self._cat_toggle(c, v))
            ttk.Checkbutton(bar, text="显示 " + text, variable=var).pack(side="left", padx=4)
        self.ts_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="PC 时间戳", variable=self.ts_var).pack(side="left", padx=4)
        self.autoscroll = tk.BooleanVar(value=True)
        ttk.Button(bar, text="暂停滚动", width=8,
                   command=self.toggle_autoscroll).pack(side="left", padx=4)
        self.session_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="会话存档", variable=self.session_var,
                        command=self.toggle_session).pack(side="left", padx=4)
        ttk.Button(bar, text="清屏", width=6,
                   command=lambda: self.log_txt.delete("1.0", "end")).pack(side="left", padx=4)

        wrap = ttk.Frame(self.ser_log)
        wrap.pack(fill="both", expand=True)
        self.log_txt = tk.Text(wrap, font=DISPLAY_MONO, wrap="none", state="disabled", undo=False)
        ys = ttk.Scrollbar(wrap, orient="vertical", command=self.log_txt.yview)
        xs = ttk.Scrollbar(wrap, orient="horizontal", command=self.log_txt.xview)
        self.log_txt.configure(yscrollcommand=ys.set, xscrollcommand=xs.set)
        self.log_txt.pack(side="left", fill="both", expand=True)
        ys.pack(side="right", fill="y")
        xs.pack(side="bottom", fill="x")
        for tag, color in (("rec", "#8a8a8a"), ("stat", "#1a5fb4"), ("err", "#c01c28"),
                           ("boot", "#b15b00"), ("sd", "#6d4c00"), ("time", "#1b7f3b"),
                           ("uds", "#7c3aed"), ("dbg", "#707070"), ("info", "#444"),
                           ("warn", "#b15b00"), ("txt", "#222")):
            self.log_txt.tag_configure(tag, foreground=color)

        # 经网关的抓帧表（没有自由文本，只能按帧看）
        self.gw_log = ttk.Frame(page)
        gbar = ttk.Frame(self.gw_log)
        gbar.pack(fill="x")
        self.btn_frame_pause = ttk.Button(gbar, text="暂停抓帧", width=9,
                                         command=self.toggle_frame_pause)
        self.btn_frame_pause.pack(side="left", padx=4)
        ttk.Button(gbar, text="清空表", width=7,
                   command=self.clear_frames).pack(side="left", padx=4)
        self.lbl_frames = ttk.Label(gbar, text="抓帧 0", foreground="#555")
        self.lbl_frames.pack(side="left", padx=8)
        self.lbl_hz = ttk.Label(gbar, text="每通道 - Hz", foreground="#555")
        self.lbl_hz.pack(side="left", padx=8)

        cols = ("no", "t", "id", "dlc", "data", "decoded")
        self.frame_tv = ttk.Treeview(self.gw_log, columns=cols, show="headings", height=20)
        for key, title, width in (("no", "序号", 60), ("t", "时刻", 100), ("id", "ID", 60),
                                  ("dlc", "DLC", 45), ("data", "数据", 210),
                                  ("decoded", "解析", 480)):
            self.frame_tv.heading(key, text=title)
            self.frame_tv.column(key, width=width, anchor="w", stretch=(key == "decoded"))
        fys = ttk.Scrollbar(self.gw_log, orient="vertical", command=self.frame_tv.yview)
        self.frame_tv.configure(yscrollcommand=fys.set)
        self.frame_tv.pack(side="left", fill="both", expand=True)
        fys.pack(side="right", fill="y")

    def _cat_toggle(self, cat, var):
        if var.get():
            self.hide_cat.discard(cat)
        else:
            self.hide_cat.add(cat)

    # ------------------------------------------------------------ 实时数据页 --
    def _build_page_data(self):
        page = self.pages["data"]
        self.dash_frame = ttk.Frame(page)
        self.dash_frame.pack(fill="x", pady=(2, 4))

        att = ttk.Frame(page)
        att.pack(fill="x", pady=(2, 0))
        self.att_cv = tk.Canvas(att, width=150, height=86, bg="#fafafa", highlightthickness=0)
        self.att_cv.pack(side="left", padx=(4, 12))
        atttxt = ttk.Frame(att)
        atttxt.pack(side="left")
        self.lbl_roll = ttk.Label(atttxt, text="Roll  --.-", font=("Consolas", 19, "bold"),
                                  foreground="#1a5fb4")
        self.lbl_roll.pack(anchor="w")
        self.lbl_pitch = ttk.Label(atttxt, text="Pitch --.-", font=("Consolas", 19, "bold"),
                                   foreground="#1a5fb4")
        self.lbl_pitch.pack(anchor="w")
        self.lbl_att_note = ttk.Label(att, text="", foreground="#777", wraplength=520,
                                      justify="left")
        self.lbl_att_note.pack(side="left", padx=12)

        csvbar = ttk.Frame(page)
        csvbar.pack(fill="x", pady=2)
        self.csv_var = tk.BooleanVar(value=False)
        self.chk_csv = ttk.Checkbutton(csvbar, text="REC 落 CSV", variable=self.csv_var,
                                       command=self.toggle_csv)
        self.chk_csv.pack(side="left")
        self.lbl_csv = ttk.Label(csvbar, text="(未开始)", foreground="#555")
        self.lbl_csv.pack(side="left", padx=8)
        self.lbl_data_note = ttk.Label(csvbar, text="", foreground="#777")
        self.lbl_data_note.pack(side="left", padx=8)

        self.lbl_invalid_note = ttk.Label(
            page, foreground="#777", wraplength=980, justify="left",
            text="空值判据：温度 -55 到 125 摄氏度、湿度 0 到 100 %RH、气压 300 到 1100 hPa "
                 "之外都算无效；温度 -32768、湿度 65535、气压 0 是传感器的读失败哨兵。\n"
                 "无效值显示为 --，曲线在该点断开、不连线，也不参与最小最大值的统计。"
                 "超声波 0 mm 表示无回波，是正常读数，不按无效处理。")
        self.lbl_invalid_note.pack(fill="x", padx=4)

        self.curve_cv = tk.Canvas(page, bg="#fafafa", height=480, highlightthickness=0)
        self.curve_cv.pack(fill="both", expand=True, pady=4)

    def _rebuild_dash(self):
        for w in self.dash_frame.winfo_children():
            w.destroy()
        self.dash_cells = {}
        spec = DASH_SERIAL if self.transport == "serial" else DASH_GATEWAY
        cols = 7 if self.transport == "serial" else 5
        for i, (key, title) in enumerate(spec):
            fr = ttk.LabelFrame(self.dash_frame, text=title, padding=2)
            fr.grid(row=i // cols, column=i % cols, sticky="nsew", padx=3, pady=3)
            v = ttk.Label(fr, text="-", font=("Consolas", 12, "bold"), width=11)
            v.pack()
            self.dash_cells[key] = v
            self.dash_frame.columnconfigure(i % cols, weight=1)

    # ---------------------------------------------------------------- 命令页 --
    def _build_page_cmd(self):
        page = self.pages["cmd"]
        self.cmd_serial = ttk.Frame(page)
        self.cmd_gw = ttk.Frame(page)

        # 串口命令
        box = ttk.LabelFrame(self.cmd_serial, text="串口命令（文本保持纯 ASCII）", padding=6)
        box.pack(fill="x", padx=4, pady=4)
        for text, cb, tip in (
                ("对时 T", self.cmd_time, "把 PC 的 Unix 秒发给记录仪"),
                ("存金副本 S", lambda: self.send_line("S"), "把当前 App 存成金副本"),
                ("请求升级 U", self.cmd_upgrade, "先备份再复位进 Bootloader"),
                ("强制升级 U!", self.cmd_upgrade_force, "不备份直接进 Bootloader"),
                ("回退 R", self.cmd_rollback, "从金副本搬回去"),
                ("拉黑 B", self.cmd_blacklist, "把当前版本记进黑名单"),
                ("打开回显 P1", lambda: self.send_line("P1"), "让固件回显 REC 行"),
                ("关闭回显 P0", lambda: self.send_line("P0"), "停止回显，省串口带宽")):
            ttk.Button(box, text=text, width=14, command=cb).pack(side="left", padx=3, pady=3)
        custom = ttk.Frame(self.cmd_serial)
        custom.pack(fill="x", padx=4, pady=4)
        ttk.Label(custom, text="自定义一行").pack(side="left")
        self.custom_var = tk.StringVar()
        ttk.Entry(custom, textvariable=self.custom_var, width=40).pack(side="left", padx=6)
        ttk.Button(custom, text="发送", width=8,
                   command=lambda: self.send_line(self.custom_var.get().strip())
                   or self.custom_var.set("")).pack(side="left")

        # 网关时钟与设备
        clock = ttk.LabelFrame(self.cmd_gw, text="时钟（经网关）", padding=6)
        clock.pack(fill="x", padx=4, pady=4)
        self.lbl_clock = ttk.Label(clock, text="还没读过时间", font=("Consolas", 10),
                                   justify="left")
        self.lbl_clock.pack(anchor="w")
        row = ttk.Frame(clock)
        row.pack(fill="x", pady=(6, 0))
        ttk.Button(row, text="刷新时钟", width=10,
                   command=self.cmd_gw_clock).pack(side="left", padx=3)
        ttk.Button(row, text="让网关补发一次对时", width=20,
                   command=self.cmd_gw_resync).pack(side="left", padx=3)
        ttk.Button(row, text="监听 0x0A0", width=12,
                   command=self.cmd_gw_catch_a0).pack(side="left", padx=3)
        self.lbl_a0_note = ttk.Label(
            clock, foreground="#777", wraplength=880, justify="left",
            text="0x0A0 是网关自己往记录仪发的帧，bxCAN 正常模式不收自己发的帧，"
                 "所以用这台网关的 CAP 抓不到它，CAPN 会一直是 0。\n"
                 "对时到底成没成，看上面「记录仪 rec」的变化：发完对时它会跳到网关的新时间。"
                 "监听按钮只在总线上另有主机会发 0x0A0 时才会命中。")
        self.lbl_a0_note.pack(anchor="w", pady=(6, 0))

        dev = ttk.LabelFrame(self.cmd_gw, text="网关设备表（id 已从十进制转 hex）", padding=6)
        dev.pack(fill="x", padx=4, pady=4)
        dcols = ("slot", "name", "state", "ids", "frames", "rate", "caps")
        self.dev_tv = ttk.Treeview(dev, columns=dcols, show="headings", height=4)
        for key, title, width in (("slot", "槽", 40), ("name", "名字", 110),
                                  ("state", "状态", 60), ("ids", "ID 范围", 130),
                                  ("frames", "帧数", 80), ("rate", "速率 Hz", 80),
                                  ("caps", "能力位", 70)):
            self.dev_tv.heading(key, text=title)
            self.dev_tv.column(key, width=width, anchor="w")
        self.dev_tv.pack(fill="x")
        drow = ttk.Frame(dev)
        drow.pack(fill="x", pady=(6, 0))
        ttk.Button(drow, text="刷新设备表", width=10,
                   command=self.cmd_gw_devices).pack(side="left", padx=3)
        ttk.Button(drow, text="读一次 Q", width=9,
                   command=self.cmd_gw_q).pack(side="left", padx=3)
        self.lbl_q = ttk.Label(drow, text="-", foreground="#555")
        self.lbl_q.pack(side="left", padx=8)

        cap = ttk.LabelFrame(self.cmd_gw, text="抓帧（CAP / CAPQ 轮询，非设备推送）", padding=6)
        cap.pack(fill="x", padx=4, pady=4)
        self.lbl_cap = ttk.Label(cap, text="未开始", foreground="#555")
        self.lbl_cap.pack(anchor="w")
        caprow = ttk.Frame(cap)
        caprow.pack(fill="x", pady=(6, 0))
        self.btn_gw_rotate = ttk.Button(caprow, text="停止抓帧", width=10,
                                        command=self.toggle_frame_pause)
        self.btn_gw_rotate.pack(side="left", padx=3)

        manual = ttk.LabelFrame(self.cmd_gw, text="手动发一条网关命令", padding=6)
        manual.pack(fill="x", padx=4, pady=4)
        self.gw_cmd_var = tk.StringVar(value="Q")
        ttk.Entry(manual, textvariable=self.gw_cmd_var, width=40).pack(side="left")
        ttk.Button(manual, text="发送", width=8,
                   command=self.cmd_gw_raw).pack(side="left", padx=6)

    # ---------------------------------------------------------------- 升级页 --
    def _build_page_upgrade(self):
        page = self.pages["upgrade"]
        box = ttk.LabelFrame(page, text="固件镜像", padding=6)
        box.pack(fill="x", padx=4, pady=4)
        self.var_axf = tk.BooleanVar(value=True)
        ttk.Radiobutton(box, text="从 Keil 的 Project.axf 生成 bin（fromelf）",
                        variable=self.var_axf, value=True).pack(anchor="w")
        ttk.Radiobutton(box, text="直接选 .bin 文件", variable=self.var_axf,
                        value=False).pack(anchor="w")
        row = ttk.Frame(box)
        row.pack(fill="x", pady=4)
        self.var_path = tk.StringVar(value=DEFAULT_AXF)
        ttk.Entry(row, textvariable=self.var_path).pack(side="left", fill="x", expand=True)
        ttk.Button(row, text="浏览", width=6, command=self._browse_image).pack(side="left", padx=4)

        info = ttk.LabelFrame(page, text="升级通道", padding=6)
        info.pack(fill="x", padx=4, pady=4)
        self.lbl_up_route = ttk.Label(info, text="", justify="left")
        self.lbl_up_route.pack(anchor="w")

        bar = ttk.Frame(page)
        bar.pack(fill="x", padx=4, pady=4)
        self.btn_up_go = ttk.Button(bar, text="开始升级", width=12, command=self.start_upgrade)
        self.btn_up_go.pack(side="left")
        self.pb = ttk.Progressbar(bar, mode="determinate")
        self.pb.pack(side="left", fill="x", expand=True, padx=8)
        self.lbl_pb = ttk.Label(page, text="", anchor="w")
        self.lbl_pb.pack(fill="x", padx=6)

        self.up_txt = tk.Text(page, font=DISPLAY_MONO, height=16, state="disabled")
        self.up_txt.pack(fill="both", expand=True, padx=6, pady=6)
        self.up_txt.tag_configure("err", foreground="#c01c28")
        self.up_txt.tag_configure("ok", foreground="#1b7f3b")
        self.up_txt.tag_configure("boot", foreground="#b15b00")
        self.lbl_up_warn = ttk.Label(page, text="", foreground="#c01c28")
        self.lbl_up_warn.pack(pady=(0, 6))

    # ---------------------------------------------------------------- 诊断页 --
    def _build_page_diag(self):
        page = self.pages["diag"]
        box = ttk.LabelFrame(page, text="单发一条 UDS 请求（经网关到 CAN）", padding=6)
        box.pack(fill="x", padx=4, pady=4)
        row = ttk.Frame(box)
        row.pack(fill="x")
        ttk.Label(row, text="请求").pack(side="left")
        self.diag_var = tk.StringVar(value="3E00")
        ttk.Entry(row, textvariable=self.diag_var, width=44,
                  font=("Consolas", 11)).pack(side="left", padx=6)
        ttk.Button(row, text="发送", width=8,
                   command=self.cmd_uds_send).pack(side="left", padx=3)
        ttk.Button(row, text="进编程会话+解锁", width=16,
                   command=self.cmd_uds_unlock).pack(side="left", padx=3)
        ttk.Label(box, text="长度不限：超过 7 字节由 gwlink 自动拆 ISO-TP 多帧。",
                  foreground="#777").pack(anchor="w", pady=(4, 0))

        quick = ttk.Frame(page)
        quick.pack(fill="x", padx=4, pady=(0, 4))
        ttk.Label(quick, text="快捷").pack(side="left", padx=4)
        for text, req in (("10 01 默认会话", "1001"), ("10 02 编程会话", "1002"),
                          ("3E 00 待机", "3E00"), ("22 F1 A0 读传输统计", "22F1A0"),
                          ("31 01 FF 00 擦暂存", "3101FF00"),
                          ("31 01 02 02 校验暂存", "31010202"),
                          ("11 01 复位", "1101")):
            ttk.Button(quick, text=text, width=19,
                       command=lambda r=req: self.cmd_uds_send(r)).pack(side="left", padx=2)

        self.diag_txt = tk.Text(page, font=DISPLAY_MONO, state="disabled")
        self.diag_txt.pack(fill="both", expand=True, padx=6, pady=6)
        self.diag_txt.tag_configure("err", foreground="#c01c28")
        self.diag_txt.tag_configure("ok", foreground="#1b7f3b")

    # --------------------------------------------------------------- SD 卡页 --
    def _build_page_sd(self):
        page = self.pages["sd"]
        self.sd_tab = None
        hint = ttk.Label(page, text="SD 卡分析页来自旧的 PC 工具目录（杂项文件\\PC工具\\sd_tab.py）。\n"
                                    "没找到就用旧版 recorder_gui.pyw 的 SD 分析页。",
                         foreground="#777", justify="left")
        hint.pack(anchor="w", padx=8, pady=8)
        if not os.path.isdir(OLD_TOOLS):
            return
        try:
            if OLD_TOOLS not in sys.path:
                sys.path.append(OLD_TOOLS)
            import sd_tab
            self.sd_tab = sd_tab.SdTab(page, status_cb=lambda s: self.status.config(text=s))
            self.sd_tab.pack(fill="both", expand=True)
            hint.pack_forget()
        except Exception as exc:
            hint.config(text="SD 分析页没加载起来：%r\n可以改用旧版 recorder_gui.pyw 里的那一页。" % (exc,))

    # ------------------------------------------------------- 传输切换与连接 --
    def set_transport(self, name):
        """切传输：各面板按能力适配，不连接也能切，方便先看界面。"""
        if name not in ("serial", "gateway"):
            return
        if self.connected:
            self.disconnect()
        self.transport = name
        self.transport_var.set(name)
        self._sync_transport_widgets()
        self._rebuild_dash()
        self._refresh_attitude_note()
        self._update_up_route()
        if name in self.disabled_pages:
            self.page_var.set("log")
            self._select_page()

    def _sync_transport_widgets(self):
        if self.transport == "serial":
            self.frm_gw.pack_forget()
            self.frm_serial.pack(side="left")
            self.gw_log.pack_forget()
            self.ser_log.pack(fill="both", expand=True)
            self.cmd_gw.pack_forget()
            self.cmd_serial.pack(fill="both", expand=True)
            self._set_page_enabled("diag", False)
            self.chk_csv.state(["!disabled"])
            self.lbl_data_note.config(text="")
            self.lbl_up_warn.config(text="串口 Boot 升级期间不要断电、不要拔线")
        else:
            self.frm_serial.pack_forget()
            self.frm_gw.pack(side="left")
            self.ser_log.pack_forget()
            self.gw_log.pack(fill="both", expand=True)
            self.cmd_serial.pack_forget()
            self.cmd_gw.pack(fill="both", expand=True)
            self._set_page_enabled("diag", True)
            self.chk_csv.state(["disabled"])
            self.lbl_data_note.config(text="（经网关没有自由文本回显，REC 落 CSV 只在串口模式可用）")
            self.lbl_up_warn.config(text="经网关升级走 CAN UDS，传输期间不要断电")
        if self.link is None:
            self.lbl_io.config(text="")

    def _set_page_enabled(self, name, enabled, tip=""):
        btn = self.nav_btns.get(name)
        if btn is None:
            return
        if enabled:
            self.disabled_pages.discard(name)
            btn.state(["!disabled"])
        else:
            self.disabled_pages.add(name)
            btn.state(["disabled"])

    def _refresh_attitude_note(self):
        if self.transport == "serial":
            self.lbl_att_note.config(
                text="互补滤波：陀螺积分 + 重力方向拉回（圆半径 45 度，红点为当前姿态）。\n"
                     "水平静止约 0 度 / 0 度；立起 90 度对应轴约正负 90 度。")
        else:
            self.lbl_att_note.config(
                text="互补滤波：陀螺积分 + 重力方向拉回（圆半径 45 度）。\n"
                     "经网关时姿态由 0x103 与 0x104 跨帧合并算出，两帧不是同一次采样，"
                     "抖动会比串口大。")

    def _update_up_route(self):
        if self.transport == "serial":
            text = ("当前通道：串口 Boot（Z 探测、E 擦除、D 分块、X 校验，全部走 gwlink.boot）。\n"
                    "开始前会先断开主连接，因为升级要独占 COM 口；结束后保持断开，请手动重连。")
        else:
            text = ("当前通道：CAN UDS（34 请求下载、36 分块、37 退出、31 校验、11 复位，"
                    "全部走 gwlink.uds）。\n"
                    "不需要串口，记录仪可以插在网关另一侧一直跑。")
        if not GW:
            text += "\ngwlink 未就绪，下面这条路现在点不动：%s" % GW_ERR
        self.lbl_up_route.config(text=text)

    def refresh_ports(self):
        ports = []
        try:
            for p in list_ports.comports():
                ports.append(p.device)
                desc = (p.description or "").upper()
                if "CH340" in desc or "USB-SERIAL" in desc or "USB SERIAL" in desc:
                    ports.insert(0, p.device)
        except Exception as exc:
            self.status.config(text="列举串口失败：%r" % (exc,))
        ports = sorted(set(ports), key=lambda s: (not s.startswith("COM"), s))
        self.port_cb["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])
        self.status.config(text="端口：%s" % ("、".join(ports) if ports else "无（检查驱动和线）"))

    def _parse_target(self):
        text = (self.gw_target.get() or "").strip()
        if not text:
            raise ValueError("先填网关地址，形如 192.168.1.100:5000")
        if ":" in text:
            host, port = text.rsplit(":", 1)
        else:
            host, port = text, str(DEFAULT_PORT)
        return host.strip(), int(port)

    def toggle_conn(self):
        if self.connected:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        if self.transport == "serial":
            self._connect_serial()
        else:
            self._connect_gateway()

    def _connect_serial(self):
        port = self.port_var.get()
        if not port:
            messagebox.showwarning("未选端口", "先选一个串口（点刷新看看）")
            return
        link = SerialLink(self, port, int(self.baud_var.get()))
        try:
            link.open()
        except Exception as exc:
            messagebox.showerror("打不开串口",
                                 "%s\n（被占用？Keil 的 UART 窗口或串口助手先关掉）" % exc)
            return
        self.link = link
        self.connected = True
        self.btn_conn.config(text="断开")
        self._set_led("#c01c28", "已连接（时间未校）")
        self.log("== 已连接 %s @ %s ==" % (port, self.baud_var.get()), "time")
        self._echo_on()
        self.after(30000, self._echo_keepalive)
        if self.auto_sync_var.get():
            self.after(300, self.cmd_time)

    def _connect_gateway(self):
        if not GW:
            messagebox.showerror("gwlink 未就绪",
                                 "经网关模式要 import gwlink（design.md 第 4 节的冻结接口）。\n"
                                 "当前导入失败：%s" % GW_ERR)
            return
        try:
            host, port = self._parse_target()
        except Exception as exc:
            messagebox.showwarning("目标不对", str(exc))
            return
        self.btn_conn.config(state="disabled")
        self.status.config(text="正在连 %s:%d …" % (host, port))
        threading.Thread(target=self._work_gw_open, args=(host, port),
                         daemon=True, name="gw-open").start()

    def _work_gw_open(self, host, port):
        link = GatewayLink(self, host, port)
        try:
            link.open()
        except Exception as exc:
            self.post("gw_open_fail", describe_connect_error(exc, host, port))
            return
        self.post("gw_open_ok", link, host, port)

    def disconnect(self):
        link = self.link
        self.link = None
        self.connected = False
        if link is not None:
            try:
                link.close()
            except Exception:
                pass
        self.btn_conn.config(text="连接", state="normal")
        self._set_led("#999", "已断开")
        self.lbl_io.config(text="")
        self.lbl_sync.config(text="-", foreground="#555")
        self.log("== 已断开 ==", "time")

    def _echo_on(self):
        if isinstance(self.link, SerialLink) and self.link.alive:
            self.link.send("P1")

    def _echo_keepalive(self):
        if not isinstance(self.link, SerialLink) or not self.link.alive:
            return
        self._echo_on()
        self.after(30000, self._echo_keepalive)

    # ------------------------------------------------------------------ 日志 --
    def log(self, text, tag="txt"):
        self.log_txt.configure(state="normal")
        if self.ts_var.get() and not text.startswith("=="):
            stamp = datetime.now().strftime("%H:%M:%S ")
        else:
            stamp = ""
        self.log_txt.insert("end", stamp + text + "\n", tag)
        nlines = int(self.log_txt.index("end-1c").split(".")[0])
        if nlines > MAX_LOG_LINES:
            self.log_txt.delete("1.0", "%d.0" % (nlines - MAX_LOG_LINES))
        if self.autoscroll.get():
            self.log_txt.see("end")
        self.log_txt.configure(state="disabled")

    def toggle_autoscroll(self):
        self.autoscroll.set(not self.autoscroll.get())

    def _set_led(self, color, text=""):
        self.led.itemconfigure(self.led_id, fill=color)
        if text:
            self.status.config(text=text)

    def _archive(self, line):
        if not self.session_fh:
            return
        try:
            self.session_fh.write("%s %s\n" % (datetime.now().strftime("%H:%M:%S.%f")[:-3], line))
        except Exception:
            pass

    def handle_line(self, line):
        tag, cat = classify(line)
        if tag is None:
            return
        self._archive(line)
        self.parse_line(line)
        if cat in self.hide_cat:
            return
        self.log(line, tag)

    def _dash_set(self, key, value):
        """写一个仪表盘格子；这一侧没有这个格子时静默跳过。"""
        self.dash[key] = value
        cell = self.dash_cells.get(key)
        if cell is not None:
            try:
                cell.config(text=str(value))
            except Exception:
                pass

    def parse_line(self, line):
        """串口自由文本行的解析：REC、STAT、IDLE、时间、升级横幅。"""
        if line.startswith("REC,"):
            row = parse_rec(line)
            if row:
                self._feed_row(row)
        elif line.startswith(("STAT ", "STAT(")):
            kv = parse_kv(line)
            for k in ("acq", "proc", "drop", "qmax", "sd_err", "sd_last", "i2c_max"):
                if k in kv:
                    self._dash_set(k, kv[k])
        elif line.startswith("IDLE:"):
            m = RE_IDLE.search(line)
            if m:
                self._dash_set("idle_ms", int(m.group(1)))
                self._dash_set("blank", int(m.group(3)))

        if "unix=" in line:
            m = RE_TIME_OK.search(line)
            if m:
                diff = int(m.group(1)) - unix_now()
                self.time_ok_state = fmt_diff(diff)
                ok = abs(diff) <= 2
                self._dash_set("t_sync", self.time_ok_state)
                self.lbl_sync.config(text=("OK " if ok else "差 ") + self.time_ok_state,
                                     foreground="#1b7f3b" if ok else "#c01c28")
                if isinstance(self.link, SerialLink):
                    self._set_led("#1b7f3b" if ok else "#e5a50a",
                                  "对时 %s" % self.time_ok_state)
            else:
                m = RE_RTC_NOW.search(line)
                if m:
                    self._dash_set("rtc", fmt_diff(int(m.group(1)) - unix_now()))

        if line.startswith("=== boot ==="):
            # 固件重启后时间必丢，自动补一发对时（串口模式才有这条）
            if isinstance(self.link, SerialLink) and self.auto_sync_var.get():
                self.after(800, self.cmd_time)

        m = RE_IMG_VER.search(line)
        if m:
            self._dash_set("img", int(m.group(1)))
            self.status.config(text="镜像 version=%s build=%s" % (m.group(1), m.group(2)))
        m = RE_PARAM.search(line)
        if m:
            img_ok, boot_n, seq, flags, mn = m.groups()
            self._dash_set("min", int(mn))
            self.status.config(text="参数区 img=%s boot=%s seq=%s flags=%s 下限 min=%s"
                                   % (img_ok, boot_n, seq, flags, mn))

    # ------------------------------------------------------------ 数据与曲线 --
    def _feed_row(self, row, partial=False):
        """把一行数据喂给曲线、仪表盘、CSV、姿态。

        串口给的是完整 REC 行，走 partial=False；经网关每抓到一帧只有几个字段，
        走 partial=True：只给"这帧真有的字段"加点，不补零，曲线点数才对得上真实抓帧。
        """
        if not partial:
            for k in REC_FIELDS:
                row.setdefault(k, 0)
            if self.csv_fh:
                self.csv_fh.writerow({k: row.get(k, 0) for k in REC_FIELDS})
                self.lbl_csv.config(text="%s  ·  %d 行" % (os.path.basename(self.csv_path),
                                                          row.get("seq", 0)))
            self._dash_set("up_s", "%ds" % (row.get("tick", 0) // 1000))

        for k in list(self.curves):
            if k in row and isinstance(row[k], (int, float)):
                self.curves[k].append(row[k])
                if len(self.curves[k]) > CURVE_POINTS:
                    self.curves[k].pop(0)

        if not partial:
            self._update_attitude(row)
        self._draw_curves()

    def _update_attitude(self, row):
        """互补滤波求 Roll 与 Pitch。

        加速度没有开机归零，只减了三个固定小偏置，重力分量完好；
        开机归零的只有陀螺零偏。roll 取 atan2(ay, az)，pitch 取 atan2(-ax, |(ay,az)|)。
        时间步长用 REC 的 tick 差，落在 20 ms 到 1 s 之外就用默认 100 ms。
        """
        need = ("ax", "ay", "az", "gx", "gy", "gz", "tick")
        if any(k not in row for k in need):
            return
        axg = row["ax"] / 2048.0
        ayg = row["ay"] / 2048.0
        azg = row["az"] / 2048.0
        acc_roll = math.degrees(math.atan2(ayg, azg))
        acc_pitch = math.degrees(math.atan2(-axg, math.sqrt(ayg * ayg + azg * azg)))
        dt = 0.1
        if self.att_last_tick is not None:
            d = (row["tick"] - self.att_last_tick) / 1000.0
            if 0.02 <= d <= 1.0:
                dt = d
        self.att_last_tick = row["tick"]
        if not self.att_init:
            self.att_roll, self.att_pitch, self.att_init = acc_roll, acc_pitch, True
        else:
            a = 0.98
            self.att_roll = a * (self.att_roll + row["gx"] / 16.4 * dt) + (1 - a) * acc_roll
            self.att_pitch = a * (self.att_pitch + row["gy"] / 16.4 * dt) + (1 - a) * acc_pitch
        for k, val in (("roll", self.att_roll), ("pitch", self.att_pitch)):
            if k in self.curves:
                self.curves[k].append(val)
                if len(self.curves[k]) > CURVE_POINTS:
                    self.curves[k].pop(0)
        self._draw_attitude()

    def _update_attitude_merged(self):
        """经网关：0x105 是这一轮的收尾帧，收到它时用最近各帧拼一次姿态。

        注意 0x103 和 0x104 不是同一次采样，拼出来的角度只能当粗略姿态看，
        界面上的说明也写了这一点，不假装它和串口一样准。
        """
        need = ("ax", "ay", "az", "gx", "gy", "gz", "tick")
        if any(k not in self.latest for k in need):
            return
        self._update_attitude({k: self.latest[k] for k in need})

    def _draw_attitude(self):
        cv = self.att_cv
        cv.delete("all")
        cx, cy, R, FULL = 75, 43, 38, 45.0
        cv.create_oval(cx - R, cy - R, cx + R, cy + R, outline="#bbb")
        cv.create_oval(cx - R // 2, cy - R // 2, cx + R // 2, cy + R // 2, outline="#e0e0e0")
        cv.create_line(cx - R, cy, cx + R, cy, fill="#e0e0e0")
        cv.create_line(cx, cy - R, cx, cy + R, fill="#e0e0e0")
        px = cx + max(-FULL, min(FULL, self.att_pitch)) / FULL * R
        py = cy - max(-FULL, min(FULL, self.att_roll)) / FULL * R
        cv.create_oval(px - 5, py - 5, px + 5, py + 5, fill="#c01c28", outline="")
        self.lbl_roll.config(text="Roll  %+07.1f" % self.att_roll)
        self.lbl_pitch.config(text="Pitch %+07.1f" % self.att_pitch)

    def _draw_curves(self):
        """按窗口宽度选两列或三列画全部通道，自动定标。

        宽屏用三列：2048 宽的屏上两列会让每块图占 1000 像素，
        而图里只有一条线，既浪费面积又让 13 块图挤到屏幕外面。
        """
        cv = self.curve_cv
        cv.delete("all")
        w = cv.winfo_width()
        h = cv.winfo_height()
        if w < 100:
            w = 940
        if h < 100:
            h = 480
        cols = 4 if w >= 1900 else (3 if w >= 1050 else 2)
        rows = (len(CHARTS) + cols - 1) // cols
        cw, ch = w / cols, h / rows
        for i, (key, title, fn, fmt) in enumerate(CHARTS):
            x0 = (i % cols) * cw
            y0 = (i // cols) * ch
            cv.create_text(x0 + 8, y0 + 8, anchor="w", text=title, fill="#555")
            series = curve_series(key, self.curves[key], fn)
            good = [v for v in series if v is not None]
            label = chart_value_label(fmt, series)
            if not good:
                # 一个有效点都没有：只写提示，一条线都不画
                if label:
                    cv.create_text(x0 + cw - 8, y0 + 8, anchor="e", text=label,
                                   fill="#c01c28")
                continue
            lo, hi = min(good), max(good)
            if hi - lo < 1e-9:
                hi = lo + 1.0
            span = hi - lo
            lo -= span * 0.15
            hi += span * 0.15
            n = len(series)
            step_x = (cw - 16) / (n - 1) if n > 1 else 0.0
            for segment in split_segments(series):
                if len(segment) == 1:
                    # 孤立的一个有效点画成小圆点：确实测到了，只是两边没有邻居
                    index, value = segment[0]
                    px = x0 + 8 + step_x * index
                    py = y0 + ch - 8 - (ch - 26) * (value - lo) / (hi - lo)
                    cv.create_oval(px - 1.5, py - 1.5, px + 1.5, py + 1.5,
                                   fill="#1a5fb4", outline="")
                    continue
                pts = []
                for index, value in segment:
                    pts.extend((x0 + 8 + step_x * index,
                                y0 + ch - 8 - (ch - 26) * (value - lo) / (hi - lo)))
                cv.create_line(*pts, fill="#1a5fb4", width=1)
            cv.create_text(x0 + cw - 8, y0 + 8, anchor="e", text=label,
                           fill="#c01c28" if series[-1] is None else "#1a5fb4")

    # ---------------------------------------------------------- 网关帧处理 --
    def _append_frame_row(self, can_id, data, ts, fields):
        self.frame_seq += 1
        stamp = datetime.fromtimestamp(ts).strftime("%H:%M:%S.%f")[:-3]
        self.frame_tv.insert("", 0, values=(self.frame_seq, stamp, "0x%03X" % can_id,
                                            len(data), bytes_hex(data),
                                            describe_frame(can_id, fields)))
        kids = self.frame_tv.get_children()
        for item in kids[MAX_FRAME_ROWS:]:
            self.frame_tv.delete(item)

    def clear_frames(self):
        for item in self.frame_tv.get_children():
            self.frame_tv.delete(item)
        self.frame_seq = 0

    def toggle_frame_pause(self):
        self.frame_paused = not self.frame_paused
        if isinstance(self.link, GatewayLink):
            if self.frame_paused:
                self.link.ui_pause.set()
            else:
                self.link.ui_pause.clear()
        text = "继续抓帧" if self.frame_paused else "暂停抓帧"
        self.btn_frame_pause.config(text=text)
        try:
            self.btn_gw_rotate.config(text=text)
        except Exception:
            pass

    def _on_frame(self, can_id, data, ts):
        fields = decode_can_frame(can_id, data)
        self.frame_counts[can_id] = self.frame_counts.get(can_id, 0) + 1
        self._archive("FRAME %03X %s" % (can_id, bytes_hex(data)))
        if not self.frame_paused:
            self._append_frame_row(can_id, data, ts, fields)
        if fields:
            self.latest.update(fields)
            self._feed_row(fields, partial=True)
            if can_id == 0x105:
                self._update_attitude_merged()
            self._refresh_gw_dash()

    def _on_a0(self, can_id, data, ts):
        fields = decode_can_frame(can_id, data)
        self.frame_counts[can_id] = self.frame_counts.get(can_id, 0) + 1
        self._archive("FRAME %03X %s" % (can_id, bytes_hex(data)))
        if not self.frame_paused:
            self._append_frame_row(can_id, data, ts, fields)
        if not fields:
            self.log("0x0A0 帧收到但魔数不是 0xA7：%s（可能是别的设备在下发）"
                     % bytes_hex(data), "warn")
            return
        self.latest.update(fields)
        unix_ts = fields["ts_unix"]
        src = CAN_TS_SRC.get(fields["ts_src"], "未知来源 %d" % fields["ts_src"])
        self.log("0x0A0 对时帧：unix=%d 来源=%s 序号=%d，记录仪应已写入 RTC"
                 % (unix_ts, src, fields["ts_seq"]), "uds")
        self._dash_set("ts", unix_ts)
        self._refresh_gw_dash()

    def _refresh_gw_dash(self):
        if self.transport != "gateway":
            return
        for k in ("seq", "tick", "rtc", "st", "sonar", "temp_chip", "ver"):
            if k in self.latest:
                v = self.latest[k]
                if k == "st":
                    v = "0x%02X" % v
                self._dash_set(k, v)
        self._dash_set("frames", sum(self.frame_counts.values()))
        self._dash_set("hz", "%.1f" % self._gw_hz)

    def _gw_status(self, info):
        rate = info.get("rate") or {}
        self.gw_rate = rate
        rot = [rate.get(cid, 0.0) for cid in CAN_ROTATE]
        hz = min(rot) if rot else 0.0
        self._gw_hz = hz
        self.lbl_frames.config(text="抓帧 %d" % info.get("total", 0))
        self.lbl_hz.config(text="每通道约 %.1f Hz（抓帧轮询上限，不是设备 10 Hz）" % hz)
        self.lbl_cap.config(
            text="抓帧 %d 帧，轮次 %d，ID 不符丢弃 %d 次。各 ID 速率：%s\n"
                 "这是 CAP 加 CAPQ 轮询出来的采样率，不是设备推送；"
                 "曲线点间隔就是真实抓帧间隔。"
                 % (info.get("total", 0), info.get("rounds", 0), self.link.id_mismatch
                    if isinstance(self.link, GatewayLink) else 0,
                    "  ".join("0x%03X %.1f/s" % (cid, rate.get(cid, 0.0))
                              for cid in CAN_ROTATE)))
        self._refresh_gw_dash()

    def _gw_clock(self, info):
        gw = info.get("gw") or {}
        now = info.get("now") or unix_now()
        self.gw_clock = gw
        rec = gw.get("rec")
        gwx = gw.get("unix")
        src = CAN_TS_SRC.get(gw.get("src"), gw.get("src"))
        lines = ["网关 unix   %s   来源 %s，cnt %s，trust %s"
                 % (gwx if gwx is not None else "-", src, gw.get("cnt"), gw.get("trust")),
                 "记录仪 rec  %s   记录仪减网关 %s"
                 % (rec if rec is not None else "网关没上报 rec（固件旧）",
                    fmt_diff(rec - gwx) if (rec is not None and gwx is not None) else "-"),
                 "PC 现在     %d   记录仪减 PC %s"
                 % (now, fmt_diff(rec - now) if rec is not None else "-")]
        self.lbl_clock.config(text="\n".join(lines))
        if rec is None:
            self.lbl_sync.config(text="网关没报 rec", foreground="#c01c28")
            self._set_led("#e5a50a", "已连网关，但读不到记录仪时钟")
            return
        diff = rec - now
        ok = abs(diff) <= 2
        self.lbl_sync.config(text="记录仪 " + fmt_diff(diff),
                             foreground="#1b7f3b" if ok else "#c01c28")
        self._set_led("#1b7f3b" if ok else "#e5a50a",
                      "记录仪与 PC 差 %s" % fmt_diff(diff))
        self._dash_set("rtc", rec)
        if info.get("autosync") and not ok:
            self.after(100, lambda: self._ask_resync(diff))

    def _ask_resync(self, diff):
        if self._confirm("记录仪时钟差 %s" % fmt_diff(diff),
                         "记录仪与 PC 差 %s 秒，超过 2 秒的判据。\n"
                         "要让网关补发一次对时（记录仪会当场改写 RTC）吗？" % fmt_diff(diff)):
            self.cmd_gw_resync(ask=False)

    # ------------------------------------------------------------ 事件循环 --
    def _poll(self):
        for _ in range(400):
            try:
                ev = self.q.get_nowait()
            except queue.Empty:
                break
            try:
                self._on_event(ev)
            except Exception as exc:
                self.log("界面处理消息出错：%r" % (exc,), "err")
        self._update_counters()
        self.after(60, self._poll)

    def _update_counters(self):
        if isinstance(self.link, SerialLink):
            self.lbl_io.config(text="RX %d B  TX %d B" % (self.link.rx, self.link.tx))
        elif isinstance(self.link, GatewayLink):
            self.lbl_io.config(text="抓帧 %d  轮次 %d"
                                    % (self.link.rx_frames, self.link.rounds))
            self.lbl_frames.config(text="抓帧 %d" % self.link.rx_frames)

    def _on_event(self, ev):
        kind = ev[0]
        if kind == "line":
            self.handle_line(ev[1])
        elif kind == "tx":
            self.log(">> " + ev[1], "time")
        elif kind == "frame":
            self._on_frame(ev[1], ev[2], ev[3])
        elif kind == "a0":
            self._on_a0(ev[1], ev[2], ev[3])
        elif kind == "gw_status":
            self._gw_status(ev[1])
        elif kind == "gw_clock":
            self._gw_clock(ev[1])
        elif kind == "gw_dev":
            self._fill_dev_table(ev[1], ev[2], ev[3])
        elif kind == "gw_q":
            self.lbl_q.config(text=ev[1])
        elif kind == "gw_reply":
            self.log("网关 << %s" % (ev[2],), "uds")
        elif kind == "gw_error":
            self.log("网关出错，抓帧已停：%s" % ev[1], "err")
            self.log("若另一个上位机刚连过网关，请先断开它并等约 20 秒："
                     "TCP 5000 一次只接受一条连接，被占时新连接会被直接拒绝。", "warn")
            self.disconnect()
        elif kind == "gw_closed":
            pass
        elif kind == "gw_open_ok":
            self._on_gw_open_ok(ev[1], ev[2], ev[3])
        elif kind == "gw_open_fail":
            self.btn_conn.config(state="normal")
            self._set_led("#c01c28", "连网关失败")
            messagebox.showerror("连不上网关", ev[1])
            self.log("!! 连网关失败：%s" % ev[1], "err")
        elif kind == "warn":
            self.log(str(ev[1]), "warn")
            self.status.config(text=str(ev[1]))
        elif kind == "info":
            self.log(str(ev[1]), "info")
        elif kind == "diag_res":
            self._show_diag(ev[1], ev[2], ev[3], ev[4])
        elif kind == "diag_note":
            self._diag_write(ev[1], "ok" if ev[2] else "err")
        elif kind == "up_line":
            self._up_write(ev[1], ev[2] if len(ev) > 2 else "")
        elif kind == "up_prog":
            self._on_up_prog(ev[1], ev[2], ev[3])
        elif kind == "up_done":
            self._on_up_done(ev[1], ev[2])

    def _on_gw_open_ok(self, link, host, port):
        self.link = link
        self.connected = True
        link.start()
        self.btn_conn.config(text="断开", state="normal")
        self._set_led("#e5a50a", "已连网关 %s:%d" % (host, port))
        self.log("== 已连网关 %s:%d ==" % (host, port), "time")
        self.cmd_gw_clock()
        self.cmd_gw_devices()

    def _fill_dev_table(self, total, used, rows):
        for item in self.dev_tv.get_children():
            self.dev_tv.delete(item)
        for d in rows:
            name = d.get("name") or "-"
            state = d.get("state", "?")
            id_lo = d.get("id_lo")
            id_hi = d.get("id_hi")
            ids = d.get("id_range_str")
            if not ids and isinstance(id_lo, int) and isinstance(id_hi, int):
                ids = "0x%03X ~ 0x%03X" % (id_lo, id_hi)
            rate = d.get("rate_x10")
            rate = "%.1f" % (rate / 10.0) if isinstance(rate, int) else "-"
            caps = d.get("caps")
            caps = "0x%02X" % caps if isinstance(caps, int) else str(caps)
            self.dev_tv.insert("", "end", values=(d.get("slot", "?"), name, state,
                                                  ids or "-", d.get("frames", "-"),
                                                  rate, caps))
        self.status.config(text="设备表：槽位 %d，已占 %d" % (total, used))

    # ---------------------------------------------------------------- 发送 --
    def send_line(self, text):
        if not text:
            return False
        if not isinstance(self.link, SerialLink):
            messagebox.showwarning("未连接", "先连接串口")
            return False
        return self.link.send(text)

    def cmd_time(self):
        if not isinstance(self.link, SerialLink):
            messagebox.showwarning("未连接", "先连接串口")
            return
        self.send_line("T%d" % unix_now())
        self.lbl_sync.config(text="等回执…", foreground="#555")

    def cmd_upgrade(self):
        if self._confirm("请求升级 U",
                         "先把当前版本存成金副本，再软复位进 Bootloader。\n"
                         "备份约 2 到 3 秒；备份失败会自动中止（想无视用 U!）。\n\n确定发 U ？"):
            self.send_line("U")

    def cmd_upgrade_force(self):
        if self._confirm("强制升级 U!",
                         "没有备份也要升，除非 W25Q64 坏了，别用它。\n\n确定发 U! ？"):
            self.send_line("U!")

    def cmd_rollback(self):
        if self._confirm("回退到金副本 R",
                         "软复位进 Bootloader 搬备份，约几秒。\n"
                         "这几秒内绝对不能断电。\n\n确定发 R ？"):
            self.send_line("R")

    def cmd_blacklist(self):
        if self._confirm("作废备份并拉黑当前版本 B",
                         "把当前版本记进黑名单，不再自动备份它。\n"
                         "若备份槽里就是当前版本，会连备份一起擦掉。\n\n确定发 B ？"):
            self.send_line("B")

    # ------------------------------------------------------------ 会话与 CSV --
    def toggle_session(self):
        if self.session_var.get():
            os.makedirs(LOG_DIR, exist_ok=True)
            path = os.path.join(LOG_DIR, "session_%s.log"
                                % datetime.now().strftime("%Y%m%d_%H%M%S"))
            try:
                self.session_fh = open(path, "a", encoding="utf-8")
            except Exception as exc:
                self.session_var.set(False)
                messagebox.showerror("开不了存档", repr(exc))
                return
            self.status.config(text="会话存档：" + path)
        elif self.session_fh:
            self.session_fh.close()
            self.session_fh = None

    def toggle_csv(self):
        if self.transport != "serial":
            self.csv_var.set(False)
            return
        if self.csv_var.get():
            os.makedirs(LOG_DIR, exist_ok=True)
            self.csv_path = os.path.join(LOG_DIR, "rec_%s.csv"
                                         % datetime.now().strftime("%Y%m%d_%H%M%S"))
            try:
                f = open(self.csv_path, "a", encoding="utf-8", newline="")
            except Exception as exc:
                self.csv_var.set(False)
                messagebox.showerror("开不了 CSV", repr(exc))
                return
            self.csv_fh = csv.DictWriter(f, fieldnames=list(REC_FIELDS))
            self.csv_fh.writeheader()
            f.flush()
            self._csv_file = f
            self.lbl_csv.config(text=os.path.basename(self.csv_path) + "  ·  0 行")
        elif self.csv_fh:
            try:
                self._csv_file.close()
            except Exception:
                pass
            self.csv_fh = None

    # ------------------------------------------------------ 网关操作（子线程） --
    def _gw_ready(self):
        if not isinstance(self.link, GatewayLink):
            messagebox.showwarning("未连接", "先连接网关")
            return False
        return True

    def cmd_gw_clock(self):
        if not self._gw_ready():
            return
        link = self.link
        threading.Thread(target=self._work_gw_clock, args=(link, True),
                         daemon=True, name="gw-clock").start()

    def _work_gw_clock(self, link, autosync):
        try:
            gw = link.read_clock()
        except Exception as exc:
            self.post("warn", "读网关时钟失败：%r" % (exc,))
            return
        self.post("gw_clock", {"gw": gw, "now": unix_now(), "autosync": autosync})

    def cmd_gw_resync(self, ask=True):
        if not self._gw_ready():
            return
        link = self.link
        if ask and not self._confirm(
                "让网关补发一次对时",
                "网关会把自己手里可信的 Unix 秒写成 PC 时间，并立刻往记录仪发一帧 0x0A0。\n"
                "记录仪收到后会当场改写自己的 RTC。\n"
                "发完本界面会再读一次 TIME，用记录仪自己的 rec 验证它有没有跟上。\n\n确定发 ？"):
            return
        threading.Thread(target=self._work_gw_resync, args=(link,),
                         daemon=True, name="gw-resync").start()

    def _work_gw_resync(self, link):
        """对时并自我验证：发完等一秒半，再读 rec 看有没有真的跟上。

        为什么不抓 0x0A0 来证明：这帧是网关自己发出去的，
        bxCAN 正常模式不会把自己发的帧再收一遍，所以网关侧 CAP 永远打不中它。
        记录仪的 rec 是它内部 RTC 的读数，跟着跳就说明 0x0A0 被收下并生效了。
        """
        try:
            with link.exclusive():
                before = link.read_clock()
                res = link.set_time(unix_now())
            self.post("info", "对时命令已发：%r" % (res,))
            time.sleep(1.5)
            after = link.read_clock()
            self.post("gw_clock", {"gw": after, "now": unix_now(),
                                   "before": before, "reason": "resync"})
            rb, ra = before.get("rec"), after.get("rec")
            ub, ua = before.get("unix"), after.get("unix")
            if rb is not None and ra is not None:
                d_before = (rb - ub) if ub is not None else None
                d_after = (ra - ua) if ua is not None else None
                self.post("info", "对时回读：记录仪 rec %d -> %d，与网关差 %s -> %s 秒"
                                  % (rb, ra, fmt_diff(d_before), fmt_diff(d_after)))
        except Exception as exc:
            self.post("warn", "对时失败：%r" % (exc,))

    def cmd_gw_devices(self):
        if not self._gw_ready():
            return
        link = self.link
        threading.Thread(target=self._work_gw_devices, args=(link,),
                         daemon=True, name="gw-dev").start()

    def _work_gw_devices(self, link):
        try:
            total, used, rows = link.devices()
        except Exception as exc:
            self.post("warn", "读设备表失败：%r" % (exc,))
            return
        self.post("gw_dev", total, used, rows)

    def cmd_gw_q(self):
        if not self._gw_ready():
            return
        link = self.link
        threading.Thread(target=self._work_gw_q, args=(link,),
                         daemon=True, name="gw-q").start()

    def _work_gw_q(self, link):
        try:
            q = link.q()
        except Exception as exc:
            self.post("warn", "读 Q 失败：%r" % (exc,))
            return
        if isinstance(q, dict):
            text = "  ".join("%s=%s" % (k, q[k]) for k in
                             ("rf", "tx", "ack", "drop", "bad") if k in q)
        else:
            text = str(q)
        self.post("gw_q", text or "-")

    def cmd_gw_raw(self):
        text = (self.gw_cmd_var.get() or "").strip()
        if not text:
            return
        if not self._gw_ready():
            return
        link = self.link
        threading.Thread(target=self._work_gw_raw, args=(link, text),
                         daemon=True, name="gw-raw").start()

    def _work_gw_raw(self, link, text):
        try:
            with link.lock:
                reply = link.chan.cmd(text)
        except Exception as exc:
            self.post("warn", "命令 %r 失败：%r" % (text, exc))
            return
        self.post("gw_reply", text, reply)

    def cmd_gw_catch_a0(self):
        if not self._gw_ready():
            return
        self.link.arm_a0(300.0)
        self.log("开始监听 0x0A0，最长 5 分钟。这帧是网关自己发的，CAN 不会把自己发的帧"
                 "再收一遍，所以只有总线上另有主机发它才会命中；对时是否生效看 rec 变化。",
                 "info")

    # ---------------------------------------------------------- 诊断（子线程） --
    def cmd_uds_send(self, req=None):
        if self.transport != "gateway":
            messagebox.showwarning("诊断页要经网关", "UDS 走 CAN，必须用经网关模式")
            return
        if not self._gw_ready():
            return
        try:
            if req is None:
                data = hex_to_bytes(self.diag_var.get())
            else:
                data = hex_to_bytes(req)
                self.diag_var.set(req)
        except ValueError as exc:
            messagebox.showwarning("请求格式不对", str(exc))
            return
        link = self.link
        threading.Thread(target=self._work_uds, args=(link, data),
                         daemon=True, name="uds-req").start()

    def _work_uds(self, link, req):
        t0 = time.time()
        try:
            with link.exclusive():
                r = link.uds().request(req)
        except Exception as exc:
            self.post("diag_res", req, None, (time.time() - t0) * 1000, "异常：%r" % (exc,))
            return
        self.post("diag_res", req, r, (time.time() - t0) * 1000, "")

    def _show_diag(self, req, resp, dt, note):
        line = "[%s] 请求 %s" % (datetime.now().strftime("%H:%M:%S"), bytes_hex(req))
        self._diag_write(line)
        if note:
            self._diag_write("            " + note, "err")
            return
        tag = "ok" if resp else "err"
        self._diag_write("            响应 %s   %s   %.0f ms"
                         % (bytes_hex(resp), describe_uds(resp), dt), tag)

    def cmd_uds_unlock(self):
        if self.transport != "gateway":
            messagebox.showwarning("诊断页要经网关", "UDS 走 CAN，必须用经网关模式")
            return
        if not self._gw_ready():
            return
        if not self._confirm("进编程会话并解锁",
                             "依次发 10 01、10 02、27 01、27 02。\n"
                             "这是升级前的标准动作，不写 Flash，但会改变会话状态。\n\n确定发 ？"):
            return
        link = self.link
        threading.Thread(target=self._work_unlock, args=(link,),
                         daemon=True, name="uds-unlock").start()

    def _work_unlock(self, link):
        t0 = time.time()
        try:
            with link.exclusive():
                link.uds().unlock()
        except Exception as exc:
            self.post("diag_note", "解锁失败（%.0f ms）：%r；%s"
                                   % ((time.time() - t0) * 1000, exc,
                                      describe_uds(None)), False)
            return
        self.post("diag_note", "解锁成功：10 01 到 10 02 到 27 01 到 27 02，耗时 %.0f ms"
                               % ((time.time() - t0) * 1000), True)

    def _diag_write(self, text, tag=None):
        self.diag_txt.configure(state="normal")
        self.diag_txt.insert("end", text + "\n", tag or ())
        self.diag_txt.see("end")
        self.diag_txt.configure(state="disabled")

    # ---------------------------------------------------------- 升级（子线程） --
    def _browse_image(self):
        if self.var_axf.get():
            p = filedialog.askopenfilename(title="选 Project.axf",
                                           filetypes=[("Keil axf", "*.axf"), ("全部", "*.*")])
        else:
            p = filedialog.askopenfilename(title="选固件 bin",
                                           filetypes=[("bin", "*.bin"), ("全部", "*.*")])
        if p:
            self.var_path.set(p)

    def _up_write(self, text, tag=""):
        self.up_txt.configure(state="normal")
        self.up_txt.insert("end", text + "\n", tag or ())
        self.up_txt.see("end")
        self.up_txt.configure(state="disabled")

    def _prog(self, sent, total):
        """gwlink 的 progress 回调：sent 和 total 都是字节数。"""
        try:
            self.post("up_prog", int(sent), int(total), time.monotonic())
        except Exception:
            pass

    def _prep_image(self, path, use_axf):
        """准备镜像字节：必要时先用 fromelf 转 bin，再校验长度。

        这个函数在升级子线程里跑，所以只能往队列里投日志，不能直接碰控件。
        长度上限是分区约束（App 区 108 KB），不是线协议，所以留在界面这一侧。
        """
        if use_axf:
            if not os.path.isfile(path):
                raise RuntimeError("找不到 axf：%s（先在 Keil 里编译一次）" % path)
            fromelf = next((p for p in FROMELF_CANDIDATES if os.path.isfile(p)), None)
            if not fromelf:
                raise RuntimeError("找不到 fromelf.exe，改用『直接选 bin』那条路")
            bin_path = os.path.join(os.path.dirname(path), "app_upgrade.bin")
            r = subprocess.run([fromelf, "--bin", "-o", bin_path, path],
                               capture_output=True, text=True)
            if r.returncode != 0 or not os.path.isfile(bin_path):
                raise RuntimeError("fromelf 失败：%s %s" % (r.stdout[-300:], r.stderr[-300:]))
            self.post("up_line", "bin 已生成：%s" % bin_path)
            path = bin_path
        with open(path, "rb") as f:
            data = f.read()
        n = len(data)
        crc = gw_crc16(data) if gw_crc16 else None
        self.post("up_line", "镜像：%d 字节%s（App 区上限 %d）"
                             % (n, "" if crc is None else "  CRC16=0x%04X" % crc, APP_SIZE))
        if n == 0 or n > APP_SIZE:
            raise RuntimeError("长度非法（%d 字节），一个字节都不发" % n)
        return data

    def start_upgrade(self):
        if self._up_busy:
            return
        if not self.connected or self.link is None:
            messagebox.showwarning("未连接", "先连上记录仪再升级")
            return
        if not GW:
            messagebox.showerror("gwlink 未就绪",
                                 "升级要走 gwlink.boot 或 gwlink.uds。\n%s" % GW_ERR)
            return
        path = (self.var_path.get() or "").strip()
        use_axf = bool(self.var_axf.get())
        if not path:
            messagebox.showwarning("没选镜像", "先选 axf 或 bin")
            return
        if self.transport == "serial":
            msg = ("串口 Boot 升级会先断开主连接（升级要独占 %s），"
                   "期间不要断电。\n结束后保持断开，请手动重连。\n\n确定开始 ？"
                   % self.port_var.get())
        else:
            msg = ("经网关用 CAN UDS 升级：34 请求下载、36 分块、37 退出、31 校验、11 复位。\n"
                   "记录仪会重启，期间不要断电。\n\n确定开始 ？")
        if not self._confirm("开始升级", msg):
            return
        self._up_busy = True
        self._up_t0 = time.monotonic()
        self.btn_up_go.config(state="disabled")
        self.pb.configure(value=0, maximum=100)
        self.lbl_pb.config(text="准备中…")
        self._up_write("== 开始升级 ==")
        if self.transport == "serial":
            port, baud = self.link.port, self.link.baud
            self.disconnect()
            self._up_write("已断开主连接，升级期间独占 %s" % port)
            threading.Thread(target=self._work_upgrade_serial,
                             args=(path, use_axf, port, baud),
                             daemon=True, name="up-serial").start()
        else:
            link = self.link
            threading.Thread(target=self._work_upgrade_gateway,
                             args=(link, path, use_axf),
                             daemon=True, name="up-gw").start()

    def _work_upgrade_serial(self, path, use_axf, port, baud):
        try:
            data = self._prep_image(path, use_axf)
        except Exception as exc:
            self.post("up_done", False, str(exc))
            return
        # 主连接是刚关掉的，Windows 释放 COM 口有几十毫秒延迟，
        # 不等一下就 auto_upgrade 会拿到"拒绝访问"，看起来像串口坏了。
        time.sleep(0.25)
        fn = gw_auto_upgrade
        if fn is None and SerialBoot is not None:
            fn = getattr(SerialBoot, "auto_upgrade", None)
        try:
            if fn is not None:
                ok, msg = fn(port, data, baud=baud, progress=self._prog)
            elif SerialBoot is not None:
                self.post("up_line", "gwlink.boot 没有 auto_upgrade，退回 SerialBoot.upgrade："
                                     "这条路要求板子已经在 Bootloader", "boot")
                ok, msg = SerialBoot(port, baud).upgrade(data, progress=self._prog)
            else:
                raise RuntimeError("gwlink.boot 不可用")
        except Exception as exc:
            ok, msg = False, repr(exc)
        self.post("up_line", ("PASS：%s" if ok else "FAIL：%s") % msg, "ok" if ok else "err")
        self.post("up_done", bool(ok), msg)

    def _work_upgrade_gateway(self, link, path, use_axf):
        try:
            data = self._prep_image(path, use_axf)
        except Exception as exc:
            self.post("up_done", False, str(exc))
            return
        try:
            uds = link.uds()
        except Exception as exc:
            self.post("up_done", False, "构造 Uds 失败：%r" % (exc,))
            return
        ok = False
        first = ""
        try:
            with link.exclusive():
                ok = bool(uds.install(data, progress=self._prog))
        except Exception as exc:
            first = repr(exc)
        if not ok:
            # 第一次失败的现象必须单独留住，它才是真因；第二次只是补救
            first = first or getattr(uds, "last_error", "") or "install 返回 False"
            self.post("up_line", "第一次 install 失败：%s" % first, "err")
        if not ok and any(k in first for k in ("解锁", "会话", "种子", "密钥")):
            self.post("up_line", "失败出在登录阶段，重试一次 install"
                                 "（它自己会先回默认会话再解锁）", "boot")
            try:
                with link.exclusive():
                    ok = bool(uds.install(data, progress=self._prog))
                if not ok:
                    self.post("up_line", "第二次也失败：%s"
                                         % (getattr(uds, "last_error", "") or "返回 False"), "err")
            except Exception as exc:
                self.post("up_line", "第二次异常：%r" % (exc,), "err")
        if ok:
            self.post("up_line", "PASS：镜像已下发并复位，Boot 会把它装进内部 Flash", "ok")
        else:
            self.post("up_line", "FAIL：没装成功，第一次失败原因见上面几行", "err")
        self.post("up_done", ok, "经网关升级")

    def _on_up_prog(self, sent, total, t_mono):
        total = max(1, total)
        pct = 100.0 * sent / total
        self.pb.configure(value=pct, maximum=100)
        el = max(1e-6, t_mono - self._up_t0) if self._up_t0 else 0.0
        rate = sent / el / 1024.0 if el else 0.0
        self.lbl_pb.config(text="%d/%d B  %.1f%%  %.1fs  %.1f KB/s"
                                % (sent, total, pct, el, rate))

    def _on_up_done(self, ok, msg):
        self._up_busy = False
        self.btn_up_go.config(state="normal")
        if ok:
            self.pb.configure(value=100)
            self.lbl_pb.config(text="升级完成：" + str(msg))
            self.status.config(text="升级完成")
        else:
            self.lbl_pb.config(text="升级失败：" + str(msg))
            self.status.config(text="升级失败")

    def on_close(self):
        try:
            if self.link is not None:
                self.link.close()
        except Exception:
            pass
        for fh in (self.session_fh, self._csv_file):
            try:
                if fh:
                    fh.close()
            except Exception:
                pass
        self.destroy()


# ---------------------------------------------------------------------------
# 自检（不连硬件）
# ---------------------------------------------------------------------------
# 真机抓到的原始帧，作为解码锚点。数值和同一条 REC 回显对得上。
FRAME_FIXTURES = {
    0x101: bytes.fromhex("02082101C78F0100"),   # 温度 20.50，湿度 28.9，气压 102343 Pa
    0x103: bytes.fromhex("E4FE85FB59062308"),   # ax -284，ay -1147，az 1625，vbat 2083
    0x104: bytes.fromhex("01000000FFFF8705"),   # gx 1，gy 0，gz -1，光照 1415
    0x105: bytes.fromhex("F408310029211100"),   # 芯片温度 22.92，距离 49mm，tick 1122601
}


class _FakeChan:
    """自检用的假网关：CAP 某个 ID 后按预排顺序吐帧，并记下每次调用。"""

    def __init__(self, script=None):
        self.script = script or {}
        self.cur = -1
        self.left = []
        self.calls = []

    def cap(self, can_id):
        self.calls.append(("cap", can_id))
        self.cur = can_id
        self.left = list(self.script.get(can_id, []))

    def capq(self):
        self.calls.append(("capq", self.cur))
        return self.left.pop(0) if self.left else None

    def time(self):
        return {"unix": "1795838586", "src": "1", "cnt": "0", "trust": "1",
                "rec": "1795838585"}

    def set_time(self, unix_s):
        self.calls.append(("set_time", unix_s))
        return {"unix": unix_s, "trust": 1}

    def q(self):
        return {"rf": 4866, "tx": 3, "ack": 0, "drop": 0, "bad": 4}

    def cmd(self, text):
        self.calls.append(("cmd", text))
        return "PONG"

    def dev_max(self):
        return 2

    def dev_used(self):
        return 1

    def dev(self, slot):
        if slot != 0:
            return {"slot": slot, "state": "EMP"}
        return {"slot": 0, "name": "RECORDER", "state": "ONL", "type": 1, "dev_class": 1,
                "id_lo": 257, "id_hi": 261, "frames": 3005, "units": 601,
                "rate_x10": 100, "has_info": 1, "caps": 255}

    def close(self):
        pass


class _FakeChanWrongId(_FakeChan):
    """故意报一个错 ID 的假网关，验证"抓到的不等于布置的就丢弃"。"""

    def capq_full(self):
        self.calls.append(("capq_full", self.cur))
        return 0x1A1, FRAME_FIXTURES[0x101]


def selftest():
    """不连硬件跑一遍：解析、解码、换算、曲线、线程外骨架。"""
    print("== 记录仪上位机自检（不连硬件） ==")
    print("python %s" % sys.version.split()[0])
    print("gwlink: %s" % ("已导入" if GW else "未就绪 " + GW_ERR))

    fails = []
    counts = [0]

    def check(name, cond, detail=""):
        counts[0] += 1
        if not cond:
            fails.append("%s  %s" % (name, detail))
        return bool(cond)

    a = App()
    a.withdraw()
    try:
        # ---- 行解析 ----
        rec = ("REC,seq<7>,tick<654>,press<1023500>,rtc<1795838633>,ax<-284>,ay<-1147>,"
               "az<1625>,gx<1>,gy<0>,gz<-1>,temp_ds<2050>,temp_chip<2292>,humi<284>,"
               "light<1415>,vbat<2083>,crc<8790>")
        row = _rec_builtin(rec)
        check("REC 解析", row and row["seq"] == 7 and row["temp_ds"] == 2050
              and row["humi"] == 284, row)
        check("REC 不完整行返回 None", _rec_builtin("REC,seq<1>") is None)
        check("STAT 行不是 REC", _rec_builtin("STAT acq=1") is None)
        kv = _kv_builtin("STAT acq=100 proc=100 drop=0 i2c=5200 i2c_max=6100 sd_err=0")
        check("STAT 解析", kv["acq"] == 100 and kv["i2c_max"] == 6100, kv)
        m = RE_IDLE.search("IDLE: 500/1000 ms hook 480/s blank 1")
        check("IDLE 行", m and m.group(1) == "500" and m.group(3) == "1")
        check("TIME OK 行",
              RE_TIME_OK.search("TIME OK -> 2026-11-28 12:00:00 (unix=1795838586)")
              .group(1) == "1795838586")
        check("RTC now 行",
              RE_RTC_NOW.search("RTC now = 2026-11-28 12:00:00   (unix=1795838580)")
              .group(1) == "1795838580")

        # ---- 分类 ----
        check("分类 REC", _classify_builtin(rec)[1] == "REC")
        check("分类 错误行", _classify_builtin("!!! STACK OVERFLOW")[0] == "err")
        check("分类 升级横幅", _classify_builtin("GOLD: backup saved")[0] == "boot")
        check("分类 SD", _classify_builtin("SD: [4] opened")[0] == "sd")
        check("分类 UDS", _classify_builtin("[UDS] RX 3E 00")[1] == "UDS")

        # ---- 曲线换算契约 ----
        tf = {c[0]: c[2] for c in CHARTS}
        check("通道齐 13 条", len(CHARTS) == 13 and "roll" in tf and "pitch" in tf)
        check("电池 2068 回算 5V", abs(tf["vbat"](2068) - 4.99) < 0.02, tf["vbat"](2068))
        check("气压 1023500 是 1023.5 hPa",
              abs(tf["press"](1023500) - 1023.5) < 0.01, tf["press"](1023500))
        check("加速度 2048 是 1g", tf["ax"](2048) == 1.0)
        check("角速度 164 是 10 度每秒", abs(tf["gx"](164) - 10.0) < 0.01)
        check("光敏反向（白 0 暗 4095）", tf["light"](0) == 100.0 and tf["light"](4095) == 0.0)

        # ---- 无效哨兵：显示 --、曲线留空、不插值（2026-11-30 加） ----
        # 哨兵依据：humi 0xFFFF、temp_ds -32768（DS18B20_INVALID）、press 0（BMP280 读失败）
        check("哨兵 humi 0xFFFF 判无效", not raw_ok("humi", 0xFFFF))
        check("哨兵 temp_ds -32768 判无效", not raw_ok("temp_ds", -32768))
        check("哨兵 press 0 判无效", not raw_ok("press", 0))
        check("合法值不误伤（humi 290 / temp 2056 / press 1023430）",
              raw_ok("humi", 290) and raw_ok("temp_ds", 2056) and raw_ok("press", 1023430))
        check("湿度 290 换算成 29.0（换算只管单位，有效性另判）", tf["humi"](290) == 29.0,
              tf["humi"](290))
        check("温度 2056 换算成 20.56", abs(tf["temp_ds"](2056) - 20.56) < 1e-9,
              tf["temp_ds"](2056))
        for field, low, high in (("temp_ds", -5500, 12500), ("humi", 0, 1000),
                                 ("press", 300000, 1100000)):
            check("%s 下端点 %d 合法" % (field, low), raw_ok(field, low))
            check("%s 上端点 %d 合法" % (field, high), raw_ok(field, high))
            check("%s 越过下端点 %d 无效" % (field, low - 1), not raw_ok(field, low - 1))
            check("%s 越过上端点 %d 无效" % (field, high + 1), not raw_ok(field, high + 1))
        check("0 是合法读数：light 全暗 / sonar 无回波 / ax 静止",
              raw_ok("light", 0) and raw_ok("sonar", 0) and raw_ok("ax", 0))
        series = curve_series("humi", [290, 0xFFFF, 300], tf["humi"])
        check("无效点留空而不是变 0", series == [29.0, None, 30.0], series)
        segs = split_segments(series)
        check("无效点两侧不连成一条线", [len(s) for s in segs] == [1, 1],
              [len(s) for s in segs])
        tail = curve_series("humi", [290, 300, 0xFFFF], tf["humi"])
        check("当前值无效显示 --", chart_value_label("%.1f", tail).startswith("-- "),
              chart_value_label("%.1f", tail))
        check("区间只按有效点算",
              chart_value_label("%.1f", tail) == "--  [29.0 ~ 30.0]",
              chart_value_label("%.1f", tail))
        check("当前值有效时正常显示数值",
              chart_value_label("%.1f", curve_series("humi", [290, 300], tf["humi"]))
              .startswith("30.0 "),
              chart_value_label("%.1f", curve_series("humi", [290, 300], tf["humi"])))
        check("全部无效时提示出来", chart_value_label("%.1f", [None, None]) == "--（全部无效）")
        check("还没数据时不画标签", chart_value_label("%.1f", []) is None)

        # 画布级验证：把通道临时缩到湿度一条，数 Tk 画出来的图元
        keep_charts = list(CHARTS)
        keep_curves = {k: list(v) for k, v in a.curves.items()}
        if "humi" in a.curves:
            try:
                CHARTS[:] = [c for c in CHARTS if c[0] == "humi"]
                a.curves["humi"] = [290] * 12 + [0xFFFF] * 2 + [300] * 4
                a._draw_curves()
                kinds = [a.curve_cv.type(item) for item in a.curve_cv.find_all()]
                check("画布：哨兵把湿度曲线切成 2 段", kinds.count("line") == 2, kinds)
                check("画布：标题加 -- 标签共 2 个文字", kinds.count("text") == 2, kinds)
                a.curves["humi"] = [0xFFFF] * 6
                a._draw_curves()
                kinds = [a.curve_cv.type(item) for item in a.curve_cv.find_all()]
                check("画布：全无效时一条线都不画", kinds.count("line") == 0, kinds)
                a.curves["humi"] = [0xFFFF, 290, 0xFFFF]
                a._draw_curves()
                kinds = [a.curve_cv.type(item) for item in a.curve_cv.find_all()]
                check("画布：孤立有效点画点不连线",
                      kinds.count("oval") == 1 and kinds.count("line") == 0, kinds)
            finally:
                CHARTS[:] = keep_charts
                a.curves.update(keep_curves)
                a._draw_curves()

        # ---- CAN 帧解码（真机原始字节） ----
        f1 = decode_can_frame(0x101, FRAME_FIXTURES[0x101])
        check("0x101 解码", f1 == {"temp_ds": 2050, "humi": 289, "press": 1023430}, f1)
        f3 = decode_can_frame(0x103, FRAME_FIXTURES[0x103])
        check("0x103 解码", f3 == {"ax": -284, "ay": -1147, "az": 1625, "vbat": 2083}, f3)
        f4 = decode_can_frame(0x104, FRAME_FIXTURES[0x104])
        check("0x104 解码", f4 == {"gx": 1, "gy": 0, "gz": -1, "light": 1415}, f4)
        f5 = decode_can_frame(0x105, FRAME_FIXTURES[0x105])
        check("0x105 解码", f5 == {"temp_chip": 2292, "sonar": 49, "tick": 1122601}, f5)
        f2 = decode_can_frame(0x102, bytes.fromhex("DA2B2103") + (1795838633).to_bytes(4, "little"))
        check("0x102 解码", f2 == {"seq": 11226, "st": 0x21, "ver": 3,
                                  "rtc": 1795838633}, f2)
        ts_unix = 1795838586
        a0 = decode_can_frame(CAN_ID_TIMESYNC,
                              bytes([CAN_TS_MAGIC, 5]) + ts_unix.to_bytes(4, "little") + b"\x01\x00")
        check("0x0A0 解码", a0 == {"ts_seq": 5, "ts_unix": ts_unix, "ts_src": 1}, a0)
        check("0x0A0 魔数不对就丢",
              decode_can_frame(CAN_ID_TIMESYNC, b"\x00" + bytes(7)) is None)
        check("0x101 短帧被拒", decode_can_frame(0x101, b"\x02\x08") is None)
        desc = describe_frame(0x101, f1)
        check("0x101 人话", "20.50" in desc and "1023.43" in desc, desc)
        check("未知 ID 空描述", describe_frame(0x7FF, f1) == "")
        check("合法帧的解析列没有 --", "--" not in desc, desc)

        # 无效哨兵在抓帧表里也必须是 --，不能把 0xFFFF 印成 6553.5 %RH
        bad_fields = decode_can_frame(0x101, bytes.fromhex("0080FFFF00000000"))
        bad_desc = describe_frame(0x101, bad_fields)
        check("0x101 三个哨兵都显示 --",
              "温度=--" in bad_desc and "湿度=--" in bad_desc and "气压=--" in bad_desc,
              bad_desc)
        check("哨兵不出现换算后的假数字",
              "6553" not in bad_desc and "-327.68" not in bad_desc, bad_desc)
        check("0x101 哨兵帧解码值照旧", bad_fields == {"temp_ds": -32768, "humi": 65535,
                                                      "press": 0}, bad_fields)
        sonar0 = decode_can_frame(0x105, bytes.fromhex("F408000029211100"))
        check("sonar 0 是无回波不是故障", sonar0["sonar"] == 0
              and "无回波" in describe_frame(0x105, sonar0),
              describe_frame(0x105, sonar0))
        check("其余帧的解析列没被误判成无效",
              all("--" not in describe_frame(cid, fld) for cid, fld in
                  ((0x102, f2), (0x103, f3), (0x104, f4), (0x105, f5))),
              [describe_frame(0x103, f3), describe_frame(0x105, f5)])

        # ---- 十六进制输入与 UDS 应答翻译 ----
        check("hex 带空格", hex_to_bytes("10 02") == b"\x10\x02")
        check("hex 带 0x 和逗号", hex_to_bytes("0x10,0x02") == b"\x10\x02")
        check("hex 连写", hex_to_bytes("1002") == b"\x10\x02")
        for bad, why in (("1", "奇数位"), ("10 0G", "非法字符"), ("", "空输入")):
            try:
                hex_to_bytes(bad)
                check("hex 拒绝 " + why, False)
            except ValueError:
                check("hex 拒绝 " + why, True)
        refused = describe_connect_error(
            ConnectionRefusedError(10061, "由于目标计算机积极拒绝，无法连接。"),
            "192.168.1.100", 5000)
        check("拒绝连接给出单连接提示", "一次只接受一条连接" in refused and "20 秒" in refused,
              refused[:80])
        timed = describe_connect_error(TimeoutError("timed out"),
                                       "192.168.1.100", 5000)
        check("超时给出查线提示", "连接超时" in timed and "192.168.1.100:5000" in timed,
              timed[:80])
        auth = describe_connect_error(RuntimeError("AUTH FAIL"),
                                      "192.168.1.100", 5000)
        check("认证失败给出 token 提示", "认证没过" in auth, auth[:80])
        generic = describe_connect_error(ValueError("怪错误"), "10.0.0.9", 5000)
        check("未知错误保留原文且不误导", "10.0.0.9:5000" in generic
              and "一次只接受一条连接" not in generic, generic[:80])
        unknown_nrc = describe_uds(b"\x7F\x27\x99")
        check("未知 NRC 显示原码", "0x99" in unknown_nrc and "未知原因" in unknown_nrc,
              unknown_nrc)
        check("未知正响应服务", "未知服务" in describe_uds(b"\xD9\x00"),
              describe_uds(b"\xD9\x00"))
        check("正响应翻译", describe_uds(b"\x50\x02") == "正响应 0x10（诊断会话）",
              describe_uds(b"\x50\x02"))
        check("负响应翻译 0x35", "0x35" in describe_uds(b"\x7F\x27\x35"),
              describe_uds(b"\x7F\x27\x35"))
        check("无响应翻译", describe_uds(None) == "无响应（超时）")

        # ---- CAPQ 两种回包形态 ----
        check("CAPQ bytes", parse_capq(FRAME_FIXTURES[0x101]) == (None, FRAME_FIXTURES[0x101]))
        hid, hdata = parse_capq("RX 101 02 08 21 01 C7 8F 01 00")
        check("CAPQ 文本", hid == 0x101 and hdata == FRAME_FIXTURES[0x101], (hid, hdata))
        check("CAPQ 空", parse_capq("CAPQ EMPTY") == (None, None))
        check("CAPQ None", parse_capq(None) == (None, None))

        # ---- 姿态解算锚点（水平 / 绕 X 90 度 / 前倾 45 度） ----
        def make_rec(ax, ay, az, gx=0, gy=0, tick=100):
            return {k: v for k, v in zip(
                REC_FIELDS, (1, tick, 0, 0, ax, ay, az, gx, gy, 0, 0, 0, 0, 0, 0, 0))}

        a.att_init = False
        a.att_last_tick = None
        a._feed_row(make_rec(0, 0, 2048, tick=100))
        check("水平静止 0 度", abs(a.att_roll) < 0.1 and abs(a.att_pitch) < 0.1,
              (a.att_roll, a.att_pitch))
        a.att_init = False
        a._feed_row(make_rec(0, 2048, 0, tick=200))
        check("绕 X 转 90 度", abs(a.att_roll - 90) < 0.5, a.att_roll)
        a.att_init = False
        a._feed_row(make_rec(1448, 0, 1448, tick=100))
        check("前倾 45 度", abs(a.att_pitch + 45.0) < 0.5, a.att_pitch)

        # ---- 串口完整行的全链路（曲线、仪表盘） ----
        a.set_transport("serial")
        a.parse_line(rec)
        check("串口曲线加点", a.curves["temp_ds"][-1] == 2050, a.curves["temp_ds"][-1:])

        # 哨兵行走完整链路：原始值照样进曲线（CSV 口径不变），但绘图序列留空
        a.parse_line("REC,seq<2>,tick<2>,press<0>,rtc<0>,ax<0>,ay<0>,az<2048>,gx<0>,gy<0>,"
                     "gz<0>,temp_ds<-32768>,temp_chip<0>,humi<65535>,light<0>,vbat<0>,crc<0>")
        check("串口哨兵：原始值仍保留给 CSV", a.curves["humi"][-1] == 65535,
              a.curves["humi"][-1:])
        check("串口哨兵：湿度绘图留空",
              curve_series("humi", a.curves["humi"], tf["humi"])[-1] is None)
        check("串口哨兵：温度绘图留空",
              curve_series("temp_ds", a.curves["temp_ds"], tf["temp_ds"])[-1] is None)
        check("串口哨兵：气压绘图留空",
              curve_series("press", a.curves["press"], tf["press"])[-1] is None)
        check("串口哨兵后曲线标签是 --",
              chart_value_label("%.1f", curve_series("humi", a.curves["humi"],
                                                     tf["humi"])).startswith("--"))
        a.parse_line("STAT acq=5 proc=5 drop=0 qmax=1 sd_err=0 sd_last=0 i2c_max=200")
        a.parse_line("IDLE: 500/1000 ms hook 480/s blank 1")
        check("串口仪表盘", a.dash_cells["acq"]["text"] == "5"
              and a.dash_cells["idle_ms"]["text"] == "500")
        check("CSV 只串口可用", "disabled" not in a.chk_csv.state())

        # ---- 经网关：假网关跑一轮抓帧轮转 ----
        script = {0x101: [FRAME_FIXTURES[0x101]], 0x102: [], 0x103: [FRAME_FIXTURES[0x103]],
                  0x104: [FRAME_FIXTURES[0x104]], 0x105: [FRAME_FIXTURES[0x105]],
                  CAN_ID_TIMESYNC: [bytes([CAN_TS_MAGIC, 7])
                                    + ts_unix.to_bytes(4, "little") + b"\x02\x00"]}
        fake = _FakeChan(script)
        link = GatewayLink(a, "127.0.0.1", 5000, chan=fake)
        link.wait_s = 0.001
        link.open()
        got = link.poll_once()
        check("轮转第一帧是 0x101", got is not None and got[0] == 0x101, got)
        got2 = link.poll_once()
        check("轮转第二帧是 0x102（空则跳过）", got2 is None, got2)
        link.poll_once()
        link.poll_once()
        check("抓帧计数", link.rx_frames >= 2 and link.counts[0x101] == 1,
              (link.rx_frames, link.counts))
        gw = link.read_clock()
        check("读时钟转 int", gw == {"unix": 1795838586, "src": 1, "cnt": 0,
                                    "trust": 1, "rec": 1795838585}, gw)
        check("设时间会下发", link.set_time(1795838600)["unix"] == 1795838600)
        total, used, rows = link.devices()
        check("设备表十进制转 int", total == 2 and used == 1
              and rows[0]["id_lo"] == 257 and rows[0]["id_hi"] == 261, rows)
        link._last_report = 100.0
        link.counts[0x101] = 10
        link._last_counts = {0x101: 6, 0x102: 6, 0x103: 6, 0x104: 6, 0x105: 6}
        link._report_rate(101.0)
        check("速率按增量算，不是累计除以一秒", abs(link.rate[0x101] - 4.0) < 1e-6,
              link.rate.get(0x101))
        check("id 渲染成 hex", "0x%03X ~ 0x%03X" % (rows[0]["id_lo"], rows[0]["id_hi"])
              == "0x101 ~ 0x105")
        with link.exclusive():
            check("独占锁可重入", True)
        link.arm_a0(1.0)
        got3 = link.poll_once()
        check("0x0A0 优先抓", got3 is not None and got3[0] == CAN_ID_TIMESYNC, got3)
        link.close()

        # 固件曾经有过 CAP 与接收中断的竞态，会报"新 ID 配旧数据"，所以 ID 要自校验
        bad = _FakeChanWrongId({0x101: [FRAME_FIXTURES[0x101]]})
        lbad = GatewayLink(a, "127.0.0.1", 5000, chan=bad)
        lbad.wait_s = 0.001
        lbad.open()
        res_bad = lbad.poll_once()
        check("ID 不符的帧被丢弃并计数", res_bad is None and lbad.id_mismatch == 1,
              (res_bad, lbad.id_mismatch))
        lbad.close()

        # ---- 经网关：把假帧喂进界面 ----
        a.set_transport("gateway")
        check("切网关后诊断页可用", "diag" not in a.disabled_pages)
        rec_count = len(a.curves["temp_ds"])
        for cid in (0x101, 0x102, 0x103, 0x104, 0x105):
            payload = FRAME_FIXTURES.get(cid)
            if payload is None:
                payload = (bytes.fromhex("DA2B2103")
                           + (1795838633).to_bytes(4, "little"))
            a._on_frame(cid, payload, time.time())
        check("网关帧进曲线", a.curves["ax"][-1] == -284 and a.curves["light"][-1] == 1415,
              (a.curves["ax"][-1:], a.curves["light"][-1:]))
        check("网关姿态跨帧合并", bool(a.curves["roll"]) and bool(a.curves["pitch"]),
              (a.curves["roll"][-1:] if a.curves["roll"] else None))
        check("抓帧表有行", len(a.frame_tv.get_children()) == 5,
              len(a.frame_tv.get_children()))
        check("网关仪表盘 seq", a.dash_cells["seq"]["text"] == "11226",
              a.dash_cells["seq"]["text"])
        a._on_a0(CAN_ID_TIMESYNC, script[CAN_ID_TIMESYNC][0], time.time())
        check("0x0A0 进仪表盘", a.dash_cells["ts"]["text"] == str(ts_unix),
              a.dash_cells["ts"]["text"])
        check("网关模式 CSV 置灰", "disabled" in a.chk_csv.state())
        a.set_transport("serial")
        check("切回串口后诊断页置灰", "diag" in a.disabled_pages)
        check("切回串口 CSV 可用", "disabled" not in a.chk_csv.state())

        # ---- 断线状态机（离线可判，不建链） ----
        class _FakeLink:
            def __init__(self):
                self.closed = False

            def close(self):
                self.closed = True

        fake_link = _FakeLink()
        a.link = fake_link
        a.connected = True
        a.btn_conn.config(text="断开")
        a.disconnect()
        check("断线：link 置空", a.link is None)
        check("断线：connected=False", a.connected is False)
        check("断线：旧 link 被 close", fake_link.closed)
        check("断线：按钮恢复", a.btn_conn.cget("text") == "连接")
        check("断线：LED 变灰",
              str(a.led.itemcget(a.led_id, "fill")).lower() == "#999",
              a.led.itemcget(a.led_id, "fill"))
        check("断线：状态文字", "已断开" in a.status.cget("text"),
              a.status.cget("text"))

        # gw_error 事件：必须走同一条断开路径，并在日志里给出单连接提示
        fake_link = _FakeLink()
        a.link = fake_link
        a.connected = True
        a._on_event(("gw_error", "boom"))
        check("gw_error 断开链路", a.link is None and a.connected is False)
        log_text = a.log_txt.get("1.0", "end")
        check("gw_error 日志含单连接提示", "一次只接受一条连接" in log_text,
              log_text[-120:])

        # ---- 镜像长度闸门（分区约束，超限一个字节都不发） ----
        import tempfile
        big = os.path.join(tempfile.gettempdir(), "recgui_selftest_big.bin")
        with open(big, "wb") as f:
            f.write(b"\x00" * (APP_SIZE + 1))
        try:
            a._prep_image(big, False)
            check("超长镜像被拒", False)
        except RuntimeError:
            check("超长镜像被拒", True)
        finally:
            try:
                os.remove(big)
            except OSError:
                pass
        empty = os.path.join(tempfile.gettempdir(), "recgui_selftest_empty.bin")
        with open(empty, "wb"):
            pass
        try:
            a._prep_image(empty, False)
            check("空镜像被拒", False)
        except RuntimeError:
            check("空镜像被拒", True)
        finally:
            try:
                os.remove(empty)
            except OSError:
                pass
        check("App 区上限", APP_SIZE == 108 * 1024, APP_SIZE)

        # ---- gwlink 现状（软检查：它不在时不该拖垮自检） ----
        if GW:
            if gw_crc16 is not None:
                ok_crc = gw_crc16(b"123456" b"789") == 0x2189
                print("[gwlink] crc 锚点 0x2189: %s" % ("OK" if ok_crc else "不符"))
            print("[gwlink] auto_upgrade: %s"
                  % ("有" if (gw_auto_upgrade or getattr(SerialBoot, "auto_upgrade", None))
                     else "没有（串口升级会退回 SerialBoot.upgrade）"))
        else:
            print("[gwlink] 未就绪，经网关与 Boot 升级这次只验界面骨架")
    finally:
        a.destroy()

    print("检查 %d 项，失败 %d 项" % (counts[0], len(fails)))
    if fails:
        for f in fails:
            print("  FAIL " + f)
        print("SELFTEST FAIL")
        return 1
    print("SELFTEST PASS  (rec/stat/idle/time/classify/curve/canframe/uds/hex/gw)")
    return 0


def main():
    if "--selftest" in sys.argv:
        return selftest()
    App().mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
