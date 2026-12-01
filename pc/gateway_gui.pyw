#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""网关上位机（STM32F407 CAN 网关）

做什么
    左边五个竖向标签页，右边内容区：链路计数、设备表、三个钟、CAN 抓帧、账本与上行。
    顶部固定一行：连接状态 / 目标 IP / 连接与断开。

为什么单独一个软件
    设计契约见同目录 design.md 第 3 节：网关上位机看的是总线、设备、账本、时间；
    记录仪上位机看的是记录仪本身。两个软件不互相 import，协议细节全在 gwlink 里。

怎么跑
    python gateway_gui.pyw                打开窗口，先自动发现网关
    python gateway_gui.pyw --autoconnect  打开并自动连接（给启动脚本用）
    python gateway_gui.pyw --host 1.2.3.4 指定 IP，跳过自动发现
    python gateway_gui.pyw --selftest     不连硬件自检，退出码 0 表示通过

怎么验证
    连上网关后，链路页每秒刷新 Q 行；设备表应看到 RECORDER 与 NODE-2 两行；
    时间页三个钟里网关与 PC 差在 1 秒内；抓帧页输入 101 能看到 10 帧/秒左右。
"""

import importlib
import json
import os
import queue
import re
import socket
import sys
import threading
import time
import traceback
import urllib.request
from datetime import datetime

import tkinter as tk
from tkinter import messagebox, ttk

# ---------------------------------------------------------------- 常量 ----

APP_TITLE = "网关上位机  ·  STM32F407 CAN 网关"
# 不再写死网关 IP：启动时先 UDP 广播发现，发现不到再让用户手动输入。
# 留空表示"还没有目标"，连接前会提示（2026-11-30 task-38）。
DEFAULT_HOST = ""
DISCOVERY_PORT = 5002
IFACE_ALL = "全部网卡"
TCP_PORT = 5000
HTTP_PORT = 80
UPLINK_PORT = 5001
WINDOW_W = 1100
WINDOW_H = 720
CAP_MAX_ROWS = 500

NAV_BG = "#eef2f7"
NAV_ON_BG = "#2f6fd0"

COLOR_TEXT = "#222222"
COLOR_MUTED = "#666666"
COLOR_OK = "#1b7f3b"
COLOR_WARN = "#b15b00"
COLOR_BAD = "#c01c28"
COLOR_IDLE = "#777777"

FONT = ("Microsoft YaHei UI", 10)
FONT_B = ("Microsoft YaHei UI", 10, "bold")
FONT_H = ("Microsoft YaHei UI", 12, "bold")
FONT_S = ("Microsoft YaHei UI", 9)
MONO = ("Consolas", 10)
MONO_B = ("Consolas", 11, "bold")
MONO_BIG = ("Consolas", 16, "bold")

# 左侧标签页。顺序就是界面上的顺序。
PANELS = [
    ("link", "链路"),
    ("dev", "设备表"),
    ("time", "时间"),
    ("can", "CAN 抓帧"),
    ("up", "账本/上行"),
]

# Q 行的全部计数，按固件 net_tcp.c 的回包顺序分组。
Q_GROUPS = [
    ("转发", [
        ("rf", "收帧"),
        ("tx", "发帧"),
        ("ok", "转发成功"),
        ("drop", "转发丢弃"),
        ("bad", "坏命令"),
        ("ack", "ACK 错"),
    ]),
    ("ISO-TP 流控", [
        ("ff", "首帧"),
        ("cf", "连续帧"),
        ("fc", "流控帧"),
        ("to", "流控超时"),
        ("wms", "最近等待 ms"),
        ("wmax", "最大等待 ms"),
        ("cfd", "CF 丢弃"),
    ]),
    ("双通道与路由", [
        ("c2", "CAN2 自检"),
        ("c2rx", "CAN2 收"),
        ("c2tx", "CAN2 发"),
        ("c2rt", "路由命中"),
        ("txd", "发送队列丢弃"),
    ]),
]
Q_KEYS = [key for _name, items in Q_GROUPS for key, _label in items]
Q_BAD_KEYS = ("drop", "bad", "ack", "to", "cfd", "txd")
# 这几个是上电累计的异常计数。界面上要带“本次刷新相对上一次的增量”，
# 否则用户分不清“历史累计”和“现在还在涨”（2026-11-30 用户提问的原始场景）。
Q_DELTA_KEYS = Q_BAD_KEYS

# 能力位图，和固件 gw_dev.h 的 GW_CAP_xxx 一致。
CAP_BITS = [
    (0x01, "温度"),
    (0x02, "湿度"),
    (0x04, "气压"),
    (0x08, "加速度"),
    (0x10, "陀螺"),
    (0x20, "光照"),
    (0x40, "距离"),
    (0x80, "电压"),
]

STATE_CN = {"ONL": "ONL 在线", "LST": "LST 丢失", "EMP": "EMP 空槽"}
DEV_CLASS_CN = {0: "未上报", 1: "记录仪", 2: "节点"}
SRC_CN = {0: "未校准", 1: "PC", 2: "SNTP", 3: "ESP32"}

# web_srv.c 的 /data 字段。
DATA_FIELDS = [
    ("t", "温度 °C"),
    ("h", "湿度 %RH"),
    ("p", "气压 hPa"),
    ("rf", "CAN 帧数"),
    ("er", "I2C 错误"),
    ("mq", "Modbus 请求"),
    ("me", "Modbus 异常"),
    ("vb", "电池电压 mV"),
    ("lx", "光照原始值"),
    ("ax", "加速度 X"),
    ("ay", "加速度 Y"),
    ("az", "加速度 Z"),
    ("gx", "角速度 X"),
    ("gy", "角速度 Y"),
    ("gz", "角速度 Z"),
    ("pr", "参数 reg4~9"),
]

# /data 各字段的合理范围，来源是网关 main.c 设备页的判无效条件（2026-11-30 读源码）：
# temp_x100 合法 -5500~12500（-55~125 摄氏度），humi_x10 合法 0~1000（0~100 %RH），
# press_pa 合法 30000~110000（300~1100 hPa）。超出范围就是记录仪上报的无效哨兵。
DATA_LIMITS = {
    "t": (-55.0, 125.0),
    "h": (0.0, 100.0),
    "p": (300.0, 1100.0),
}


def format_data_value(key, value):
    """把 /data 里的无效哨兵渲染成 --。

    为什么用范围判定而不是只认 6553.5：湿度无效值 0xFFFF 除以 10 是 6553.5，
    但同一批哨兵还有 temp_ds=-32768（温度 -327.68）和 press=0（BMP280 未接）。
    范围取自网关固件设备页的判无效条件，和网关屏上显示保持一致。
    不这么写：哨兵会被当真实数据画出来，2026-11-30 的 h=6553.5 就是这么误导的。
    """
    try:
        number = float(value)
    except (TypeError, ValueError):
        return value
    bounds = DATA_LIMITS.get(key)
    if bounds is None:
        return value
    low, high = bounds
    if number < low or number > high:
        return "--"
    return value


# ---------------------------------------------------------------- 小工具 ----

def to_int(value, default=0):
    """把回包里的值转成 int；拿不准就返回 default，不抛异常。"""
    try:
        if isinstance(value, str):
            text = value.strip()
            if text.lower().startswith("0x"):
                return int(text, 16)
            return int(text, 10)
        return int(value)
    except (TypeError, ValueError):
        return default


def to_caps(value):
    """能力位图是两位十六进制；gwlink 可能给 int，也可能给字符串。"""
    if isinstance(value, str):
        try:
            return int(value.strip(), 16)
        except ValueError:
            return 0
    return to_int(value) & 0xFF


def fmt_unix(unix):
    try:
        return datetime.fromtimestamp(int(unix)).strftime("%Y-%m-%d %H:%M:%S")
    except (ValueError, OSError, OverflowError):
        return "-"


def fmt_diff(now, ref):
    """带符号的秒差。正数表示 now 在 ref 后面。"""
    try:
        return "%+.1f 秒" % (float(now) - float(ref))
    except (TypeError, ValueError):
        return "-"


def fmt_id(value):
    return "0x%03X" % to_int(value)


def fmt_rate(x10):
    return "%.1f/s" % (to_int(x10) / 10.0)


def caps_hex(value):
    return "%02X" % to_caps(value)


def caps_text(value):
    bits = to_caps(value)
    names = [name for bit, name in CAP_BITS if bits & bit]
    return " ".join(names) if names else "-"


def state_text(state):
    key = (state or "").upper()
    return STATE_CN.get(key, key or "-")


def dev_class_text(row):
    cls = to_int(row.get("dev_class"))
    if cls == 0:
        return "0 未上报"
    return "%d %s" % (cls, DEV_CLASS_CN.get(cls, "类别"))


def dev_ids_text(row):
    """ID 段按十六进制显示。

    DEV 回包里的 id_lo/id_hi 是十进制（257 就是 0x101），
    而 LVGL 屏幕上显示的是 ID 101 ~ 105；两边必须一致，否则看起来像两台设备。
    gwlink 若已经提供了格式化好的串，就直接用它的。
    """
    ready = row.get("id_range_str")
    if isinstance(ready, str) and ready.strip():
        return ready.strip()
    lo = to_int(row.get("id_lo"))
    hi = to_int(row.get("id_hi"))
    if lo == 0 and hi == 0:
        return "-"
    return "0x%03X ~ 0x%03X" % (lo, hi)


def parse_can_id(text):
    """抓帧输入框：1~3 位十六进制，允许带 0x 前缀，范围 0x000~0x7FF。"""
    raw = (text or "").strip().upper()
    if raw.startswith("0X"):
        raw = raw[2:]
    if not raw or len(raw) > 3:
        return None
    try:
        value = int(raw, 16)
    except ValueError:
        return None
    return value if 0 <= value <= 0x7FF else None


def load_chan_class():
    """按 design.md 第 4 节的契约取 gwlink 的 Chan。

    为什么放在函数里 import：gwlink 由另一位同事并行写，界面先能跑；
    gwlink 就绪之后用户直接再点一次「连接」就能用，不用重启本程序。
    """
    try:
        importlib.invalidate_caches()
        from gwlink.tcpchan import Chan
    except Exception as exc:
        raise RuntimeError(
            "gwlink 还没就绪：%s\n稍后 gwlink 写好后直接再点「连接」，不用重启本程序。" % (exc,))
    return Chan


def http_get(url, timeout=3.0):
    """最简 HTTP GET；够读网关的网页根和 /data。"""
    req = urllib.request.Request(
        url, headers={"User-Agent": "gw-gui/1.0", "Accept": "*/*", "Connection": "close"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.status, resp.read(65536), resp.headers.get("Content-Type", "")


def html_title(body):
    text = body.decode("utf-8", "replace")
    found = re.search(r"<title>(.*?)</title>", text, re.I | re.S)
    return found.group(1).strip() if found else ""


def html_preview(body, limit=140):
    text = body.decode("utf-8", "replace")
    text = re.sub(r"<(script|style).*?</\1>", " ", text, flags=re.I | re.S)
    text = re.sub(r"<[^>]+>", " ", text)
    text = re.sub(r"\s+", " ", text).strip()
    return text[:limit]


def bytes_preview(data, limit=48):
    """对端首包：可打印字符原样保留，其余用点代替。"""
    raw = bytes(data or b"")[:limit]
    text = "".join(chr(b) if 32 <= b < 127 else "." for b in raw)
    return text


# gwlink 把"对端关闭连接"包成 ChanError，它不继承 OSError；这里按文案认出来，
# 否则网关掉线后界面会一直显示"已连接"，每次刷新只报一条命令错误。
LINK_ERROR_MARKS = ("关闭了连接", "连接出错", "Connection reset", "Broken pipe")


def is_link_error(exc):
    if isinstance(exc, OSError):
        return True
    text = str(exc)
    return any(mark in text for mark in LINK_ERROR_MARKS)


# ------------------------------------------------------------ TCP 工作线程 ----

class TcpWorker(threading.Thread):
    """唯一的 TCP 工作线程。

    为什么必须只有一个：Chan 里是一条 TCP 连接和一份读缓冲，
    两个线程同时 cmd 会把回包读串（一个拿到另一个的命令结果）。
    主线程只往 tasks 里放任务，结果一律走 ui_q。
    """

    def __init__(self, ui_q):
        super().__init__(daemon=True, name="gw-tcp")
        self.ui_q = ui_q
        self.tasks = queue.Queue()
        self.chan = None
        self._running = True

    def submit(self, kind, **kw):
        self.tasks.put((kind, kw))

    def shutdown(self):
        self._running = False
        self.tasks.put(("shutdown", {}))

    def run(self):
        try:
            while self._running:
                try:
                    kind, kw = self.tasks.get(timeout=0.25)
                except queue.Empty:
                    continue
                if kind == "shutdown":
                    break
                try:
                    self._handle(kind, kw)
                except Exception as exc:
                    self.ui_q.put(("worker_error", "工作线程出错：%r" % (exc,)))
        finally:
            self._close_chan()

    # ---- 具体命令 ----

    def _handle(self, kind, kw):
        if kind == "connect":
            self._connect(kw.get("host") or "")
            return
        if kind == "disconnect":
            self._close_chan()
            self.ui_q.put(("conn", {"ok": False, "text": "已断开"}))
            return
        if self.chan is None:
            return
        if kind == "q":
            self._read("q", self.chan.q)
        elif kind == "time":
            self._read("time", self.chan.time)
        elif kind == "devices":
            self._devices()
        elif kind == "settime":
            self._settime(kw.get("unix") or 0)
        elif kind == "cap":
            self._cap(kw.get("can_id"))
        elif kind == "capq":
            self._capq()

    def _connect(self, host):
        self._close_chan()
        if not host:
            self.ui_q.put(("conn_fail", "没有目标 IP：先自动发现，或手动输入网关地址"))
            return
        try:
            chan_cls = load_chan_class()
            self.chan = chan_cls(host)
        except Exception as exc:
            self.chan = None
            self.ui_q.put(("conn_fail", str(exc)))
            return
        self.ui_q.put(("conn", {"ok": True, "host": host}))

    def _call(self, func, *args):
        """执行一次命令。连接级错误当场断开，返回 (ok, 值或异常)。"""
        try:
            return True, func(*args)
        except Exception as exc:
            if is_link_error(exc):
                self._die(exc)
            return False, exc

    def _read(self, kind, func):
        ok, data = self._call(func)
        t_recv = time.time()
        if not ok:
            if not is_link_error(data):
                self.ui_q.put(("cmd_error", (kind, str(data))))
            return
        if kind == "time":
            # 回包到达工作线程的这一刻就记时间。界面出队可能晚几十毫秒，
            # 时差必须以 t_recv 为参照点，不能用界面处理时的 time.time()。
            self.ui_q.put((kind, (data, t_recv)))
        else:
            self.ui_q.put((kind, data))

    def _dev_slots(self):
        return int(self.chan.dev_max()), int(self.chan.dev_used())

    def _devices(self):
        ok, value = self._call(self._dev_slots)
        if not ok:
            if not is_link_error(value):
                # 固件不认 DEV 时没有回包，gwlink 会抛 DevError。
                self.ui_q.put(("dev_unsupported", str(value)))
            return
        slot_max, slot_used = value
        rows = []
        for slot in range(max(0, slot_max)):
            ok, row = self._call(self.chan.dev, slot)
            if not ok:
                if is_link_error(row):
                    return
                text = str(row)
                state = "EMP" if "EMPTY" in text.upper() else "?"
                rows.append({"slot": slot, "state": state, "name": "-", "note": text})
                continue
            rows.append(row)
        self.ui_q.put(("devices", {"max": slot_max, "used": slot_used, "rows": rows}))

    def _settime(self, unix):
        ok, result = self._call(self.chan.set_time, int(unix))
        if not ok:
            if not is_link_error(result):
                self.ui_q.put(("settime_fail", str(result)))
            return
        self.ui_q.put(("settime_ok", (int(unix), result)))

    def _cap(self, can_id):
        ok, result = self._call(self.chan.cap, int(can_id))
        if not ok:
            if not is_link_error(result):
                self.ui_q.put(("cap_error", str(result)))
            return
        self.ui_q.put(("cap_started", int(can_id)))

    def _capq(self):
        ok, data = self._call(self.chan.capq)
        if not ok:
            if not is_link_error(data):
                self.ui_q.put(("cap_error", str(data)))
            return
        if data:
            self.ui_q.put(("cap_frame", data))
        else:
            self.ui_q.put(("cap_none", None))

    def _die(self, exc):
        self._close_chan()
        self.ui_q.put(("conn_lost", str(exc)))

    def _close_chan(self):
        chan, self.chan = self.chan, None
        if chan is None:
            return
        try:
            chan.close()
        except Exception:
            pass


# ---------------------------------------------------------------- 主窗口 ----

class GwApp(tk.Tk):
    def __init__(self, auto_discover=True):
        super().__init__()
        self.title(APP_TITLE)
        self.geometry("%dx%d" % (WINDOW_W, WINDOW_H))
        self.minsize(1000, 640)
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
        try:
            ico = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "gateway.ico")
            if os.path.isfile(ico):
                self.iconbitmap(ico)
        except Exception:
            pass

        self.ui_q = queue.Queue()
        self.worker = TcpWorker(self.ui_q)
        self.worker.start()

        self.connected = False
        self.connecting = False
        self.closing = False
        self.inflight = set()
        self.inflight_at = {}
        self.host = DEFAULT_HOST
        self.cap_id = None
        self.cap_running = False
        self.cap_armed = False
        self.cap_frames = 0
        self.last_time = {}
        self.last_time_recv = None
        self.q_prev = {}
        self.last_devices = []
        self.auto_discover = auto_discover
        self.discovery_running = False
        self.discovery_force = False
        self.autoconnect_pending = False

        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self.shutdown)
        self._update_pc_clock()
        self.after(80, self._poll_ui)
        self.after(500, self._tick_clock)
        self.after(1000, self._tick_poll)
        self.after(200, self._tick_cap)
        if self.auto_discover:
            self.after(400, self.start_discovery)

    # ------------------------------------------------------------ 界面搭建 --

    def _build_ui(self):
        style = ttk.Style(self)
        try:
            style.theme_use("vista")
        except tk.TclError:
            pass
        style.configure("Treeview", rowheight=24, font=FONT)
        style.configure("Treeview.Heading", font=FONT_B)

        self._build_topbar()

        self.status = ttk.Label(self, text="就绪", relief="sunken", anchor="w", padding=(6, 2),
                                foreground=COLOR_TEXT)
        self.status.pack(fill="x", side="bottom")

        body = ttk.Frame(self)
        body.pack(fill="both", expand=True, padx=8, pady=(2, 6))
        self.body = body

        self.nav = tk.Frame(body, width=136, bg=NAV_BG)
        self.nav.pack(side="left", fill="y", padx=(0, 6))
        self.nav.pack_propagate(False)
        tk.Label(self.nav, text="功能", bg=NAV_BG, fg=COLOR_MUTED,
                 font=FONT_S, anchor="w", padx=12).pack(fill="x", pady=(8, 4))

        self.nav_buttons = {}
        for key, title in PANELS:
            button = tk.Button(
                self.nav, text="  " + title, anchor="w", relief="flat", bd=0,
                font=FONT, bg=NAV_BG, fg=COLOR_TEXT,
                activebackground="#dce8f7", activeforeground=COLOR_TEXT,
                padx=10, pady=9, cursor="hand2",
                command=lambda k=key: self.select_panel(k))
            button.pack(fill="x", padx=6, pady=(0, 2))
            self.nav_buttons[key] = button

        self.page_host = ttk.Frame(body)
        self.page_host.pack(side="left", fill="both", expand=True)
        self.page_host.rowconfigure(0, weight=1)
        self.page_host.columnconfigure(0, weight=1)

        builders = {
            "link": self._build_link_page,
            "dev": self._build_dev_page,
            "time": self._build_time_page,
            "can": self._build_cap_page,
            "up": self._build_up_page,
        }
        self.pages = {}
        for key, _title in PANELS:
            page = ttk.Frame(self.page_host)
            page.grid(row=0, column=0, sticky="nsew")
            self.pages[key] = page
            builders[key](page)
        self.select_panel("link")

    def _build_topbar(self):
        top = ttk.Frame(self)
        top.pack(fill="x", padx=10, pady=(8, 4))

        ttk.Label(top, text="连接状态", foreground=COLOR_MUTED).pack(side="left")
        self.led = tk.Canvas(top, width=16, height=16, highlightthickness=0)
        self.led_id = self.led.create_oval(2, 2, 14, 14, fill=COLOR_IDLE, outline="")
        self.led.pack(side="left", padx=(4, 6))
        self.lbl_conn = ttk.Label(top, text="未连接", font=FONT_B, width=20)
        self.lbl_conn.pack(side="left")

        ttk.Label(top, text="目标 IP", foreground=COLOR_MUTED).pack(side="left", padx=(18, 4))
        self.host_var = tk.StringVar(value=DEFAULT_HOST)
        self.host_entry = ttk.Entry(top, textvariable=self.host_var, width=16, font=MONO)
        self.host_entry.pack(side="left")

        self.btn_conn = ttk.Button(top, text="连接", width=10, command=self.toggle_conn)
        self.btn_conn.pack(side="left", padx=8)

        self.btn_discover = ttk.Button(top, text="发现", width=6,
                                       command=lambda: self.start_discovery(force=True))
        self.btn_discover.pack(side="left")

        ttk.Label(top, text="网卡", foreground=COLOR_MUTED).pack(side="left", padx=(10, 4))
        self.iface_var = tk.StringVar(value=IFACE_ALL)
        self.iface_cb = ttk.Combobox(top, textvariable=self.iface_var, width=18,
                                     state="readonly", values=(IFACE_ALL,))
        self.iface_cb.pack(side="left")

        # 发现状态单独一行：顶部那一行已经放不下「已发现：IP（型号 固件）」
        self.discovery_bar = ttk.Frame(self)
        self.discovery_bar.pack(fill="x", padx=10, pady=(0, 2))
        self.lbl_discovery = ttk.Label(
            self.discovery_bar,
            text="正在自动发现网关…" if self.auto_discover else "自动发现已关闭，请手动输入 IP",
            foreground=COLOR_MUTED, font=FONT_S)
        self.lbl_discovery.pack(side="left")
        ttk.Label(self.discovery_bar,
                  text="TCP %d  /  HTTP %d  /  uplink %d" % (TCP_PORT, HTTP_PORT, UPLINK_PORT),
                  foreground=COLOR_MUTED, font=FONT_S).pack(side="right")
        self._refresh_ifaces()

        # 连接失败的详细原因放这条横幅里，不用弹窗：弹窗会卡住界面，
        # 而且 gwlink 没就绪时的报错有两三行，状态栏一行放不下。
        self.conn_banner = ttk.Label(self, text="", foreground=COLOR_BAD,
                                     wraplength=1050, justify="left", font=FONT_S)

    # ---------------------------------------------------------- 链路页 ----

    def _build_link_page(self, page):
        bar = ttk.Frame(page)
        bar.pack(fill="x", padx=10, pady=(10, 4))
        ttk.Label(bar, text="链路", font=FONT_H).pack(side="left")
        ttk.Button(bar, text="重新探测 HTTP / 5001", command=self.probe_all).pack(side="right")

        cards = ttk.Frame(page)
        cards.pack(fill="x", padx=10)
        cards.rowconfigure(0, weight=1)
        specs = [
            ("tcp", "TCP 5000", "网关行协议主连接"),
            ("http", "HTTP 80", "网页根与 /data"),
            ("uplink", "uplink 5001", "补传对端，本期只探测"),
        ]
        self.port_cards = {}
        for col, (key, title, sub) in enumerate(specs):
            box = ttk.LabelFrame(cards, text=title, padding=6)
            box.grid(row=0, column=col, sticky="nsew", padx=(0, 8))
            cards.columnconfigure(col, weight=1)
            label = ttk.Label(box, text="未探测", font=FONT_B, foreground=COLOR_IDLE)
            label.pack(anchor="w")
            ttk.Label(box, text=sub, foreground=COLOR_MUTED, font=FONT_S).pack(anchor="w")
            self.port_cards[key] = label
        self.port_cards["tcp"].config(text="未连接")

        qhost = ttk.Frame(page)
        qhost.pack(fill="x", padx=10, pady=(10, 4))
        self.q_cells = {}
        self.q_deltas = {}
        for col, (group, items) in enumerate(Q_GROUPS):
            frame = ttk.LabelFrame(qhost, text=group, padding=4)
            frame.grid(row=0, column=col, sticky="nsew", padx=(0, 6))
            qhost.columnconfigure(col, weight=1)
            for idx, (key, label) in enumerate(items):
                cell = ttk.Frame(frame)
                cell.grid(row=idx // 3, column=idx % 3, sticky="nsew", padx=3, pady=2)
                frame.columnconfigure(idx % 3, weight=1)
                ttk.Label(cell, text=label, foreground=COLOR_MUTED, font=FONT_S).pack(anchor="w")
                # 累计值和小号增量分两个 Label 并排，避免 "51854 (+300)" 撑破卡片
                value_row = ttk.Frame(cell)
                value_row.pack(anchor="w")
                value = ttk.Label(value_row, text="-", font=MONO_BIG, foreground=COLOR_TEXT)
                value.pack(side="left")
                delta = ttk.Label(value_row, text="", font=FONT_S, foreground=COLOR_WARN)
                delta.pack(side="left", padx=(3, 0))
                self.q_cells[key] = value
                self.q_deltas[key] = delta

        raw_box = ttk.LabelFrame(page, text="Q 原始回包", padding=6)
        raw_box.pack(fill="both", expand=True, padx=10, pady=(4, 10))
        self.q_raw_var = tk.StringVar(value="（还没收到 Q 回包，先连接网关）")
        ttk.Label(raw_box, textvariable=self.q_raw_var, font=MONO,
                  wraplength=940, justify="left").pack(anchor="w")
        self.lbl_q_time = ttk.Label(raw_box, text="", foreground=COLOR_MUTED)
        self.lbl_q_time.pack(anchor="w", pady=(8, 0))
        ttk.Label(raw_box, foreground=COLOR_MUTED, justify="left", wraplength=940,
                  text="每一列的含义见上方三组卡片。drop/bad/ack/to/cfd/txd 变成红色说明有异常计数，"
                       "健康时这些数应当长期为 0；\n"
                       "括号里的 +N 是本次刷新相对上一次的增量，增量为 0 不显示括号，换连接会重新取基线。"
                       "rf 与 tx 是 CAN 收发帧数，c2rx/c2tx 是 CAN2 通道。"
                  ).pack(anchor="w", pady=(6, 0))

    # ---------------------------------------------------------- 设备页 ----

    def _build_dev_page(self, page):
        bar = ttk.Frame(page)
        bar.pack(fill="x", padx=10, pady=(10, 4))
        ttk.Label(bar, text="设备表", font=FONT_H).pack(side="left")
        self.auto_dev_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="每 3 秒自动刷新", variable=self.auto_dev_var).pack(side="left", padx=12)
        ttk.Button(bar, text="立即刷新", command=self.refresh_devices).pack(side="right")
        self.lbl_dev_slots = ttk.Label(bar, text="槽位 -，已占 -", foreground=COLOR_MUTED)
        self.lbl_dev_slots.pack(side="right", padx=10)

        self.dev_banner = ttk.Label(page, text="", foreground=COLOR_WARN, font=FONT_B)
        self.dev_banner.pack(fill="x", padx=10)

        columns = [
            ("slot", "槽", 40),
            ("name", "名字", 96),
            ("state", "状态", 84),
            ("cls", "类别", 90),
            ("ids", "ID 段", 128),
            ("frames", "帧数", 70),
            ("units", "单位数", 70),
            ("rate", "速率", 70),
            ("src", "来源", 168),
            ("caps", "能力位图", 76),
        ]
        wrap = ttk.Frame(page)
        wrap.pack(fill="both", expand=True, padx=10, pady=4)
        wrap.rowconfigure(0, weight=1)
        wrap.columnconfigure(0, weight=1)
        self.dev_tree = ttk.Treeview(wrap, columns=[c[0] for c in columns],
                                     show="headings", height=8)
        for key, title, width in columns:
            anchor = "w" if key in ("name", "src") else "center"
            self.dev_tree.heading(key, text=title)
            self.dev_tree.column(key, width=width, anchor=anchor, stretch=False)
        scroll = ttk.Scrollbar(wrap, orient="vertical", command=self.dev_tree.yview)
        scroll_x = ttk.Scrollbar(wrap, orient="horizontal", command=self.dev_tree.xview)
        self.dev_tree.configure(yscrollcommand=scroll.set, xscrollcommand=scroll_x.set)
        self.dev_tree.grid(row=0, column=0, sticky="nsew")
        scroll.grid(row=0, column=1, sticky="ns")
        scroll_x.grid(row=1, column=0, sticky="ew")
        self.dev_tree.tag_configure("onl", foreground="#124a2c")
        self.dev_tree.tag_configure("lst", foreground=COLOR_WARN)
        self.dev_tree.tag_configure("emp", foreground="#9a9a9a")
        self.dev_tree.tag_configure("bad", foreground=COLOR_BAD)
        self.dev_tree.bind("<<TreeviewSelect>>", self._on_dev_select)

        self.dev_detail = ttk.Label(page, text="", foreground=COLOR_MUTED,
                                    wraplength=1000, justify="left")
        self.dev_detail.pack(fill="x", padx=10, pady=(2, 0))
        ttk.Label(page, justify="left", wraplength=1040, foreground=COLOR_MUTED,
                  text="能力位图：01 温度 · 02 湿度 · 04 气压 · 08 加速度 · 10 陀螺 · 20 光照 · "
                       "40 距离 · 80 电压。\n"
                       "来源为「ID 段兜底（等 DEVINFO）」表示网关还没收到这台设备的 DEVINFO 自描述，"
                       "名字来自网关的硬编码表；记录仪每 60 秒才发一次心跳，最多等一分钟来源就会变。"
                  ).pack(fill="x", padx=10, pady=(4, 10))

    # ---------------------------------------------------------- 时间页 ----

    def _build_time_page(self, page):
        bar = ttk.Frame(page)
        bar.pack(fill="x", padx=10, pady=(10, 4))
        ttk.Label(bar, text="三个钟", font=FONT_H).pack(side="left")
        self.auto_time_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text="每 1 秒刷新", variable=self.auto_time_var).pack(side="left", padx=12)
        self.btn_sync = ttk.Button(bar, text="用 PC 时间对时", command=self.sync_time)
        self.btn_sync.pack(side="right")

        cards = ttk.Frame(page)
        cards.pack(fill="x", padx=10, pady=(6, 4))
        names = [("pc", "PC 本机"), ("gw", "网关"), ("rec", "记录仪 rec")]
        for col, (key, title) in enumerate(names):
            box = ttk.LabelFrame(cards, text=title, padding=8)
            box.grid(row=0, column=col, sticky="nsew", padx=(0, 8))
            cards.columnconfigure(col, weight=1)
            unix = ttk.Label(box, text="unix -", font=MONO_BIG)
            unix.pack(anchor="w")
            local = ttk.Label(box, text="-", font=MONO)
            local.pack(anchor="w", pady=(2, 0))
            sub = ttk.Label(box, text="", foreground=COLOR_MUTED, font=FONT_S,
                            wraplength=300, justify="left")
            sub.pack(anchor="w", pady=(4, 0))
            if key == "pc":
                self.t_pc_unix, self.t_pc_local = unix, local
                sub.config(text="本机时钟，只用来对照")
            elif key == "gw":
                self.t_gw_unix, self.t_gw_local, self.t_gw_sub = unix, local, sub
                sub.config(text="还没有读到 TIME")
            else:
                self.t_rec_unix, self.t_rec_local, self.t_rec_sub = unix, local, sub
                sub.config(text="还没有读到记录仪时间")

        diff = ttk.Frame(page)
        diff.pack(fill="x", padx=10, pady=(8, 4))
        self.t_diff_pc_gw = ttk.Label(diff, text="PC - 网关：—", font=MONO_B)
        self.t_diff_pc_gw.pack(side="left", padx=(0, 36))
        self.t_diff_gw_rec = ttk.Label(diff, text="网关 - 记录仪：—", font=MONO_B)
        self.t_diff_gw_rec.pack(side="left")
        # 数据年龄放在同一行的右侧，每 500 毫秒自己涨，
        # 不依赖 TIME 轮询是否勾选，一眼能看出数字是刚采的还是旧的。
        self.t_age = ttk.Label(diff, text="数据年龄：-", font=MONO_B, foreground=COLOR_MUTED)
        self.t_age.pack(side="right")

        self.t_time_note = ttk.Label(page, text="", foreground=COLOR_WARN,
                                     wraplength=1000, justify="left")
        self.t_time_note.pack(fill="x", padx=10)

        self.t_sync_result = ttk.Label(page, text="", foreground=COLOR_MUTED, wraplength=1000,
                                       justify="left")
        self.t_sync_result.pack(fill="x", padx=10, pady=(2, 6))

        ttk.Label(page, justify="left", wraplength=1040, foreground=COLOR_MUTED,
                  text="差值在 TIME 回包到达的那一刻算，不是界面刷新那一刻；数据年龄超过 3 秒变黄，"
                       "超过 10 秒差值显示横杠。\n"
                       "时间链是单向的：PC 用 TCP 5000 的 TIME 命令给网关对时，网关再往 CAN 发一帧 0x0A0 "
                       "给记录仪。\n"
                       "差值正数表示左边比右边快。对时是危险动作，写完网关会立刻下发一帧给记录仪，所以按钮会先问一次。"
                  ).pack(fill="x", padx=10, pady=(4, 10))

    # ---------------------------------------------------------- 抓帧页 ----

    def _build_cap_page(self, page):
        bar = ttk.Frame(page)
        bar.pack(fill="x", padx=10, pady=(10, 4))
        ttk.Label(bar, text="CAN 抓帧", font=FONT_H).pack(side="left")
        ttk.Label(bar, text="ID（1~3 位 hex）", foreground=COLOR_MUTED).pack(side="left", padx=(18, 4))
        self.cap_var = tk.StringVar(value="101")
        self.cap_entry = ttk.Entry(bar, textvariable=self.cap_var, width=6, font=MONO_B)
        self.cap_entry.pack(side="left")
        self.cap_entry.bind("<Return>", lambda _e: self.start_capture())
        self.btn_cap_start = ttk.Button(bar, text="开始抓帧", command=self.start_capture)
        self.btn_cap_start.pack(side="left", padx=(8, 2))
        self.btn_cap_stop = ttk.Button(bar, text="停止", command=self.stop_capture, state="disabled")
        self.btn_cap_stop.pack(side="left", padx=2)
        self.btn_cap_clear = ttk.Button(bar, text="清空", command=self.clear_capture)
        self.btn_cap_clear.pack(side="left", padx=2)

        info = ttk.Frame(page)
        info.pack(fill="x", padx=10)
        self.lbl_cap_state = ttk.Label(info, text="未开始", foreground=COLOR_MUTED)
        self.lbl_cap_state.pack(side="left")
        self.lbl_cap_count = ttk.Label(info, text="已收 0 帧", foreground=COLOR_MUTED)
        self.lbl_cap_count.pack(side="right")

        wrap = ttk.Frame(page)
        wrap.pack(fill="both", expand=True, padx=10, pady=(4, 4))
        columns = [("seq", "#", 48), ("ts", "PC 时间", 120), ("cid", "CAN ID", 80),
                   ("dlc", "DLC", 48), ("data", "8 字节数据", 380)]
        self.cap_tree = ttk.Treeview(wrap, columns=[c[0] for c in columns],
                                     show="headings", height=14)
        for key, title, width in columns:
            self.cap_tree.heading(key, text=title)
            self.cap_tree.column(key, width=width, anchor="center", stretch=False)
        scroll = ttk.Scrollbar(wrap, orient="vertical", command=self.cap_tree.yview)
        self.cap_tree.configure(yscrollcommand=scroll.set)
        self.cap_tree.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

        ttk.Label(page, justify="left", wraplength=1040, foreground=COLOR_MUTED,
                  text="固件只有一格抓帧缓存，这里每 200 ms 用 CAPQ 读一次，所以总线帧率高于 5 帧/秒时会漏抓，"
                       "连续抓只用于看现场信号，不能当抓包仪用。\n"
                       "CAP 命令会覆盖上一次布置的 ID；停止只是不再轮询，不会改动固件里的缓存。"
                  ).pack(fill="x", padx=10, pady=(2, 10))

    # -------------------------------------------------------- 账本页 ----

    def _build_up_page(self, page):
        bar = ttk.Frame(page)
        bar.pack(fill="x", padx=10, pady=(10, 4))
        ttk.Label(bar, text="账本 / 上行", font=FONT_H).pack(side="left")
        ttk.Button(bar, text="探测 uplink 5001", command=self.probe_uplink).pack(side="right", padx=(6, 0))
        ttk.Button(bar, text="探测 HTTP 80", command=self.probe_http).pack(side="right")

        cols = ttk.Frame(page)
        cols.pack(fill="both", expand=True, padx=10, pady=(2, 6))
        cols.rowconfigure(0, weight=1)
        cols.columnconfigure(0, weight=3)
        cols.columnconfigure(1, weight=2)

        left = ttk.LabelFrame(cols, text="网页与遥测（HTTP %d）" % HTTP_PORT, padding=6)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        self.up_root = ttk.Label(left, text="网页根：未探测", foreground=COLOR_IDLE,
                                 wraplength=560, justify="left")
        self.up_root.pack(fill="x")
        self.up_data_status = ttk.Label(left, text="/data：未探测", foreground=COLOR_IDLE,
                                        wraplength=560, justify="left")
        self.up_data_status.pack(fill="x", pady=(2, 4))
        text_wrap = ttk.Frame(left)
        text_wrap.pack(fill="both", expand=True)
        text_wrap.rowconfigure(0, weight=1)
        text_wrap.columnconfigure(0, weight=1)
        self.up_data_text = tk.Text(text_wrap, height=14, font=MONO, wrap="none",
                                    state="disabled", bg="#fbfbfb", relief="solid", bd=1)
        yscroll = ttk.Scrollbar(text_wrap, orient="vertical", command=self.up_data_text.yview)
        xscroll = ttk.Scrollbar(text_wrap, orient="horizontal", command=self.up_data_text.xview)
        self.up_data_text.configure(yscrollcommand=yscroll.set, xscrollcommand=xscroll.set)
        self.up_data_text.grid(row=0, column=0, sticky="nsew")
        yscroll.grid(row=0, column=1, sticky="ns")
        xscroll.grid(row=1, column=0, sticky="ew")

        right = ttk.LabelFrame(cols, text="上行（uplink %d）" % UPLINK_PORT, padding=8)
        right.grid(row=0, column=1, sticky="nsew")
        self.up_uplink = ttk.Label(right, text="未探测", foreground=COLOR_IDLE,
                                   wraplength=300, justify="left")
        self.up_uplink.pack(fill="x")
        ttk.Label(right, justify="left", wraplength=300, foreground=COLOR_MUTED,
                  text="\n本期只做「能不能连上」的探测：连上后读一小段对端首包，"
                       "证明端口和链路是活的。\n"
                       "完整的 H/U/D/E 补传状态机、SD 账本目录浏览、断点续传都留到下一期；"
                       "网关的 SD 账本目前也没有 HTTP 接口，这一页只显示 /data 遥测。"
                  ).pack(fill="x", pady=(10, 0))

    # ------------------------------------------------------------ 切换页面 --

    def select_panel(self, key):
        for name, button in self.nav_buttons.items():
            if name == key:
                button.config(bg=NAV_ON_BG, fg="#ffffff",
                              activebackground=NAV_ON_BG, activeforeground="#ffffff")
            else:
                button.config(bg=NAV_BG, fg=COLOR_TEXT,
                              activebackground="#dce8f7", activeforeground=COLOR_TEXT)
        self.pages[key].tkraise()
        if key == "dev" and self.connected:
            self._submit("devices")
        if key == "time" and self.connected:
            self._submit("time")

    # ------------------------------------------------------------ 连接控制 --

    def toggle_conn(self):
        if self.connecting:
            return
        if self.connected:
            self._do_disconnect()
        else:
            self._do_connect()

    def _do_connect(self):
        host = self.host_var.get().strip()
        if not host:
            self._set_status("没有目标 IP：等自动发现完成，或在「目标 IP」里手动输入", COLOR_WARN)
            self.lbl_discovery.config(text="未发现网关，请手动输入 IP", foreground=COLOR_WARN)
            return
        self.host = host
        self.connecting = True
        self.btn_conn.config(text="连接中…", state="disabled")
        self.lbl_conn.config(text="连接 %s" % host)
        self._set_led(COLOR_WARN)
        self._set_status("正在连接 %s:%d …" % (host, TCP_PORT), COLOR_WARN)
        self.worker.submit("connect", host=host)

    def _do_disconnect(self):
        self.worker.submit("disconnect")
        self._set_status("正在断开…", COLOR_MUTED)

    def _on_conn(self, data):
        self.connecting = False
        self.btn_conn.config(state="normal")
        if data.get("ok"):
            self.connected = True
            self._reset_comm_state()
            self.host = data.get("host") or self.host
            self.btn_conn.config(text="断开")
            self.lbl_conn.config(text="已连接 %s" % self.host)
            self._set_led(COLOR_OK)
            self._hide_conn_banner()
            self._set_port("tcp", "已连通 · AUTH OK", COLOR_OK)
            self._set_status("已连接 %s:%d，AUTH 通过" % (self.host, TCP_PORT), COLOR_OK)
            self._submit("q")
            self._submit("time")
            self._submit("devices")
            self.probe_all()
        else:
            self.connected = False
            self._reset_comm_state()
            self.btn_conn.config(text="连接")
            self.lbl_conn.config(text="未连接")
            self._set_led(COLOR_IDLE)
            self._hide_conn_banner()
            self._set_port("tcp", "未连接", COLOR_IDLE)
            self._set_status(data.get("text") or "已断开", COLOR_MUTED)

    def _on_conn_fail(self, msg):
        self.connecting = False
        self.connected = False
        self.btn_conn.config(text="连接", state="normal")
        self.lbl_conn.config(text="连接失败")
        self._set_led(COLOR_BAD)
        self._set_status("连接失败：%s" % msg.splitlines()[0], COLOR_BAD)
        self._show_conn_banner(msg)

    def _on_conn_lost(self, msg):
        self.connected = False
        self.connecting = False
        self._reset_comm_state()
        self.inflight.clear()
        self.inflight_at.clear()
        self._stop_capture_state()
        self.btn_conn.config(text="连接", state="normal")
        self.lbl_conn.config(text="连接已断开")
        self._set_led(COLOR_BAD)
        self._hide_conn_banner()
        self._set_port("tcp", "断开：%s" % (msg or "原因未知"), COLOR_BAD)
        self._set_status("连接断开：%s" % msg, COLOR_BAD)

    def _show_conn_banner(self, text):
        self.conn_banner.config(text=text)
        if not self.conn_banner.winfo_manager():
            self.conn_banner.pack(fill="x", padx=10, pady=(0, 2), before=self.body)

    def _hide_conn_banner(self):
        if self.conn_banner.winfo_manager():
            self.conn_banner.pack_forget()

    # ------------------------------------------------------------ 自动发现 --

    def _refresh_ifaces(self):
        """把本机 IPv4 地址填进网卡下拉框；枚举失败就只留「全部网卡」。"""
        ips = []
        try:
            from gwlink.discovery import local_ipv4_addresses
            ips = local_ipv4_addresses()
        except Exception:
            ips = []
        values = [IFACE_ALL] + ips
        self.iface_cb.config(values=values)
        if self.iface_var.get() not in values:
            self.iface_var.set(IFACE_ALL)

    def _iface_source_ip(self):
        choice = self.iface_var.get().strip()
        return "" if choice == IFACE_ALL else choice

    def start_discovery(self, force=False):
        """后台线程发广播找网关；界面不等它。"""
        if self.discovery_running:
            return
        self.discovery_running = True
        self.discovery_force = bool(force)
        self._refresh_ifaces()
        self.lbl_discovery.config(text="正在自动发现网关…", foreground=COLOR_WARN)
        self.btn_discover.config(state="disabled")
        source_ip = self._iface_source_ip()
        threading.Thread(target=self._discovery_thread, args=(source_ip,), daemon=True).start()

    def _discovery_thread(self, source_ip):
        found = []
        error = ""
        try:
            from gwlink.discovery import discover
            found = discover(source_ip=source_ip or None)
        except Exception as exc:
            error = str(exc)
        self.ui_q.put(("discovered", (found, error)))

    def _on_discovered(self, found, error="", interactive=True, force=False):
        """发现结果回主线程：填 IP、列多台、或者只提示手输。"""
        self.discovery_running = False
        self.btn_discover.config(state="normal")
        if not found:
            text = "未发现网关，请手动输入 IP"
            if error:
                text += "（%s）" % error
            self.lbl_discovery.config(text=text, foreground=COLOR_WARN)
            if self.autoconnect_pending:
                self.autoconnect_pending = False
                self._set_status("未发现网关，请手动输入 IP 后点连接", COLOR_WARN)
            return
        if len(found) > 1:
            if not interactive:
                self.lbl_discovery.config(
                    text="发现 %d 台网关，等待选择" % len(found), foreground=COLOR_WARN)
                return
            picked = self._choose_gateway(found)
            if picked is None:
                self.lbl_discovery.config(text="未选择网关，请手动输入 IP", foreground=COLOR_MUTED)
                return
            found = [picked]
        info = found[0]
        if not force and self.host_var.get().strip():
            # 用户已经手输了 IP，自动发现只做提示，不覆盖
            self.lbl_discovery.config(
                text="已发现：%s（%s %s），当前保留手输 IP"
                     % (info["ip"], info.get("model", "?"), info.get("fw", "?")),
                foreground=COLOR_OK)
            return
        self._apply_gateway(info)

    def _apply_gateway(self, info):
        ip = str(info.get("ip") or "")
        if not ip:
            return
        self.host_var.set(ip)
        self.host = ip
        self.lbl_discovery.config(
            text="已发现：%s（%s %s，TCP %s）"
                 % (ip, info.get("model", "?"), info.get("fw", "?"),
                    info.get("port", TCP_PORT)),
            foreground=COLOR_OK)
        self._set_status("已发现网关 %s（%s %s）"
                         % (ip, info.get("model", "?"), info.get("fw", "?")), COLOR_OK)
        if self.autoconnect_pending:
            self.autoconnect_pending = False
            self.after(200, self.toggle_conn)

    def _choose_gateway(self, found):
        """发现多台时弹列表让用户选；取消返回 None。"""
        dialog = tk.Toplevel(self)
        dialog.title("选择网关")
        dialog.transient(self)
        dialog.grab_set()
        ttk.Label(dialog, text="发现多台网关，请选择要连接的一台：").pack(
            anchor="w", padx=12, pady=(10, 6))
        listbox = tk.Listbox(dialog, font=MONO, height=min(8, len(found)), width=56)
        for item in found:
            listbox.insert("end", "%s   %s   %s"
                           % (item.get("ip", "?"), item.get("mac", "?"), item.get("fw", "?")))
        listbox.pack(fill="both", expand=True, padx=12)
        listbox.selection_set(0)
        result = {"value": None}

        def confirm():
            selected = listbox.curselection()
            if selected:
                result["value"] = found[selected[0]]
            dialog.destroy()

        buttons = ttk.Frame(dialog)
        buttons.pack(fill="x", pady=10)
        ttk.Button(buttons, text="确定", command=confirm).pack(side="right", padx=(4, 12))
        ttk.Button(buttons, text="取消", command=dialog.destroy).pack(side="right")
        listbox.bind("<Double-Button-1>", lambda _event: confirm())
        self.wait_window(dialog)
        return result["value"]

    def _autoconnect_or_wait(self):
        """--autoconnect：有 IP 就直接连，没有就等自动发现。"""
        if self.host_var.get().strip():
            self.toggle_conn()
        else:
            self.autoconnect_pending = True
            self._set_status("等待自动发现网关…", COLOR_MUTED)

    def _set_led(self, color):
        self.led.itemconfigure(self.led_id, fill=color)

    def _set_status(self, text, color=COLOR_TEXT):
        self.status.config(text=text, foreground=color)

    def _set_port(self, key, text, color=COLOR_OK):
        label = self.port_cards.get(key)
        if label is not None:
            label.config(text=text, foreground=color)

    # ------------------------------------------------------------ 任务派发 --

    def _submit(self, kind, **kw):
        if kind in self.inflight:
            return False
        if not self.connected:
            return False
        self.inflight.add(kind)
        self.inflight_at[kind] = time.time()
        self.worker.submit(kind, **kw)
        return True

    def _clear_inflight(self, *kinds):
        for kind in kinds:
            self.inflight.discard(kind)
            self.inflight_at.pop(kind, None)

    def _reap_inflight(self):
        now = time.time()
        for kind, when in list(self.inflight_at.items()):
            if now - when > 6.0:
                self._clear_inflight(kind)

    def _poll_ui(self):
        if self.closing:
            return
        for _ in range(120):
            try:
                event, data = self.ui_q.get_nowait()
            except queue.Empty:
                break
            try:
                self._dispatch(event, data)
            except Exception:
                traceback.print_exc()
        self.after(80, self._poll_ui)

    def _dispatch(self, event, data):
        if event == "q":
            self._clear_inflight("q")
            self._on_q(data)
        elif event == "time":
            self._clear_inflight("time")
            payload, t_recv = data
            self._on_time(payload, t_recv)
        elif event == "devices":
            self._clear_inflight("devices")
            self._on_devices(data)
        elif event == "dev_unsupported":
            self._clear_inflight("devices")
            self._on_dev_unsupported(data)
        elif event == "cap_started":
            self._clear_inflight("cap")
            self._on_cap_started(data)
        elif event == "cap_frame":
            self._clear_inflight("capq")
            self._apply_cap_frame(data)
        elif event == "cap_none":
            self._clear_inflight("capq")
        elif event == "cap_error":
            self._clear_inflight("cap", "capq")
            self._on_cap_error(data)
        elif event == "settime_ok":
            self._clear_inflight("settime")
            self._on_settime_ok(data)
        elif event == "settime_fail":
            self._clear_inflight("settime")
            self._on_settime_fail(data)
        elif event == "cmd_error":
            kind, msg = data
            self._clear_inflight(kind)
            self._set_status("命令 %s 失败：%s" % (kind, msg), COLOR_WARN)
        elif event == "conn":
            self._on_conn(data)
        elif event == "conn_fail":
            self._on_conn_fail(data)
        elif event == "conn_lost":
            self._on_conn_lost(data)
        elif event == "discovered":
            found, error = data
            self._on_discovered(found, error, force=self.discovery_force)
        elif event == "http":
            self._on_http(data)
        elif event == "uplink":
            self._on_uplink(data)
        elif event == "worker_error":
            self._set_status(str(data), COLOR_BAD)

    # ------------------------------------------------------------ 定时任务 --

    def _tick_clock(self):
        if self.closing:
            return
        self._update_pc_clock()
        self._render_time()
        self.after(500, self._tick_clock)

    def _tick_poll(self):
        if self.closing:
            return
        if self.connected:
            self._submit("q")
            if self.auto_time_var.get():
                self._submit("time")
            if self.auto_dev_var.get():
                self._submit("devices")
        self._reap_inflight()
        self.after(1000, self._tick_poll)

    def _tick_cap(self):
        if self.closing:
            return
        if self.connected and self.cap_running and self.cap_armed:
            self._submit("capq")
        self.after(200, self._tick_cap)

    def _update_pc_clock(self):
        now = time.time()
        self.t_pc_unix.config(text="unix %d" % int(now))
        self.t_pc_local.config(text=fmt_unix(now))

    # ------------------------------------------------------------ 链路数据 --

    def _on_q(self, data):
        data = data or {}
        for key, label in self.q_cells.items():
            value = data.get(key, "-")
            current = to_int(value)
            delta_text = ""
            if key in Q_DELTA_KEYS and key in self.q_prev:
                delta = current - self.q_prev[key]
                if delta > 0:
                    # 增量单独放小号 Label，增量为 0 时留空
                    delta_text = "(+%d)" % delta
            color = COLOR_TEXT
            if key in Q_BAD_KEYS and current > 0:
                color = COLOR_BAD
            label.config(text=str(value), foreground=color)
            self.q_deltas[key].config(
                text=delta_text, foreground=COLOR_WARN if delta_text else COLOR_MUTED)
        # 基线只在收到回包时推进；跨连接由 _reset_comm_state 清空
        for key in Q_DELTA_KEYS:
            if key in data:
                self.q_prev[key] = to_int(data[key])
        raw = "Q " + " ".join("%s=%s" % (key, data.get(key, "-")) for key in Q_KEYS)
        self.q_raw_var.set(raw)
        stamp = time.strftime("%H:%M:%S")
        self.lbl_q_time.config(text="最近一次刷新 %s（每 1 秒自动刷新）" % stamp)
        if self.connected:
            self._set_port("tcp", "已连通 · 最近刷新 %s" % stamp, COLOR_OK)

    # ------------------------------------------------------------ 设备数据 --

    def _on_devices(self, payload):
        payload = payload or {}
        slot_max = to_int(payload.get("max"))
        slot_used = to_int(payload.get("used"))
        rows = payload.get("rows") or []
        self.last_devices = rows
        self.lbl_dev_slots.config(text="槽位 %d，已占 %d" % (slot_max, slot_used))

        if slot_used == 0:
            self.dev_banner.config(
                text="设备表是空的：网关刚上电时约 1.5 秒后由数据帧重建，稍等一下再刷新。",
                foreground=COLOR_WARN)
        else:
            self.dev_banner.config(text="")

        for iid in self.dev_tree.get_children():
            self.dev_tree.delete(iid)
        for row in rows:
            row = dict(row or {})
            slot = to_int(row.get("slot"))
            state_key = (row.get("state") or "").upper()
            if state_key == "EMP":
                # 空槽只显示槽号和状态，其余列留横杠，避免一排 0 看着像设备。
                self.dev_tree.insert(
                    "", "end", tags=("emp",),
                    values=(str(slot), "-", "EMP 空槽", "-", "-", "-", "-", "-", "-", "-"))
                continue
            name = row.get("name") or "-"
            state = state_text(row.get("state"))
            has_info = to_int(row.get("has_info"))
            note = row.get("note")
            source = "DEVINFO" if has_info else "ID 段兜底（等 DEVINFO）"
            if note and not has_info:
                source = "读取失败"
            # 2026-11-30 固件在 DEV 回包末尾加了 mm=（ToF 最新读数，CAN 设备恒为 0）。
            # 只给非 0 的设备显示，否则每台 CAN 设备都会多一行“ToF 读数 0 mm”。
            extra = row.get("extra")
            if isinstance(extra, dict):
                mm = to_int(extra.get("mm"), -1)
                if mm > 0:
                    source = "ToF 读数 %d mm" % mm
            caps = caps_hex(row.get("caps"))
            values = (
                str(slot),
                str(name),
                state,
                dev_class_text(row),
                dev_ids_text(row),
                str(to_int(row.get("frames"))),
                str(to_int(row.get("units"))),
                fmt_rate(row.get("rate_x10")),
                source,
                caps,
            )
            tag = {"ONL": "onl", "LST": "lst"}.get(state_key, "emp")
            if note and state_key not in ("EMP", ""):
                tag = "bad"
            self.dev_tree.insert("", "end", values=values, tags=(tag,))
        self.dev_detail.config(text="")

    def _on_dev_unsupported(self, msg):
        self.lbl_dev_slots.config(text="槽位 -，已占 -")
        self.dev_banner.config(
            text="固件不支持 DEV 命令（%s）。设备表需要 2026-11-28 之后带 DEV/DEVN 的网关固件。"
                 % (msg,), foreground=COLOR_BAD)
        for iid in self.dev_tree.get_children():
            self.dev_tree.delete(iid)
        self.dev_detail.config(text="")

    def _on_dev_select(self, _event=None):
        selection = self.dev_tree.selection()
        if not selection:
            return
        values = self.dev_tree.item(selection[0], "values")
        if not values or len(values) < 10:
            return
        slot = values[0]
        row = None
        for item in self.last_devices:
            if str(to_int((item or {}).get("slot"))) == str(slot):
                row = item
                break
        if row is None:
            return
        caps = caps_text(row.get("caps"))
        self.dev_detail.config(
            text="槽 %s · %s · %s · 类别 %s · ID %s · 帧数 %s · 单位数 %s · 速率 %s · 来源 %s · 能力 %s（%s）"
                 % (values[0], values[1], values[2], values[3], values[4], values[5],
                    values[6], values[7], values[8], values[9], caps))

    def refresh_devices(self):
        if not self.connected:
            self._set_status("还没连上网关，先点顶部「连接」。", COLOR_WARN)
            return
        if not self._submit("devices"):
            self._set_status("设备表正在刷新，稍等。", COLOR_MUTED)

    # ------------------------------------------------------------ 时间数据 --

    def _reset_comm_state(self):
        """连接建立或断开时清掉跨连接的状态。

        为什么要清：Q 的累计计数在网关重启后会从头计，不清基线会算出负增量；
        TIME 的旧值留在界面上也会被误读成当前状态。
        """
        self.q_prev = {}
        self.last_time = {}
        self.last_time_recv = None
        self._render_time()

    def _on_time(self, data, t_recv=None):
        """收到一条 TIME 回包；t_recv 是回包到达工作线程的时刻。"""
        data = data or {}
        self.last_time = data
        self.last_time_recv = time.time() if t_recv is None else float(t_recv)
        self._render_time()

    def _render_time(self, now=None):
        """渲染三个钟、两个差值和数据年龄。

        为什么差值用 self.last_time_recv 算：gw_unix 是回包那一刻网关的钟，
        参照点也必须是那一刻；用界面刷新时间算，得到的是数据年龄加队列延迟，
        不是两个钟的真实偏差（2026-11-30 之前就是这么错了一整晚）。
        """
        now = time.time() if now is None else float(now)
        data = self.last_time or {}
        recv_at = self.last_time_recv
        if recv_at is None:
            self.t_age.config(text="数据年龄：-", foreground=COLOR_MUTED)
            self.t_time_note.config(text="")
            self.t_gw_unix.config(text="unix -")
            self.t_gw_local.config(text="-")
            self.t_gw_sub.config(text="还没有读到 TIME")
            self.t_rec_unix.config(text="unix -")
            self.t_rec_local.config(text="-")
            self.t_rec_sub.config(text="还没有读到记录仪时间")
            self.t_diff_pc_gw.config(text="PC - 网关：—", foreground=COLOR_MUTED)
            self.t_diff_gw_rec.config(text="网关 - 记录仪：—", foreground=COLOR_MUTED)
            return

        age = max(0.0, now - recv_at)
        expired = age > 10.0
        stale = age > 3.0
        if expired:
            self.t_age.config(text="数据年龄：%.1f 秒（已过期）" % age, foreground=COLOR_BAD)
            self.t_time_note.config(
                text="数据陈旧：已 %.1f 秒没收到新的 TIME，差值超过 10 秒就不显示了。" % age,
                foreground=COLOR_BAD)
        elif stale:
            self.t_age.config(text="数据年龄：%.1f 秒" % age, foreground=COLOR_WARN)
            self.t_time_note.config(
                text="数据陈旧，差值仅供参考：这条 TIME 是 %.1f 秒前收到的。" % age,
                foreground=COLOR_WARN)
        else:
            self.t_age.config(text="数据年龄：%.1f 秒" % age, foreground=COLOR_MUTED)
            self.t_time_note.config(text="")

        gw_unix = to_int(data.get("unix"))
        rec_unix = to_int(data.get("rec"))
        src = to_int(data.get("src"))
        count = to_int(data.get("cnt"))
        trust = to_int(data.get("trust"))
        src_cn = SRC_CN.get(src, "来源 %d" % src)
        sample_at = time.strftime("%H:%M:%S", time.localtime(recv_at))

        if gw_unix > 0:
            self.t_gw_unix.config(text="unix %d" % gw_unix)
            self.t_gw_local.config(text=fmt_unix(gw_unix))
            self.t_gw_sub.config(
                text="时钟源 %s，校准 %d 次，trust=%d，采样于 %s"
                     % (src_cn, count, trust, sample_at))
            if expired:
                self.t_diff_pc_gw.config(text="PC - 网关：—", foreground=COLOR_MUTED)
            else:
                diff = recv_at - gw_unix
                self.t_diff_pc_gw.config(
                    text="PC - 网关：%s" % fmt_diff(recv_at, gw_unix),
                    foreground=COLOR_WARN if stale or abs(diff) > 2.0 else COLOR_OK)
        else:
            self.t_gw_unix.config(text="unix -")
            self.t_gw_local.config(text="网关没有回报 unix")
            self.t_gw_sub.config(text="时钟源 %s，trust=%d" % (src_cn, trust))
            self.t_diff_pc_gw.config(text="PC - 网关：—", foreground=COLOR_MUTED)

        if rec_unix > 0:
            self.t_rec_unix.config(text="unix %d" % rec_unix)
            self.t_rec_local.config(text=fmt_unix(rec_unix))
            self.t_rec_sub.config(text="网关从 CAN 上读到的记录仪时刻")
            if expired or gw_unix <= 0:
                self.t_diff_gw_rec.config(text="网关 - 记录仪：—", foreground=COLOR_MUTED)
            else:
                diff = gw_unix - rec_unix
                self.t_diff_gw_rec.config(
                    text="网关 - 记录仪：%s" % fmt_diff(gw_unix, rec_unix),
                    foreground=COLOR_WARN if stale or abs(diff) > 2.0 else COLOR_OK)
        else:
            self.t_rec_unix.config(text="unix -")
            self.t_rec_local.config(text="记录仪时间未上报")
            self.t_rec_sub.config(text="可能记录仪没上电，或者 0x102 帧还没到")
            self.t_diff_gw_rec.config(text="网关 - 记录仪：—", foreground=COLOR_MUTED)

    def sync_time(self):
        if not self.connected:
            messagebox.showwarning("还没连接", "先连接网关，再对时。")
            return
        now = int(time.time())
        answer = messagebox.askyesno(
            "确认对时",
            "把本机时间写给网关？\n\n"
            "PC：%s\n目标 unix：%d\n\n"
            "写入后网关会立刻往 CAN 发一帧 0x0A0，记录仪的钟也会被拨过来。"
            % (fmt_unix(now), now))
        if not answer:
            return
        if not self._submit("settime", unix=now):
            self._set_status("上一轮对时还没回，稍等。", COLOR_WARN)
            return
        self.t_sync_result.config(text="正在对时，目标 unix=%d …" % now, foreground=COLOR_WARN)

    def _on_settime_ok(self, data):
        unix, result = data
        self.t_sync_result.config(
            text="已对时：unix=%d（%s）。网关回包：%s" % (unix, fmt_unix(unix), result),
            foreground=COLOR_OK)
        self._set_status("对时完成：unix=%d" % unix, COLOR_OK)
        self._submit("time")

    def _on_settime_fail(self, msg):
        self.t_sync_result.config(text="对时失败：%s" % msg, foreground=COLOR_BAD)
        self._set_status("对时失败：%s" % msg, COLOR_BAD)

    # ------------------------------------------------------------ 抓帧数据 --

    def start_capture(self):
        if not self.connected:
            messagebox.showwarning("还没连接", "先连接网关，再抓帧。")
            return
        can_id = parse_can_id(self.cap_var.get())
        if can_id is None:
            messagebox.showerror("CAN ID 不合法",
                                 "请输入 1~3 位十六进制，例如 101、0A0、1A1，范围 0x000~0x7FF。")
            return
        self.cap_id = can_id
        self.cap_running = True
        self.cap_armed = False
        self.cap_frames = 0
        self.clear_capture(keep_state=True)
        self.btn_cap_start.config(state="disabled")
        self.btn_cap_stop.config(state="normal")
        self.lbl_cap_state.config(text="正在布置 CAP %s …" % fmt_id(can_id), foreground=COLOR_WARN)
        self._submit("cap", can_id=can_id)

    def stop_capture(self):
        self._stop_capture_state()
        self.lbl_cap_state.config(
            text="已停止（共收 %d 帧）。固件里的抓帧缓存还在，下次 CAP 会覆盖。" % self.cap_frames,
            foreground=COLOR_MUTED)

    def _stop_capture_state(self):
        self.cap_running = False
        self.cap_armed = False
        if hasattr(self, "btn_cap_start"):
            self.btn_cap_start.config(state="normal")
            self.btn_cap_stop.config(state="disabled")

    def clear_capture(self, keep_state=False):
        for iid in self.cap_tree.get_children():
            self.cap_tree.delete(iid)
        self.cap_frames = 0
        self.lbl_cap_count.config(text="已收 0 帧")
        if not keep_state:
            self.lbl_cap_state.config(text="未开始", foreground=COLOR_MUTED)

    def _on_cap_started(self, can_id):
        self.cap_armed = True
        self.lbl_cap_state.config(
            text="抓帧中 %s，每 200 ms 轮询一次" % fmt_id(can_id), foreground=COLOR_OK)
        self._set_status("抓帧已布置：%s" % fmt_id(can_id), COLOR_OK)

    def _on_cap_error(self, msg):
        self._stop_capture_state()
        self.lbl_cap_state.config(text="抓帧失败：%s" % msg, foreground=COLOR_BAD)

    def _apply_cap_frame(self, data):
        can_id = self.cap_id
        payload = data
        if isinstance(data, (tuple, list)):
            if len(data) >= 2:
                can_id = to_int(data[0], can_id or 0)
                payload = data[1]
            elif data:
                payload = data[0]
        if isinstance(payload, str):
            try:
                raw = bytes.fromhex(payload.replace(" ", ""))
            except ValueError:
                raw = b""
        else:
            try:
                raw = bytes(payload or b"")
            except (TypeError, ValueError):
                raw = b""
        self.cap_frames += 1
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        text = " ".join("%02X" % b for b in raw) if raw else "-"
        iid = self.cap_tree.insert(
            "", "end", values=(self.cap_frames, stamp, fmt_id(can_id), len(raw), text))
        children = self.cap_tree.get_children()
        if len(children) > CAP_MAX_ROWS:
            self.cap_tree.delete(children[0])
        self.cap_tree.see(iid)
        self.lbl_cap_count.config(text="已收 %d 帧" % self.cap_frames)

    # ---------------------------------------------------------- 网页与上行 --

    def probe_all(self):
        self.probe_http()
        self.probe_uplink()

    def _probe_host(self):
        """探测目标：优先手输框，其次已连接的主机；都没有返回空。"""
        return self.host_var.get().strip() or self.host

    def probe_http(self):
        host = self._probe_host()
        if not host:
            self.up_root.config(text="网页根：未设置目标 IP", foreground=COLOR_WARN)
            self.up_data_status.config(text="/data：未设置目标 IP", foreground=COLOR_WARN)
            return
        self.up_root.config(text="网页根：探测中…", foreground=COLOR_WARN)
        self.up_data_status.config(text="/data：探测中…", foreground=COLOR_WARN)
        threading.Thread(target=self._http_thread, args=(host,), daemon=True).start()

    def _http_thread(self, host):
        result = {}
        try:
            status, body, ctype = http_get("http://%s/" % host)
            result["root"] = {"code": status, "bytes": len(body), "ctype": ctype,
                              "title": html_title(body), "preview": html_preview(body)}
        except Exception as exc:
            result["error"] = str(exc)
        try:
            status, body, _ctype = http_get("http://%s/data" % host)
            obj = json.loads(body.decode("utf-8", "replace"))
            result["data"] = {"code": status, "json": obj, "bytes": len(body)}
        except Exception as exc:
            result["data_error"] = str(exc)
        self.ui_q.put(("http", result))

    def probe_uplink(self):
        host = self._probe_host()
        if not host:
            self.up_uplink.config(text="未设置目标 IP，无法探测", foreground=COLOR_WARN)
            return
        self.up_uplink.config(text="探测中…", foreground=COLOR_WARN)
        threading.Thread(target=self._uplink_thread, args=(host,), daemon=True).start()

    def _uplink_thread(self, host):
        started = time.time()
        try:
            with socket.create_connection((host, UPLINK_PORT), timeout=2.5) as sock:
                rtt = (time.time() - started) * 1000.0
                sock.settimeout(0.8)
                try:
                    first = sock.recv(64)
                except socket.timeout:
                    first = b""
            self.ui_q.put(("uplink", {"ok": True, "rtt": rtt, "first": first, "host": host}))
        except Exception as exc:
            self.ui_q.put(("uplink", {"ok": False, "error": str(exc), "host": host}))

    def _on_http(self, result):
        root = result.get("root")
        data = result.get("data")
        if root:
            self.up_root.config(
                text="网页根：HTTP %s，%d 字节，标题「%s」"
                     % (root.get("code"), to_int(root.get("bytes")), root.get("title") or "无"),
                foreground=COLOR_OK)
        else:
            self.up_root.config(text="网页根：连不上（%s）" % (result.get("error") or "无响应"),
                                foreground=COLOR_BAD)

        if data:
            obj = data.get("json") or {}
            self.up_data_status.config(
                text="/data：HTTP %s，JSON 解析成功（%d 字节）"
                     % (data.get("code"), to_int(data.get("bytes"))),
                foreground=COLOR_OK)
            self._set_text(self.up_data_text, self._format_data_text(obj))
            self._set_port("http", "HTTP 200 · /data 可读", COLOR_OK)
        else:
            self.up_data_status.config(
                text="/data：%s" % (result.get("data_error") or "没有拿到 JSON"),
                foreground=COLOR_BAD)
            if root:
                self._set_port("http", "网页可开，/data 不可用", COLOR_WARN)
            else:
                self._set_port("http", "HTTP 不通", COLOR_BAD)

    def _format_data_text(self, obj):
        """把 /data 的 JSON 排成可读表格，无效哨兵显示为 --。"""
        lines = []
        safe = dict(obj)
        for key, label in DATA_FIELDS:
            if key in obj:
                shown = format_data_value(key, obj[key])
                if shown != obj[key]:
                    safe[key] = shown
                lines.append("%-4s %-14s %s" % (key, label, shown))
        lines.append("")
        lines.append("表中 -- 表示记录仪上报的无效哨兵（传感器未接或读取失败），不是 0。")
        lines.append("")
        lines.append("JSON 明细（无效哨兵已显示为 --）：")
        lines.append(json.dumps(safe, ensure_ascii=False, indent=2))
        return "\n".join(lines)

    def _on_uplink(self, result):
        if result.get("ok"):
            first = result.get("first") or b""
            text = "5001：可连通（RTT %.1f ms）" % float(result.get("rtt") or 0.0)
            if first:
                text += "；对端首包 %d 字节：%s" % (len(first), bytes_preview(first))
            else:
                text += "；连上后 0.8 秒内对端没发数据"
            self.up_uplink.config(text=text, foreground=COLOR_OK)
            self._set_port("uplink", "5001 可连通", COLOR_OK)
        else:
            self.up_uplink.config(text="5001：连不上（%s）" % (result.get("error") or "原因未知"),
                                  foreground=COLOR_BAD)
            self._set_port("uplink", "5001 不通", COLOR_BAD)

    def _set_text(self, widget, text):
        widget.config(state="normal")
        widget.delete("1.0", "end")
        widget.insert("1.0", text)
        widget.config(state="disabled")

    # ------------------------------------------------------------ 退出 ----

    def shutdown(self):
        if self.closing:
            return
        self.closing = True
        try:
            self.worker.shutdown()
        except Exception:
            pass
        try:
            self.destroy()
        except Exception:
            pass


# ---------------------------------------------------------------- 自检 ----

def selftest():
    """不连硬件，用假数据把五个面板渲染一遍。失败时抛 AssertionError。"""
    app = GwApp(auto_discover=False)
    app.withdraw()
    app.update_idletasks()

    # 骨架：五个页面、五个竖向标签、顶部连接控件
    assert len(app.pages) == 5, list(app.pages)
    assert set(app.pages) == {"link", "dev", "time", "can", "up"}
    assert len(app.nav_buttons) == 5
    assert app.btn_conn.cget("text") == "连接"
    assert app.winfo_exists()
    assert WINDOW_W >= 1100 and WINDOW_H >= 720

    # 自动发现：成功填 IP、失败只提示不弹窗、多台走选择路径、手输始终可用
    assert "自动发现已关闭" in app.lbl_discovery.cget("text"), app.lbl_discovery.cget("text")
    assert app.iface_var.get() == IFACE_ALL, app.iface_var.get()
    one = {"ip": "192.168.1.100", "mac": "020000000001", "fw": "1.0.0",
           "model": "F407-GW", "port": 5000}
    app._on_discovered([one], "")
    assert app.host_var.get() == "192.168.1.100", app.host_var.get()
    assert "已发现" in app.lbl_discovery.cget("text"), app.lbl_discovery.cget("text")
    assert "F407-GW" in app.lbl_discovery.cget("text")
    app._on_discovered([], "")
    assert "未发现网关" in app.lbl_discovery.cget("text")
    assert "手动输入" in app.lbl_discovery.cget("text")
    assert app.host_var.get() == "192.168.1.100", "失败时不该清掉已有 IP"
    app.host_var.set("10.0.0.9")
    assert app.host_var.get() == "10.0.0.9", "手动输入必须可用"
    app._on_discovered([one, dict(one, ip="192.168.1.101")], "", interactive=False)
    assert "发现 2 台网关" in app.lbl_discovery.cget("text")
    app.host_var.set("")
    app._do_connect()
    assert "手动输入" in app.status.cget("text"), app.status.cget("text")
    assert not app.connecting, "没有 IP 时不该进入连接中状态"

    # 链路：Q 的 18 个计数要全部落到卡片上
    fake_q = {
        "rf": 4618, "tx": 3, "ok": 0, "drop": 0, "bad": 0, "ack": 0,
        "ff": 12, "cf": 34, "fc": 12, "to": 0, "wms": 3, "wmax": 9, "cfd": 0,
        "c2": 253, "c2rx": 0, "c2tx": 3, "c2rt": 3906, "txd": 3896,
    }
    app._reset_comm_state()
    app._on_q(fake_q)
    assert app.q_cells["rf"].cget("text") == "4618"
    assert app.q_cells["txd"].cget("text") == "3896"
    assert app.q_cells["wmax"].cget("text") == "9"
    assert "Q rf=4618" in app.q_raw_var.get()
    assert str(app.q_cells["drop"].cget("foreground")).lower() != COLOR_BAD
    app._on_q(dict(fake_q, drop=7))
    assert str(app.q_cells["drop"].cget("foreground")).lower() == COLOR_BAD

    # 累计计数：括号里是本次刷新相对上一次的增量，0 不显示，换连接不继承
    app._reset_comm_state()
    app._on_q(dict(fake_q, txd=100, drop=0, bad=0))
    assert app.q_cells["txd"].cget("text") == "100", app.q_cells["txd"].cget("text")
    assert app.q_deltas["txd"].cget("text") == "", app.q_deltas["txd"].cget("text")
    app._on_q(dict(fake_q, txd=103, drop=2, bad=0))
    assert app.q_cells["txd"].cget("text") == "103", app.q_cells["txd"].cget("text")
    assert app.q_deltas["txd"].cget("text") == "(+3)", app.q_deltas["txd"].cget("text")
    assert app.q_cells["drop"].cget("text") == "2", app.q_cells["drop"].cget("text")
    assert app.q_deltas["drop"].cget("text") == "(+2)", app.q_deltas["drop"].cget("text")
    app._on_q(dict(fake_q, txd=103, drop=2, bad=1))
    assert app.q_deltas["txd"].cget("text") == "", "增量为 0 时不该显示括号"
    assert app.q_deltas["drop"].cget("text") == ""
    assert app.q_deltas["bad"].cget("text") == "(+1)", app.q_deltas["bad"].cget("text")
    app._reset_comm_state()
    app._on_q(dict(fake_q, txd=150))
    assert app.q_cells["txd"].cget("text") == "150", "新连接不能继承上一条连接的增量基线"
    assert app.q_deltas["txd"].cget("text") == ""

    # 设备表：2 台在线 + 2 个空槽；来源列要区分 DEVINFO 和 ID 段兜底
    fake_rows = [
        {"slot": 0, "name": "RECORDER", "state": "ONL", "type": 1, "dev_class": 1,
         "id_lo": 0x101, "id_hi": 0x105, "frames": 2890, "units": 578,
         "rate_x10": 100, "has_info": 1, "caps": 0xFF},
        {"slot": 1, "name": "NODE-2", "state": "ONL", "type": 2, "dev_class": 2,
         "id_lo": 0x1A1, "id_hi": 0x1B2, "frames": 912, "units": 909,
         "rate_x10": 300, "has_info": 1, "caps": 0x40},
        {"slot": 2, "name": "-", "state": "EMP"},
        {"slot": 3, "name": "-", "state": "EMP"},
    ]
    app._on_devices({"max": 4, "used": 2, "rows": fake_rows})
    kids = app.dev_tree.get_children()
    assert len(kids) == 4, len(kids)
    vals = [str(v) for v in app.dev_tree.item(kids[0], "values")]
    assert vals[0] == "0" and vals[1] == "RECORDER", vals
    assert vals[2] == "ONL 在线", vals
    assert vals[3] == "1 记录仪", vals
    assert vals[4] == "0x101 ~ 0x105", vals
    assert vals[7] == "10.0/s", vals
    assert vals[8] == "DEVINFO", vals
    assert vals[9] == "FF", vals
    vals2 = [str(v) for v in app.dev_tree.item(kids[1], "values")]
    assert vals2[4] == "0x1A1 ~ 0x1B2" and vals2[7] == "30.0/s" and vals2[9] == "40", vals2
    vals3 = [str(v) for v in app.dev_tree.item(kids[2], "values")]
    assert vals3[2] == "EMP 空槽" and vals3[1] == "-", vals3
    assert "4" in app.lbl_dev_slots.cget("text") and "2" in app.lbl_dev_slots.cget("text")
    app.dev_tree.selection_set(kids[0])
    app.update()
    assert "RECORDER" in app.dev_detail.cget("text")

    # 2026-11-30 固件 DEV 回包末尾加了 mm=：ToF 的读数要显示在来源列，CAN 设备 mm=0 不显示
    tof_row = {"slot": 2, "name": "TOF-1", "state": "ONL", "type": 3, "dev_class": 3,
               "id_lo": 32767, "id_hi": 32767, "frames": 1281, "units": 1281,
               "rate_x10": 60, "has_info": 0, "caps": 0x40, "extra": {"mm": 113}}
    app._on_devices({"max": 4, "used": 3,
                     "rows": [fake_rows[0], fake_rows[1], tof_row,
                              {"slot": 3, "name": "-", "state": "EMP"}]})
    tof_tree = app.dev_tree.get_children()
    tof_vals = [str(v) for v in app.dev_tree.item(tof_tree[2], "values")]
    assert tof_vals[1] == "TOF-1" and tof_vals[8] == "ToF 读数 113 mm", tof_vals
    # CAN 设备的 mm=0 不该顶掉来源列
    rec_zero = dict(fake_rows[0], extra={"mm": 0})
    app._on_devices({"max": 4, "used": 1, "rows": [rec_zero]})
    zero_vals = [str(v) for v in app.dev_tree.item(app.dev_tree.get_children()[0], "values")]
    assert zero_vals[8] == "DEVINFO", zero_vals

    # 固件不支持 DEV 时要给明确提示，不能空白
    app._on_dev_unsupported("RuntimeError: 空回包")
    assert "固件不支持 DEV 命令" in app.dev_banner.cget("text")
    assert len(app.dev_tree.get_children()) == 0
    app._on_devices({"max": 4, "used": 2, "rows": fake_rows})
    assert app.dev_banner.cget("text") == ""

    # 时间：三个钟与两个差值；差值必须用回包到达时刻算
    app._reset_comm_state()
    assert app.t_age.cget("text") == "数据年龄：-"
    assert "—" in app.t_diff_pc_gw.cget("text") and "—" in app.t_diff_gw_rec.cget("text")
    assert "还没有读到 TIME" in app.t_gw_sub.cget("text")

    recv_at = time.time() - 0.5
    gw_unix = int(recv_at) - 3          # 真实差约 3.x 秒，取整只是为了让断言可复算
    app._on_time({"unix": gw_unix, "src": 1, "cnt": 3, "trust": 1, "rec": gw_unix - 1},
                 t_recv=recv_at)
    assert str(gw_unix) in app.t_gw_unix.cget("text")
    assert fmt_unix(gw_unix) in app.t_gw_local.cget("text")
    assert "PC - 网关：+3" in app.t_diff_pc_gw.cget("text"), app.t_diff_pc_gw.cget("text")
    assert "数据年龄" in app.t_age.cget("text")
    assert app.t_time_note.cget("text") == "", app.t_time_note.cget("text")
    assert "网关 - 记录仪" in app.t_diff_gw_rec.cget("text")
    assert str(gw_unix - 1) in app.t_rec_unix.cget("text")

    # 同一份数据，界面时间往后走 2 秒：差值不能跟着变，年龄要涨
    diff_text = app.t_diff_pc_gw.cget("text")
    app._render_time(now=recv_at + 2.0)
    assert app.t_diff_pc_gw.cget("text") == diff_text, "差值跟着界面时间变了，说明又在用 time.time()"
    assert "2.0" in app.t_age.cget("text"), app.t_age.cget("text")

    # 3 到 10 秒之间：变黄并注明陈旧，数字仍然显示
    app._render_time(now=recv_at + 5.0)
    assert "陈旧" in app.t_time_note.cget("text"), app.t_time_note.cget("text")
    assert "秒" in app.t_diff_pc_gw.cget("text")
    assert str(app.t_age.cget("foreground")).lower() == COLOR_WARN, \
        app.t_age.cget("foreground")

    # 把 t_recv 人为改成 60 秒前：必须显示数据陈旧和横杠，不能拿 60 秒当假时差
    old_recv = time.time() - 60.0
    app._on_time({"unix": int(old_recv) - 120, "src": 1, "cnt": 3, "trust": 1, "rec": 0},
                 t_recv=old_recv)
    assert "—" in app.t_diff_pc_gw.cget("text"), app.t_diff_pc_gw.cget("text")
    assert "+120" not in app.t_diff_pc_gw.cget("text")
    assert "数据陈旧" in app.t_time_note.cget("text"), app.t_time_note.cget("text")
    assert "数据年龄：60" in app.t_age.cget("text"), app.t_age.cget("text")
    assert str(app.t_age.cget("foreground")).lower() == COLOR_BAD, app.t_age.cget("foreground")
    assert "未上报" in app.t_rec_local.cget("text")

    # 关掉「每 1 秒刷新」后，年龄仍要自己涨（不依赖轮询）
    app.auto_time_var.set(False)
    app._render_time(now=old_recv + 70.0)
    assert "70" in app.t_age.cget("text"), app.t_age.cget("text")
    app.auto_time_var.set(True)
    assert fmt_diff(1000.0, 998.0) == "+2.0 秒"
    assert fmt_diff(1000.0, 1001.5) == "-1.5 秒"

    # dispatch 要能拆开工作线程投来的 (data, t_recv)
    now_unix = int(time.time())
    app._dispatch("time", ({"unix": now_unix, "src": 1, "cnt": 0,
                            "trust": 1, "rec": now_unix - 1}, time.time()))
    assert str(now_unix) in app.t_gw_unix.cget("text"), app.t_gw_unix.cget("text")

    # 工作线程收到 TIME 时必须把到达时刻一起打包，不能只投字典
    class _FakeTimeChan:
        def time(self):
            return {"unix": 5, "src": 1, "cnt": 0, "trust": 1, "rec": 4}

    inbox = queue.Queue()
    worker = TcpWorker(inbox)
    worker.chan = _FakeTimeChan()
    worker._read("time", worker.chan.time)
    event, payload = inbox.get_nowait()
    assert event == "time" and isinstance(payload, tuple), (event, payload)
    payload_data, t_recv = payload
    assert payload_data["unix"] == 5, payload_data
    assert abs(t_recv - time.time()) < 2.0, t_recv

    # CAN 抓帧：ID 解析 + 表格追加 + 上限
    assert parse_can_id("0a0") == 0x0A0
    assert parse_can_id("101") == 0x101
    assert parse_can_id("1A1") == 0x1A1
    assert parse_can_id("ZZZ") is None
    assert parse_can_id("1234") is None
    assert parse_can_id("") is None
    assert parse_can_id("0x105") == 0x105
    app.cap_id = 0x0A0
    app.clear_capture(keep_state=True)
    app._apply_cap_frame(bytes.fromhex("A701D0A90B00005A"))
    rows = app.cap_tree.get_children()
    assert len(rows) == 1
    cap_vals = [str(v) for v in app.cap_tree.item(rows[0], "values")]
    assert cap_vals[2] == "0x0A0" and cap_vals[3] == "8", cap_vals
    assert cap_vals[4].startswith("A7 01"), cap_vals
    assert app.cap_frames == 1 and "1" in app.lbl_cap_count.cget("text")
    for _ in range(CAP_MAX_ROWS + 5):
        app._apply_cap_frame(b"\x01" * 8)
    assert len(app.cap_tree.get_children()) == CAP_MAX_ROWS

    # 账本 / 上行
    fake_json = {"t": 20.56, "h": 29.0, "p": 1023.48, "rf": 383, "er": 0, "mq": 0,
                 "me": 0, "vb": 2077, "lx": 834, "ax": -282, "ay": -1147, "az": 1624,
                 "gx": 0, "gy": 0, "gz": -1, "pr": "0, 0, 0, 0, 0, 0"}
    app._on_http({"root": {"code": 200, "bytes": 3120, "ctype": "text/html",
                           "title": "F407 Gateway", "preview": "F407 Gateway"},
                  "data": {"code": 200, "json": fake_json, "bytes": 158}})
    assert "200" in app.up_root.cget("text") and "F407 Gateway" in app.up_root.cget("text")
    assert app.port_cards["http"].cget("text").startswith("HTTP 200")
    shown = app.up_data_text.get("1.0", "end")
    assert "20.56" in shown and "1023.48" in shown and "JSON 明细" in shown

    # 2026-11-30 修复：/data 的无效哨兵要显示 --，不能把 h=6553.5 当湿度
    bad_json = dict(fake_json, t=-327.68, h=6553.5, p=0.0)
    app._on_http({"root": {"code": 200, "bytes": 3120, "ctype": "text/html",
                           "title": "F407 Gateway", "preview": "F407 Gateway"},
                  "data": {"code": 200, "json": bad_json, "bytes": 160}})
    bad_text = app.up_data_text.get("1.0", "end")
    bad_lines = {}
    for line in bad_text.splitlines():
        head = line.split()
        if head:
            bad_lines[head[0]] = line
    assert bad_lines["h"].rstrip().endswith("--"), bad_lines["h"]
    assert bad_lines["t"].rstrip().endswith("--"), bad_lines["t"]
    assert bad_lines["p"].rstrip().endswith("--"), bad_lines["p"]
    assert "6553.5" not in bad_text, "哨兵值不应该出现在页面上"
    assert "-327.68" not in bad_text
    assert "--" not in bad_lines.get("rf", ""), "计数字段不能被误判成哨兵"
    # 合法值要原样显示，不能被范围判定误伤
    assert format_data_value("h", 29.0) == 29.0
    assert format_data_value("t", 20.56) == 20.56
    assert format_data_value("p", 1023.48) == 1023.48
    assert format_data_value("h", 100.0) == 100.0
    assert format_data_value("h", 100.1) == "--"
    assert format_data_value("t", -55.0) == -55.0 and format_data_value("t", -55.1) == "--"
    assert format_data_value("p", 300.0) == 300.0 and format_data_value("p", 299.9) == "--"
    app._on_uplink({"ok": True, "rtt": 3.2, "first": b"H 1 3 4194392 407659\n"})
    assert "可连通" in app.up_uplink.cget("text")
    assert app.port_cards["uplink"].cget("text") == "5001 可连通"
    app._on_uplink({"ok": False, "error": "timed out"})
    assert "连不上" in app.up_uplink.cget("text")

    # 格式化小工具
    assert caps_text(0xFF).count(" ") == 7
    assert "距离" in caps_text(0x40) and "温度" in caps_text(0x01)
    assert caps_hex("ff") == "FF" and caps_hex(0x40) == "40"
    assert fmt_rate(100) == "10.0/s" and fmt_rate(300) == "30.0/s"
    assert fmt_id(0x101) == "0x101" and fmt_id("417") == "0x1A1"
    assert state_text("LST") == "LST 丢失"

    # gwlink 未就绪时给的是可读报错，不是 ImportError 堆栈
    try:
        chan_cls = load_chan_class()
        assert callable(chan_cls)
    except RuntimeError as exc:
        assert "gwlink" in str(exc)

    # 2026-11-30 加：断线状态机与显示格式（全部离线可判）
    assert is_link_error(OSError("reset")) is True
    assert is_link_error(RuntimeError("对端关闭了连接")) is True, "文案识别失败"
    assert is_link_error(ValueError("格式不对")) is False
    assert bytes_preview(b"\x00A\xffB", limit=8) == ".A.B"
    assert bytes_preview(b"ABCDEF", limit=3) == "ABC"
    assert html_preview(
        b"<html><style>x</style><b>Hi</b>  there</html>") == "Hi there"
    assert state_text("ONL") == "ONL 在线" and state_text("EMP") == "EMP 空槽"
    assert fmt_id(32767) == "0x7FFF" and fmt_rate(60) == "6.0/s"

    # 连接状态机：不建链、不探测，只把事件喂给界面
    saved_submit = app._submit
    saved_probe = app.probe_all
    app._submit = lambda *args, **kwargs: False
    app.probe_all = lambda: None
    try:
        app._on_conn({"ok": True, "host": "192.168.1.100"})
        assert app.connected is True
        assert app.btn_conn.cget("text") == "断开"
        assert "AUTH 通过" in app.status.cget("text")
        assert str(app.led.itemcget(app.led_id, "fill")).lower() == COLOR_OK
        assert app.lbl_conn.cget("text") == "已连接 192.168.1.100"
        assert not app.conn_banner.winfo_manager(), "连接成功后横幅应收起"

        app._on_conn({"ok": False, "text": "已断开"})
        assert app.connected is False
        assert app.btn_conn.cget("text") == "连接"
        assert str(app.led.itemcget(app.led_id, "fill")).lower() == COLOR_IDLE
        assert app.lbl_conn.cget("text") == "未连接"

        app._on_conn_fail("第一次连接被拒\n第二行细节")
        assert app.connected is False
        assert app.btn_conn.cget("text") == "连接"
        assert "连接失败" in app.status.cget("text")
        assert "第一次连接被拒" in app.status.cget("text")
        assert app.conn_banner.winfo_manager(), "连接失败必须显示横幅"
        assert "第一次连接被拒" in app.conn_banner.cget("text")

        app.connected = True
        app.inflight = {"q", "time"}
        app.inflight_at = {"q": time.time(), "time": time.time()}
        app._on_conn_lost("socket closed")
        assert app.connected is False
        assert not app.inflight and not app.inflight_at, "掉线后 inflight 必须清空"
        assert app.btn_conn.cget("text") == "连接"
        assert "断开" in app.port_cards["tcp"].cget("text")
        assert not app.conn_banner.winfo_manager(), "掉线后横幅应收起"
    finally:
        app._submit = saved_submit
        app.probe_all = saved_probe

    app.shutdown()
    print("SELFTEST PASS  (link/dev/time/can/up/helpers, gwlink=%s)"
          % ("ready" if _gwlink_ready() else "not ready"))


def _gwlink_ready():
    try:
        importlib.invalidate_caches()
        from gwlink.tcpchan import Chan  # noqa: F401
        return True
    except Exception:
        return False


def main(argv):
    if "--selftest" in argv:
        try:
            selftest()
        except Exception:
            traceback.print_exc()
            print("SELFTEST FAIL")
            return 1
        return 0
    host = DEFAULT_HOST
    if "--host" in argv:
        index = argv.index("--host")
        if index + 1 < len(argv):
            host = argv[index + 1]
    # 手输了 --host 就不再自动发现，免得发现结果覆盖用户指定的地址
    app = GwApp(auto_discover=not bool(host))
    app.host_var.set(host)
    if "--panel" in argv:
        index = argv.index("--panel")
        if index + 1 < len(argv) and argv[index + 1] in app.pages:
            app.after(200, lambda key=argv[index + 1]: app.select_panel(key))
    if "--autoconnect" in argv:
        app.after(300, app._autoconnect_or_wait)
    app.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
