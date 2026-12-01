# -*- coding: utf-8 -*-
"""gwlink：网关和记录仪两个上位机共用的协议库，无 GUI。

导入本包不会连网，也不会打开串口。模块划分见 design.md 第 2 节。
常用对象都从这里导出；串口模块依赖 pyserial，做成按需导入，
没装 pyserial 也不影响其它模块：
    from gwlink import Chan          # TCP 5000
    from gwlink.boot import SerialBoot, auto_upgrade
"""

from .crc import crc16_kermit
from .recparse import (CATEGORIES, CAT_TAG, REC_FIELDS, classify,
                       classify_pair, parse_kv, parse_rec)
from .tcpchan import (HOST, PORT, TOKEN, Chan, ChanError, DevError,
                      parse_capq_line, parse_capq_line_full, parse_dev_line,
                      parse_devn_line, parse_q_line, parse_time_line)
from .uds import (CHUNK, ID_REQ, ID_RSP, Uds, calc_key, fmt, is_negative,
                  is_pending, is_positive, iso_tp_frames, iso_tp_reassemble,
                  nrc)

__version__ = "1.0.0"

__all__ = [
    "HOST",
    "PORT",
    "TOKEN",
    "CHUNK",
    "ID_REQ",
    "ID_RSP",
    "Chan",
    "ChanError",
    "DevError",
    "Uds",
    "crc16_kermit",
    "calc_key",
    "fmt",
    "iso_tp_frames",
    "iso_tp_reassemble",
    "is_negative",
    "is_positive",
    "is_pending",
    "nrc",
    "parse_capq_line",
    "parse_capq_line_full",
    "parse_dev_line",
    "parse_devn_line",
    "parse_kv",
    "parse_q_line",
    "parse_rec",
    "parse_time_line",
    "classify",
    "classify_pair",
    "CATEGORIES",
    "CAT_TAG",
    "REC_FIELDS",
]


def __getattr__(name):
    """串口对象延迟导入，避免没装 pyserial 时整个包都 import 不进来。"""
    if name in ("boot", "SerialBoot", "auto_upgrade"):
        import importlib
        module = importlib.import_module(".boot", __name__)
        return module if name == "boot" else getattr(module, name)
    raise AttributeError(f"module {__name__!r} 没有属性 {name!r}")
