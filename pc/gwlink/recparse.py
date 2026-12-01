# -*- coding: utf-8 -*-
"""记录仪串口行的解析：REC 采样行、通用 k=v 行、行分类。

parse_rec、parse_kv、classify 三个函数从 杂项文件\\PC工具\\recorder_gui.pyw
第 139 到 172 行搬来，正则和判断顺序都没改。
两处和原文件的差别：classify 按 design.md 第 4.5 节返回类别字符串而不是元组，
另外新增 UDS 类别；需要原来的颜色标签就用 classify_pair。
"""

import re

__all__ = [
    "RE_REC",
    "RE_KV",
    "REC_FIELDS",
    "CATEGORIES",
    "CAT_TAG",
    "parse_rec",
    "parse_kv",
    "classify",
    "classify_pair",
]

# 下面这几个正则原文件就有，一起搬过来，界面做对时和升级横幅时要用
RE_REC = re.compile(r"(\w+)<(-?\d+)>")
RE_KV = re.compile(r"(\w+)=(-?\d+)")
RE_IDLE = re.compile(r"IDLE:\s*(\d+)/1000\s*ms\s*hook\s*(\d+)/s\s*blank\s*(\d+)")
RE_TIME_OK = re.compile(r"TIME OK ->.*\(unix=(\d+)\)")
RE_RTC_NOW = re.compile(r"RTC now = .*\(unix=(\d+)\)")
RE_IMG_VER = re.compile(r"APP:\s*img\s*ver=(\d+)\s*build=(\d+)")
RE_PARAM = re.compile(
    r"PARAM:\s*img=(\d+)\s*boot=(\d+)\s*seq=(\d+)\s*flags=([0-9A-Fa-f]+)\s*min=(\d+)")

# 字段顺序和记录仪固件 freertos_demo.c 里那条 REC 的 printf 一致
REC_FIELDS = ("seq", "tick", "press", "rtc", "ax", "ay", "az", "gx", "gy", "gz",
              "temp_ds", "temp_chip", "humi", "light", "vbat", "crc")

# 界面做类别过滤时可以直接遍历这个表
CATEGORIES = ("REC", "STAT", "ERR", "BOOT", "SD", "TIME", "UDS", "DBG", "TXT")

# 原 classify 返回的 (颜色标签, 类别) 里的标签部分
CAT_TAG = {
    "REC": "rec",
    "STAT": "stat",
    "ERR": "err",
    "BOOT": "boot",
    "SD": "sd",
    "TIME": "time",
    "UDS": "uds",
    "DBG": "dbg",
    "TXT": "txt",
}


def parse_rec(line: str) -> dict | None:
    """把一行 REC 采样解析成字典；字段不齐返回 None。

    例：REC,seq<1>,tick<2>,... 返回 16 个整数键，键名见 REC_FIELDS。
    返回 None 而不是抛异常，是因为串口可能把一行截断，调用方按行跳过即可。
    """
    found = dict(RE_REC.findall(line))
    if not found or any(key not in found for key in REC_FIELDS):
        return None
    return {key: int(found[key]) for key in REC_FIELDS}


def parse_kv(line: str) -> dict:
    """抓一行里所有 k=v 的整数对。

    STAT 行、IDLE 行里混着的 k=v 都能抓，非数字的 k=v 直接忽略。
    """
    return {key: int(value) for key, value in RE_KV.findall(line)}


def classify(line: str) -> str:
    """返回行的类别字符串，空行返回空串。

    判断顺序和原 recorder_gui.pyw 一致，避免同一行落到不同类别。
    原文件没有 UDS 这一类，是设计契约新增的，放在 DBG 前面。
    """
    text = line.strip()
    if not text:
        return ""
    if text.startswith("REC,"):
        return "REC"
    if text.startswith(("STAT", "IDLE")):
        return "STAT"
    if text.startswith(("!!!", "!!", "FAIL", "* BAD")) or "FAILED" in text:
        return "ERR"
    if text.startswith(("GOLD", "DROP", "BOOT:", "=== BOOT", "APP:", "G:")):
        return "BOOT"
    if text.startswith(("SD:", "SD ", "W25")):
        return "SD"
    if text.startswith(("TIME ", "CLK:")):
        return "TIME"
    if text.startswith("UDS"):
        return "UDS"
    if text.startswith(("DISP", "SONAR", "OLED", "I2C", "MPU", "WIRE", "DHT")):
        return "DBG"
    return "TXT"


def classify_pair(line: str):
    """老接口：返回 (颜色标签, 类别)；空行返回 (None, None)。

    给直接照着老 recorder_gui.pyw 上色的界面用，新代码用 classify 即可。
    """
    category = classify(line)
    if not category:
        return None, None
    return CAT_TAG.get(category, "txt"), category
