# -*- coding: utf-8 -*-
"""ISO-TP 分帧和 UDS 诊断：PC 经 F407 网关走 CAN 打 F103 记录仪。

分帧规则来自 isotp_test.py，请求、解锁和下载流程来自 sec_test.py 与
download_test.py，这几个脚本都在本项目的真板上验过。
Uds 复用调用方给的 Chan，自己不开连接，也不负责关它。
"""

import os
import sys
import time

from .crc import crc16_kermit
from .tcpchan import ChanError

__all__ = [
    "ID_REQ",
    "ID_RSP",
    "CHUNK",
    "fmt",
    "calc_key",
    "iso_tp_frames",
    "iso_tp_reassemble",
    "is_negative",
    "is_positive",
    "is_pending",
    "nrc",
    "Uds",
]

# 与记录仪固件的 iso_tp.h 一致（isotp_test.py 第 34 到 36 行）
ID_REQ = 0x2E0
ID_RSP = 0x3E0

# ISO-TP 协议控制信息的高 4 位
PCI_SF = 0x00
PCI_FF = 0x10
PCI_CF = 0x20

# 34 服务回包声明的块长是 258，去掉 36 的序号就剩 256（download_test.py 第 41 行）
CHUNK = 256


def fmt(data) -> str:
    """把一条 UDS 报文打成十六进制字符串，无响应显示成“无响应”。"""
    if data is None:
        return "无响应"
    return " ".join(f"{byte:02X}" for byte in data)


def calc_key(seed: bytes) -> bytes:
    """用 4 字节种子算 4 字节密钥，和记录仪固件 uds.c 的 Uds_CalcKey 逐字一致。

    回归锚点：calc_key(11 22 33 44) == B7 30 B8 B8（2026-11-28 由本实现算出）。
    """
    if len(seed) != 4:
        raise ValueError("种子必须 4 字节")
    x = seed[0] | (seed[1] << 8)
    y = seed[2] | (seed[3] << 8)
    for _ in range(2):
        x ^= 0x5A3C
        y ^= 0xA5C3
        a = ((x << 5) | (x >> 11)) & 0xFFFF
        b = ((y << 5) | (y >> 11)) & 0xFFFF
        x = (a + y) & 0xFFFF
        y = (b ^ x) & 0xFFFF
    return bytes([x & 0xFF, (x >> 8) & 0xFF, y & 0xFF, (y >> 8) & 0xFF])


def iso_tp_frames(payload: bytes):
    """把一条报文拆成 ISO-TP 帧，每帧都补齐 8 字节（工程约定不裁短帧）。

    7 字节以内走单帧；更长则首帧带 12 位长度和 6 字节数据，其余每帧 7 字节。
    """
    n = len(payload)
    frames = []

    if n <= 7:
        frame = bytearray(8)
        frame[0] = PCI_SF | n
        frame[1:1 + n] = payload
        frames.append(bytes(frame))
        return frames

    frame = bytearray(8)
    frame[0] = PCI_FF | ((n >> 8) & 0x0F)
    frame[1] = n & 0xFF
    frame[2:8] = payload[0:6]
    frames.append(bytes(frame))

    offset = 6
    sequence = 1
    while offset < n:
        frame = bytearray(8)
        frame[0] = PCI_CF | (sequence & 0x0F)
        chunk = payload[offset:offset + 7]
        frame[1:1 + len(chunk)] = chunk
        frames.append(bytes(frame))
        offset += len(chunk)
        sequence = (sequence + 1) & 0x0F

    return frames


def iso_tp_reassemble(frames) -> bytes:
    """把 ISO-TP 帧拼回一条报文，自检和回环诊断用。

    支持单帧和首帧加连续帧两种；帧不合法、序号不对或长度不够都抛 ValueError。
    """
    frames = list(frames)
    if not frames:
        raise ValueError("没有帧")
    first = bytes(frames[0])
    if not first:
        raise ValueError("第一帧是空帧")
    pci = first[0] & 0xF0
    if pci == PCI_SF:
        n = first[0] & 0x0F
        if n == 0 or n > 7 or len(first) < 1 + n:
            raise ValueError(f"单帧长度不合法：{n}")
        return first[1:1 + n]
    if pci != PCI_FF:
        raise ValueError("第一帧既不是单帧也不是首帧")
    if len(first) < 8:
        raise ValueError("首帧不足 8 字节")
    total = ((first[0] & 0x0F) << 8) | first[1]
    payload = bytearray(first[2:8])
    expect = 1
    for frame in frames[1:]:
        frame = bytes(frame)
        if len(frame) < 8:
            raise ValueError("连续帧不足 8 字节")
        if (frame[0] & 0xF0) != PCI_CF:
            raise ValueError("连续帧标志不对")
        if (frame[0] & 0x0F) != (expect & 0x0F):
            raise ValueError(f"连续帧序号不对，期望 {expect & 0x0F}")
        payload += frame[1:8]
        expect += 1
    if len(payload) < total:
        raise ValueError(f"拼出来只有 {len(payload)} 字节，报文声明 {total} 字节")
    return bytes(payload[:total])


def is_negative(resp: bytes) -> bool:
    """是不是否定响应（7F <服务> <NRC>）。"""
    return len(resp) >= 3 and resp[0] == 0x7F


def is_positive(resp: bytes) -> bool:
    """是不是肯定响应：非空且首字节不是 0x7F。

    这里不核对“服务号加 0x40”，因为本函数只拿到响应、没有请求。
    """
    return bool(resp) and resp[0] != 0x7F


def nrc(resp: bytes):
    """否定响应里的 NRC；不是否定响应返回 None。"""
    return resp[2] if is_negative(resp) else None


def is_pending(resp: bytes) -> bool:
    """是不是“请稍后”响应 7F <服务> 78。"""
    return is_negative(resp) and resp[2] == 0x78


class Uds:
    """UDS 客户端。复用调用方已经建好的 Chan，不用自己开 TCP 连接。"""

    def __init__(self, chan):
        """chan 的生命周期归调用方，这里只借用。"""
        self.ch = chan
        self.last_error = ""

    def wait_alive(self, timeout: float = 40.0) -> None:
        """等记录仪开始周期发帧，等不到抛 RuntimeError 并说明查到什么。

        判据用 Q 里的 rf（网关收到的帧数）在涨。UDS 处理挂在记录仪的
        PROC 任务里，刚上电时它还没跑，这时发 27 会表现成“无响应”。
        诊断沿用 sec_test.py：ack 在涨说明总线上有人发但没人应。
        """
        started = time.time()
        last_rf = None
        first_ack = None
        last_ack = None
        last_q = ""
        while (time.time() - started) < timeout:
            try:
                counters = self.ch.q()
                last_q = str(counters)
                ack = counters.get("ack", 0)
                last_ack = ack
                if first_ack is None:
                    first_ack = ack
                rf = counters.get("rf", 0)
                if last_rf is not None and rf > last_rf:
                    return
                last_rf = rf
            except (OSError, ChanError, KeyError, ValueError):
                pass
            time.sleep(0.5)
        if first_ack is None or last_ack is None:
            ack_delta = 0
        else:
            ack_delta = last_ack - first_ack
        hint = ("总线没人应答，查 CANH/CANL/GND 和两块板的供电"
                if ack_delta > 1000 else "总线是安静的，查记录仪是否卡在 Boot")
        raise RuntimeError(
            f"等了 {timeout:.0f} 秒记录仪还没开始发数据。"
            f"最后一行 Q：{last_q}；ack 增长 {ack_delta}，{hint}")

    def send_only(self, req: bytes) -> None:
        """把一条 UDS 请求拆成 ISO-TP 帧全部发出去，不等响应。"""
        for frame in iso_tp_frames(req):
            self.ch.send_line(f"CAN {ID_REQ:03X} {frame.hex()}")

    def _take_response(self, timeout: float):
        """轮询抓帧槽，返回第一条可用的 UDS 响应；超时返回 None。"""
        started = time.time()
        while (time.time() - started) < timeout:
            data = self.ch.capq()
            if data:
                n = data[0] & 0x0F
                if n == 0 or n > 7 or len(data) < 1 + n:
                    continue
                return data[1:1 + n]
            time.sleep(0.02)
        return None

    def request(self, req: bytes, timeout: float = 1.5) -> bytes | None:
        """发一条 UDS 请求并读回一条响应，超时返回 None。

        只取 ISO-TP 单帧；本工程诊断响应最长 7 字节，够用。
        设置环境变量 UDS_DIAG 时，超时会额外打印抓帧计数到 stderr。
        """
        self.ch.cap(ID_RSP)
        self.send_only(req)
        resp = self._take_response(timeout)
        if resp is None and os.environ.get("UDS_DIAG"):
            try:
                print(f"[DIAG] UDS 超时 {timeout}s，抓帧计数 {self.ch.capn()}",
                      file=sys.stderr)
            except (OSError, ChanError, ValueError):
                pass
        return resp

    def request_final(self, req: bytes, timeout: float = 40.0) -> bytes | None:
        """发一条请求，跳过所有 7F xx 78，返回最后一条响应；超时返回 None。

        擦除和校验例程会先回若干条“请等待”，一条 0x78 只放宽 5 秒，
        所以超时要给够，download_test.py 和 routine_test.py 用的是 30 到 40 秒。
        """
        self.ch.cap(ID_RSP)
        self.send_only(req)
        started = time.time()
        while (time.time() - started) < timeout:
            data = self.ch.capq()
            if data:
                n = data[0] & 0x0F
                if n == 0 or n > 7 or len(data) < 1 + n:
                    continue
                resp = data[1:1 + n]
                if not is_pending(resp):
                    return resp
            time.sleep(0.02)
        return None

    def unlock(self) -> None:
        """默认会话到编程会话再到安全解锁，任何一步不对都抛 RuntimeError。"""
        self.request(bytes.fromhex("1001"))
        resp = self.request(bytes.fromhex("1002"))
        if not (resp and resp[:2] == bytes.fromhex("5002")):
            raise RuntimeError(f"切编程会话失败：{fmt(resp)}")
        resp = self.request(bytes.fromhex("2701"))
        if not (resp and len(resp) == 6 and resp[0] == 0x67 and resp[1] == 0x01):
            raise RuntimeError(f"求种子失败：{fmt(resp)}")
        key = calc_key(resp[2:6])
        resp = self.request(bytes([0x27, 0x02]) + key)
        if resp != bytes.fromhex("6702"):
            raise RuntimeError(f"送密钥失败：{fmt(resp)}")

    def erase_stage(self) -> bool:
        """擦除记录仪的升级暂存区（31 01 FF 00），成功返回 True。"""
        resp = self.request_final(bytes.fromhex("3101FF00"), timeout=40.0)
        return resp == bytes.fromhex("7101FF0000")

    def download(self, data: bytes, chunk: int = CHUNK, progress=None) -> bool:
        """34 请求下载、36 逐块传、37 退出，整包 CRC 对上才算成功。

        chunk 是每块净数据，默认 256；固件声明的块长 258 里，
        有 2 字节是 36 服务的序号。单块失败重发同一序号最多 3 次。
        progress 每传完一块调用一次，参数是 (已发字节, 总字节)。
        """
        if not data:
            return False
        if not 1 <= chunk <= CHUNK:
            raise ValueError(f"chunk 必须在 1 到 {CHUNK} 之间")
        total = len(data)
        crc = crc16_kermit(data)
        n_blocks = (total + chunk - 1) // chunk
        resp = self.request(bytes([0x34, 0x00, 0x44])
                            + (0).to_bytes(4, "big")
                            + total.to_bytes(4, "big"))
        if resp != bytes.fromhex("74200102"):
            return False
        sent = 0
        for index in range(n_blocks):
            block = data[index * chunk:(index + 1) * chunk]
            sequence = (index + 1) & 0xFF
            block_resp = None
            for _attempt in range(3):
                block_resp = self.request(bytes([0x36, sequence]) + block)
                if block_resp == bytes([0x76, sequence]):
                    break
            if block_resp != bytes([0x76, sequence]):
                return False
            sent += len(block)
            if progress is not None:
                progress(min(sent, total), total)
        resp = self.request(bytes([0x37, (crc >> 8) & 0xFF, crc & 0xFF]))
        return resp == b"\x77"

    def verify_stage(self) -> bool:
        """校验升级暂存区（31 01 02 02），镜像完好返回 True。

        回包 71 01 02 02 00 是校验通过；最后一字节 01 表示暂存区是空的。
        """
        resp = self.request_final(bytes.fromhex("31010202"), timeout=40.0)
        return resp == bytes.fromhex("7101020200")

    def reset(self) -> bool:
        """发 11 01 让记录仪复位，复位请求被接受返回 True。"""
        resp = self.request(bytes.fromhex("1101"), timeout=3.0)
        return bool(resp) and resp[:2] == bytes.fromhex("5101")

    def install(self, data: bytes, progress=None) -> bool:
        """端到端升级：等设备醒来、解锁、擦除、下载、校验、复位。

        这里只把镜像送进暂存区并让设备复位，真正安装由 Bootloader 完成。
        连接或协议出错时返回 False，原因写在 self.last_error 里给界面显示。
        """
        self.last_error = ""
        if not data:
            self.last_error = "镜像为空"
            return False
        try:
            self.wait_alive()
            self.unlock()
            if progress is not None:
                progress(0, len(data))
            if not self.erase_stage():
                self.last_error = "擦除暂存区失败（31 01 FF 00 回包不对）"
                return False
            if not self.download(data, progress=progress):
                self.last_error = "下载失败（34、36、37 某一步回包不对）"
                return False
            if not self.verify_stage():
                self.last_error = "暂存镜像校验没通过（31 01 02 02）"
                return False
            if not self.reset():
                self.last_error = "复位请求被拒（11 01）"
                return False
        except (RuntimeError, OSError, ValueError) as exc:
            self.last_error = f"升级中断：{exc}"
            return False
        return True
