# -*- coding: utf-8 -*-
"""CRC-16/KERMIT，协议库的公共校验函数。

契约来源 design.md 第 4.1 节。实现照抄 isotp_test.py 的 crc16_kermit，
和 flash_app.py、recorder_gui.pyw 里的同名函数逐字节一致。
固件侧对应 Hardware\\Crc16.c 的 Crc16_Kermit。
"""

__all__ = ["crc16_kermit"]


def crc16_kermit(data: bytes) -> int:
    """算 CRC-16/KERMIT，返回 0 到 0xFFFF 的整数。

    算法：反射多项式 0x8408，初值 0，无输出异或。
    锚点：ASCII 数字串 1~9 的 CRC 应为 0x2189（design.md 第 4.1 节）。
    """
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0x8408
            else:
                crc >>= 1
    return crc & 0xFFFF
