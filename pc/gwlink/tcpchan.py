# -*- coding: utf-8 -*-
"""TCP 5000 行协议：一条命令一行，回包也是一行。

命令和回包格式与 F407 固件的 net_tcp.c 一致，写命令之前要先 AUTH。
解析函数分开放在模块级，这样不连网关也能做回归自检（见 selftest.py）。
"""

import select
import socket

__all__ = [
    "HOST",
    "PORT",
    "TOKEN",
    "ChanError",
    "DevError",
    "Chan",
    "parse_kv_fields",
    "parse_q_line",
    "parse_time_line",
    "parse_devn_line",
    "parse_dev_line",
    "parse_capq_line",
    "parse_capq_line_full",
]

HOST = "192.168.1.100"
PORT = 5000

# 必须与 net_tcp.c 的 NET_TCP_TOKEN 一致（isotp_test.py 里也叫 TOKEN）
TOKEN = "CHANGE-ME-TOKEN"


class ChanError(RuntimeError):
    """命令通道层面的错误，比如认证失败、回包格式不认识。"""


class DevError(ChanError):
    """DEV 系列命令的专用错误。

    单独一个类型是为了让界面分得清“固件还没实现 DEV”和“网络连不上”。
    """


def parse_kv_fields(tokens) -> dict:
    """把 ["rf=1", "tx=2"] 这样的片段解析成字典。

    值能转十进制整数就转，转不了就原样留字符串，
    这样固件以后往 Q 行里加非数字字段，上位机不会崩。
    """
    out = {}
    for item in tokens:
        if "=" not in item:
            continue
        key, value = item.split("=", 1)
        try:
            out[key] = int(value)
        except ValueError:
            out[key] = value
    return out


def parse_q_line(line: str) -> dict:
    """解析 Q 回包。

    例：Q rf=1456 tx=1 ok=0 ... txd=1131 解析出 18 个计数字段。
    字段名单以 net_tcp.c 里 Q 分支的 snprintf 为准。
    """
    parts = line.split()
    if len(parts) < 2 or parts[0] != "Q":
        raise ChanError(f"Q 回包不认识：{line!r}")
    return parse_kv_fields(parts[1:])


def parse_time_line(line: str) -> dict:
    """解析 TIME 回包，读时间和写时间都走这里。

    读：TIME unix=.. src=.. cnt=.. trust=.. rec=..
    写成功：TIME OK unix=.. trust=..，结果里多一个 ok=True
    写失败：TIME BAD，返回 {"ok": False}
    """
    parts = line.split()
    if len(parts) < 2 or parts[0] != "TIME":
        raise ChanError(f"TIME 回包不认识：{line!r}")
    head = parts[1]
    if head == "OK":
        result = {"ok": True}
        result.update(parse_kv_fields(parts[2:]))
        return result
    if head == "BAD":
        return {"ok": False}
    return parse_kv_fields(parts[1:])


def parse_devn_line(line: str) -> tuple:
    """解析 DEV 的槽位回包 DEVN <总数> <已占数>，返回两个整数。"""
    parts = line.split()
    if len(parts) != 3 or parts[0] != "DEVN":
        raise DevError(f"DEV 槽位回包不认识：{line!r}")
    try:
        return int(parts[1]), int(parts[2])
    except ValueError as exc:
        raise DevError(f"DEV 槽位回包不是十进制数：{line!r}") from exc


def _parse_dev_extra(tokens, line: str) -> dict:
    """解析 DEV 回包第 14 段起的 key=value 尾巴。

    为什么只收 k=v：协议向前演进就是末尾追加字段，客户端必须容忍；
    出现不带等号的段说明格式真坏了，宁可报错也不能静默吞掉。
    值能转十进制整数就转，转不了留字符串（和 parse_kv_fields 一致）。
    """
    for token in tokens:
        if "=" not in token:
            raise DevError(
                f"DEV 回包尾部有非 key=value 段：{token!r}（{line!r}）")
        if token.split("=", 1)[0] == "":
            raise DevError(f"DEV 回包尾部 key 为空：{line!r}")
    return parse_kv_fields(tokens)


def parse_dev_line(line: str) -> dict:
    """解析某个槽的详情。

    前 13 段按位置解析，槽号、type、dev_class、id、计数、rate_x10、has_info 都是十进制，
    只有 caps 是两位十六进制。id_lo/id_hi 另外补一份 0x 开头的字符串给界面直接显示。

    第 14 段起是固件末尾追加的 key=value，解析进 extra 字典挂在 row 上。
    这样协议以后再加字段不用改这里：2026-11-30 固件加 mm= 把 13 段变 14 段，
    严格校验 13 段曾让三台设备全部读取失败。

    空槽回 DEV <n> EMPTY，只给 slot、name、state 三个键，不补后面的字段。
    越界回 DEV BAD，抛 DevError。
    """
    parts = line.split()
    if len(parts) == 2 and parts[0] == "DEV" and parts[1] == "BAD":
        raise DevError("DEV BAD：槽号越界，或者固件还没实现 DEV 命令")
    if len(parts) == 3 and parts[0] == "DEV" and parts[2] == "EMPTY":
        try:
            slot = int(parts[1])
        except ValueError as exc:
            raise DevError(f"DEV 空槽行的槽号不是十进制数：{line!r}") from exc
        return {"slot": slot, "name": "", "state": "EMP"}
    if len(parts) < 13 or parts[0] != "DEV":
        raise DevError(f"DEV 回包字段数不对（至少 13 段，实际 {len(parts)} 段）：{line!r}")
    extra = _parse_dev_extra(parts[13:], line)
    try:
        id_lo = int(parts[6])
        id_hi = int(parts[7])
        return {
            "slot": int(parts[1]),
            "name": parts[2],
            "state": parts[3],
            "type": int(parts[4]),
            "dev_class": int(parts[5]),
            "id_lo": id_lo,
            "id_hi": id_hi,
            "id_lo_hex": f"0x{id_lo:03X}",
            "id_hi_hex": f"0x{id_hi:03X}",
            "id_range_str": f"0x{id_lo:03X} ~ 0x{id_hi:03X}",
            "frames": int(parts[8]),
            "units": int(parts[9]),
            "rate_x10": int(parts[10]),
            "has_info": int(parts[11]),
            "caps": int(parts[12], 16),
            "extra": extra,
        }
    except ValueError as exc:
        raise DevError(f"DEV 回包里有非数字字段：{line!r}") from exc


def parse_capq_line_full(line: str):
    """解析抓帧回包，返回 (CAN ID, 数据字节)；没抓到返回 None。

    空槽回 NONE；抓到回 RX 3E0 02 7E 00 00 00 00 00 00，
    第二段是 ID，第三段起才是数据。带 ID 是为了让界面自证
    “抓到的帧就是我 CAP 布置的那个”。
    """
    text = line.strip()
    if text == "NONE":
        return None
    parts = text.split()
    if len(parts) < 2 or parts[0] != "RX":
        raise ChanError(f"CAPQ 回包不认识：{line!r}")
    try:
        can_id = int(parts[1], 16)
        data = bytes(int(x, 16) for x in parts[2:])
    except ValueError as exc:
        raise ChanError(f"CAPQ 的 ID 或数据不是十六进制：{line!r}") from exc
    return can_id, data


def parse_capq_line(line: str):
    """解析抓帧回包，只返回数据字节；没抓到返回 None。

    这是 capq() 用的老接口，会丢掉 CAN ID（行为已经冻结）。
    需要 ID 时用 parse_capq_line_full 或 Chan.capq_full。
    """
    full = parse_capq_line_full(line)
    return None if full is None else full[1]


class Chan:
    """TCP 5000 命令通道。构造成功就代表已经通过 AUTH。"""

    def __init__(self, host: str = HOST, port: int = PORT, timeout: float = 3.0):
        """建链并认证。

        认证失败抛 ChanError，不让后面的 CAN 命令以“超时”的形式晚点暴露。
        timeout 同时作用在建链和后续每次读写上，单位秒。
        """
        self.host = host
        self.port = port
        self.timeout = timeout
        self.buf = b""
        # 最近几条对不上前缀的回包。放在这里而不是 cmd 的局部变量：
        # 现场出问题时，界面和脚本能直接看 self.dropped 定位错位。
        self.dropped = []
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            self._auth()
        except Exception:
            self.close()
            raise

    def _auth(self) -> None:
        """建链后马上发 AUTH，回包不是 AUTH OK 就抛 ChanError。"""
        try:
            reply = self.cmd(f"AUTH {TOKEN}", expect="AUTH")
        except OSError as exc:
            raise ChanError(f"认证时连接出错：{exc}") from exc
        if reply != "AUTH OK":
            raise ChanError(f"命令通道认证失败：{reply!r}")

    def send_line(self, text: str) -> None:
        """发一行，自动补换行符。"""
        self.sock.sendall((text + "\n").encode("ascii"))

    def read_line(self) -> str:
        """读一行，去掉行尾空白；对端关闭连接抛 ChanError。"""
        while b"\n" not in self.buf:
            chunk = self.sock.recv(512)
            if not chunk:
                raise ChanError("对端关闭了连接")
            self.buf += chunk
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode("ascii", errors="replace").strip()

    def _drain_input(self) -> None:
        """发送前把通道里已经到达的字节全部丢掉。

        为什么这么写：回包只可能在本条命令发出之后产生，
        发送前还能读到的字节一定属于更早的命令，典型是上一条超时后才到的回包。
        不这么写会怎样：这些行会被本条命令当成自己的回包，错位一直传下去。
        怎么验证：selftest 的 drain 用例，假 socket 查 buf，socketpair 查真字节。
        """
        self.buf = b""
        if self.sock is None:
            return
        try:
            while select.select([self.sock], [], [], 0)[0]:
                if not self.sock.recv(4096):
                    break
        except (OSError, ValueError, TypeError):
            # 关掉的 socket，或者测试里没有文件描述符的假 socket：没有可丢的字节
            return

    def _remember_dropped(self, lines) -> None:
        """留最近 8 条对不上的回包备查，多了从最旧的丢。

        8 这个上限来自 task-19 任务书（2026-11-30）：够看清错位现场，
        又不会让一条持续错位的连接把内存越攒越大。
        """
        self.dropped.extend(lines)
        if len(self.dropped) > 8:
            del self.dropped[:-8]

    def cmd(self, text: str, expect=None, resync: int = 3) -> str:
        """发一行、读一行；给了 expect 就跳过对不上的行。

        为什么要有 expect：固件一条命令回一行，但上一条的回包如果在超时之后
        才到，就会顶到下一条命令头上，从此每条命令都读上一条的答案。
        expect 可以是字符串前缀，也可以是前缀元组；None 表示老行为，读到什么给什么。
        连续 resync 行都对不上就抛 ChanError，错误信息里带上这一轮丢弃的行。
        """
        self._drain_input()
        self.send_line(text)
        if expect is None:
            return self.read_line()
        stale = []
        for _ in range(max(1, int(resync))):
            line = self.read_line()
            if line.startswith(expect):
                return line
            stale.append(line)
            self._remember_dropped([line])
        raise ChanError(
            "命令 %r 连续 %d 行对不上前缀 %r，丢弃的行：%r"
            % (text, len(stale), expect, stale))

    def close(self) -> None:
        """关连接，可以重复调用。"""
        try:
            self.sock.close()
        except OSError:
            pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def ping(self) -> bool:
        """PING 冒烟，回 PONG 为 True。"""
        return self.cmd("PING", expect="PONG") == "PONG"

    def q(self) -> dict:
        """读一行链路计数。"""
        return parse_q_line(self.cmd("Q", expect="Q "))

    def time(self) -> dict:
        """读网关的钟、时钟源、校准次数和记录仪报上来的时间。"""
        return parse_time_line(self.cmd("TIME", expect="TIME"))

    def dev_max(self) -> int:
        """槽位总数，来自 DEV 回包的 DEVN <总数> <已占数>。"""
        try:
            reply = self.cmd("DEV", expect="DEV")
        except OSError as exc:
            raise DevError(
                f"DEV 没有回包（固件可能还没实现 DEV 命令）：{exc}") from exc
        return parse_devn_line(reply)[0]

    def dev_used(self) -> int:
        """已占槽数。"""
        try:
            reply = self.cmd("DEV", expect="DEV")
        except OSError as exc:
            raise DevError(
                f"DEV 没有回包（固件可能还没实现 DEV 命令）：{exc}") from exc
        return parse_devn_line(reply)[1]

    def dev(self, slot: int) -> dict:
        """读一个槽的详情。

        槽号越界、固件回 DEV BAD、或者根本没有回包，都抛 DevError。
        used==0 的空槽返回只有 slot/name/state 的字典，state 为 EMP。
        """
        try:
            reply = self.cmd(f"DEV {int(slot)}", expect="DEV")
        except OSError as exc:
            raise DevError(
                f"DEV {slot} 没有回包（固件可能还没实现 DEV 命令）：{exc}") from exc
        return parse_dev_line(reply)

    def set_time(self, unix_s: int) -> dict:
        """把网关的钟拨到 unix_s 秒。

        成功返回带 ok=True 的字典；被拒或回包不认识抛 ChanError。
        """
        try:
            reply = self.cmd(f"TIME {int(unix_s)}", expect="TIME")
        except OSError as exc:
            raise ChanError(f"对时没有回包：{exc}") from exc
        result = parse_time_line(reply)
        if not result.get("ok"):
            raise ChanError(f"网关拒绝了对时：{reply!r}")
        return result

    def cap(self, can_id: int) -> None:
        """布置抓帧，会先清掉上一次抓到的帧。

        固件的 CAP 只收 3 位十六进制，也就是 11 位标准帧 ID，
        超出范围在这里就拦下，免得发出去被固件当成坏命令。
        """
        can_id = int(can_id)
        if not 0 <= can_id <= 0xFFF:
            raise ValueError(f"CAP 只支持 0 到 0xFFF 的 CAN ID：{can_id}")
        # expect 已经把“回包必须 CAP 开头”这件事包进通道，不用再手动判一次
        self.cmd(f"CAP {can_id:03X}", expect="CAP")

    def capq_full(self) -> tuple[int, bytes] | None:
        """读回抓帧槽，返回 (can_id, data)；没抓到返回 None。

        和 capq() 的区别只有一点：连 CAN ID 一起给。
        界面应该用这个，拿到 ID 后和自己 CAP 布置的比一遍，
        不一致就丢弃并告警，免得显示成别的设备的帧。
        """
        try:
            reply = self.cmd("CAPQ", expect=("RX", "NONE"))
        except OSError as exc:
            raise ChanError(f"CAPQ 没有回包：{exc}") from exc
        return parse_capq_line_full(reply)

    def capq(self) -> bytes | None:
        """读回抓帧槽；没抓到返回 None，抓到返回一帧字节。

        这是已经冻结的老接口，只给数据不给 ID；要 ID 用 capq_full。
        """
        full = self.capq_full()
        return None if full is None else full[1]

    def capn(self) -> int:
        """抓帧计数器，长例程期间靠它判断收到过几帧。

        net_tcp.c 的 CAPN 分支回的是 "N <计数>"，所以 expect 用 "N "。
        """
        reply = self.cmd("CAPN", expect="N ")
        parts = reply.split()
        if len(parts) != 2 or parts[0] != "N":
            raise ChanError(f"CAPN 回包不认识：{reply!r}")
        try:
            return int(parts[1])
        except ValueError as exc:
            raise ChanError(f"CAPN 计数不是十进制数：{reply!r}") from exc
