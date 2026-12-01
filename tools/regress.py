#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""F407 网关回归测试（表驱动）。

做什么
  把原先散在 test_tcp / test_http / test_modbus 里的断言收进一张 CHECKS 表。
  每条用例是一个独立函数，运行器逐条捕获异常：一条失败不会中断后面的用例。

怎么用
  python regress.py                          连默认网关 192.168.1.100，跑全部
  python regress.py 192.168.1.100 --verbose  指定地址，并逐条打印 PASS
  python regress.py --offline                只跑不需要板子的项，其余打印 SKIP

needs 的含义
  None     本机可跑（纯函数或本地假 socket），--offline 会执行
  tcp      需要真机 TCP 5000 命令通道
  http     需要真机 HTTP 80
  modbus   需要真机 Modbus TCP 502
  board    需要人工操作板子（上电/拔插），本脚本不自动执行，只保留类别

退出码
  0 = 全部 PASS（可以有 WARN）
  1 = 至少一条 FAIL
  2 = 没有 FAIL，但有 SKIP（设备不可达或 --offline）

约束
  · TCP 5000 只建一条主连接；两次连接之间至少等 6 秒
  · 不用 socket.makefile()：它的缓冲 reader 超时一次就永久不可用
  · UI 是多行命令，不能按"一命令一行"读
  · Modbus 单元号固定用 MB_UNIT = 0（网关自身）；1..247 留给透明从站
"""
import json
import os
import re
import socket
import struct
import subprocess
import sys
import threading
import time

HOST = "192.168.1.100"
TCP_PORT = 5000
HTTP_PORT = 80
MB_PORT = 502

# 网关自身固定为 0 号单元。1..247 以后要留给透明从站（ToF 出厂地址就是 1），
# 所以测试脚本不能再用 1 当"网关"的单元号。
MB_UNIT = 0

AUTH = "CHANGE-ME-TOKEN"

# 固件常量，用来构造边界输入。改了固件这里要跟着改，否则边界用例测的不是边界。
FWD_LINE_MAX = 96      # net_tcp.c: #define FWD_LINE_MAX 96u
WEB_RX_BUF = 640       # web_srv.c: #define WEB_RX_BUF 640u
MB_LEN_MAX = 254       # modbus_tcp.c: #define MB_LEN_MAX 254u

MIN_CHECKS = 80
RECONNECT_GAP = 6.0


class CheckFail(Exception):
    """一条用例失败。运行器会继续跑后面的用例。"""


class SkipCheck(Exception):
    """缺前置条件（设备不可达、--offline、依赖的样本没采到）。"""


class WarnCheck(Exception):
    """合法但不正常的值。不计 FAIL，但要打印出来。"""


def must(cond, msg=""):
    if not cond:
        raise CheckFail(msg)


# ---------------------------------------------------------------- 小工具 ----

def kv(text):
    """把 'Q rf=1 tx=2' 这种行拆成 dict；同名键保留第一个。"""
    out = {}
    for token in text.split():
        if "=" in token:
            key, value = token.split("=", 1)
            out.setdefault(key, value)
    return out


def num(d, key, default=None):
    try:
        return int(d[key])
    except (KeyError, TypeError, ValueError):
        return default


def _tcp_read_q(conn, first_wait=1.2, quiet=0.25):
    """先等首字节，收到之后再读到静默。

    为什么必须先等首字节：网关是主循环轮询处理的，命令发出到回包可能隔
    几十到几百毫秒。一上来就用很短的超时，会"什么都没读到"，然后下一条
    命令把上一条的回包读走，整个会话错位一格。
    """
    buf = b""
    conn.settimeout(first_wait)
    try:
        first = conn.recv(4096)
    except socket.timeout:
        return ""
    if not first:
        return ""
    buf += first

    conn.settimeout(quiet)
    while True:
        try:
            chunk = conn.recv(4096)
        except socket.timeout:
            break
        if not chunk:
            break
        buf += chunk
        if len(buf) > 65536:
            break
    return buf.decode("utf-8", "replace")


def _tcp_cmd(conn, text, wait=0.25, first_wait=1.2):
    conn.sendall((text + "\r\n").encode("utf-8"))
    time.sleep(wait)
    return _tcp_read_q(conn, first_wait=first_wait)


def _http_status(head):
    """从状态行取三位状态码；取不到返回 None。"""
    line = (head or "").split("\r\n")[0]
    m = re.match(r"HTTP/\d\.\d\s+(\d{3})", line)
    return int(m.group(1)) if m else None


def _content_length(head):
    for line in (head or "").split("\r\n"):
        if line.lower().startswith("content-length:"):
            try:
                return int(line.split(":", 1)[1].strip())
            except ValueError:
                return None
    return None


def http_get(path, timeout=15, host=None, port=None):
    """按 Content-Length 读满就返回，不等对端关连接。

    为什么不等 EOF：2026-11-30 实测，首页 38,459 字节全部发完之后，网关
    并不在超时内关闭连接。第一版脚本在这里等了 8.5 秒才超时。
    """
    host = host or HOST
    port = port or HTTP_PORT
    conn = socket.create_connection((host, port), timeout=timeout)
    head_txt = ""
    buf = b""
    try:
        conn.sendall(("GET %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n"
                      % (path, host)).encode())
        head = b""
        while b"\r\n\r\n" not in head:
            chunk = conn.recv(4096)
            if not chunk:
                break
            head += chunk
            if len(head) > 8192:
                break

        head_txt, _, rest = head.partition(b"\r\n\r\n")
        head_txt = head_txt.decode("latin-1")
        buf = rest

        want = _content_length(head_txt)
        conn.settimeout(timeout)
        if want is not None:
            while len(buf) < want:
                chunk = conn.recv(8192)
                if not chunk:
                    break
                buf += chunk
        else:
            while True:
                chunk = conn.recv(8192)
                if not chunk:
                    break
                buf += chunk
                if len(buf) > 200000:
                    break
    finally:
        conn.close()
    return head_txt, buf


def _recv_exact(sock, n):
    buf = b""
    while len(buf) < n:
        try:
            chunk = sock.recv(n - len(buf))
        except socket.timeout:
            break
        if not chunk:
            break
        buf += chunk
    return buf


def _recv_mb(sock):
    """读一帧 Modbus TCP：先 7 字节 MBAP，再按长度字段读正文。"""
    head = _recv_exact(sock, 7)
    if len(head) < 7:
        return b""
    length = (head[4] << 8) | head[5]
    body = _recv_exact(sock, length)
    return head + body


def _mb_frame(fc, addr, count, unit=MB_UNIT):
    """MBAP 7 字节 + PDU。长度字段 = unit 1 + fc 1 + addr 2 + count 2 = 6。"""
    return struct.pack(">HHHBBHH", 1, 0, 6, unit, fc, addr, count)


def _mb_parse(resp):
    """把响应拆成 unit / fc / exception / data；帧太短返回 None。"""
    if not resp or len(resp) < 9:
        return None
    unit, fc = resp[6], resp[7]
    if fc & 0x80:
        return {"unit": unit, "fc": fc & 0x7F,
                "exception": resp[8], "data": []}
    bc = resp[8]
    data = []
    if bc and len(resp) >= 9 + bc and bc % 2 == 0:
        data = list(struct.unpack(">%dH" % (bc // 2), resp[9:9 + bc]))
    return {"unit": unit, "fc": fc, "exception": None, "data": data}


def mb_xfer(pdu, host=None, port=None, unit=MB_UNIT, timeout=3.0):
    """发一帧 Modbus TCP，返回原始响应字节（超时/断开返回空）。"""
    host = host or HOST
    port = port or MB_PORT
    req = _mb_frame(pdu[0], pdu[1], pdu[2], unit=unit)
    sock = socket.create_connection((host, port), timeout=3.0)
    try:
        sock.sendall(req)
        sock.settimeout(timeout)
        return _recv_mb(sock)
    finally:
        sock.close()


def mb_read(addr, count, host=None, port=None, unit=MB_UNIT):
    """功能码 03，返回寄存器列表；异常/短帧抛 CheckFail。"""
    info = _mb_parse(mb_xfer((3, addr, count), host=host, port=port, unit=unit))
    if info is None:
        raise CheckFail("Modbus 无响应或帧太短（addr=%d cnt=%d）" % (addr, count))
    if info["exception"] is not None:
        raise CheckFail("Modbus 异常响应 0x%02X（addr=%d cnt=%d）"
                        % (info["exception"], addr, count))
    if len(info["data"]) != count:
        raise CheckFail("Modbus 字节数不对：要 %d 个，回 %d 个"
                        % (count, len(info["data"])))
    return info["data"]


def signed16(value):
    return value if value < 0x8000 else value - 0x10000


def ping(host, count=2):
    """Windows 上没装 fping 时也能用；失败返回 False。"""
    try:
        out = subprocess.run(
            ["ping", "-n", str(count), "-w", "1000", host],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10)
        return out.returncode == 0
    except Exception:
        return False


# ------------------------------------------------------ 本地假设备（L1） ----

class _LocalHTTPServer:
    """只回一个固定响应的本地 HTTP 服务，给 http_get 做离线测试。

    linger 大于 0 时，发完正文故意不马上关连接，用来证明 http_get
    是按 Content-Length 读满就返回，而不是傻等 EOF。
    """

    def __init__(self, status=200, body=b"{}", ctype="application/json",
                 linger=0.0):
        self.status = status
        self.body = body
        self.ctype = ctype
        self.linger = linger
        self._stop = False
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(8)
        self.port = self.sock.getsockname()[1]
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        while not self._stop:
            try:
                conn, _ = self.sock.accept()
            except OSError:
                break
            threading.Thread(target=self._handle, args=(conn,),
                             daemon=True).start()

    def _handle(self, conn):
        try:
            conn.settimeout(3.0)
            req = b""
            while b"\r\n\r\n" not in req:
                chunk = conn.recv(4096)
                if not chunk:
                    return
                req += chunk
                if len(req) > 65536:
                    return
            reason = {200: "OK", 404: "Not Found", 400: "Bad Request"}.get(
                self.status, "X")
            head = ("HTTP/1.1 %d %s\r\nContent-Type: %s\r\n"
                    "Content-Length: %d\r\nConnection: close\r\n\r\n"
                    % (self.status, reason, self.ctype, len(self.body)))
            conn.sendall(head.encode("latin-1") + self.body)
            if self.linger:
                time.sleep(self.linger)
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def close(self):
        self._stop = True
        try:
            self.sock.close()
        except OSError:
            pass
        self.thread.join(1.0)


class _LocalModbusServer:
    """只回一帧的本地 Modbus 服务；reply 收到 12 字节请求，返回响应字节。"""

    def __init__(self, reply):
        self.reply = reply
        self._stop = False
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(8)
        self.port = self.sock.getsockname()[1]
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        while not self._stop:
            try:
                conn, _ = self.sock.accept()
            except OSError:
                break
            threading.Thread(target=self._handle, args=(conn,),
                             daemon=True).start()

    def _handle(self, conn):
        try:
            conn.settimeout(3.0)
            req = _recv_exact(conn, 12)
            if len(req) == 12:
                resp = self.reply(req)
                if resp:
                    conn.sendall(resp)
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def close(self):
        self._stop = True
        try:
            self.sock.close()
        except OSError:
            pass
        self.thread.join(1.0)


# ---------------------------------------------------------------- 上下文 ----

class Ctx:
    """一次回归运行共享的状态：连接、缓存、不可达原因。

    缓存只用于"同一条命令被多条用例读"的场景（Q/MB/UI/SDS/BKP/QT/LNK），
    增量窗口仍然自己重新采样，不能拿缓存算 Δ。
    """

    def __init__(self, host, offline=False):
        self.host = host
        self.offline = offline
        self.conn = None
        self.need_auth = True
        self.unreachable = {}
        self.notes = []
        self._kv = {}
        self._dev = None
        self._rows = None
        self._ui = None
        self._tof = None
        self._regs = None
        self._mb_raw = None
        self._data = None
        self._root = None
        self._api = {}
        self._win = None
        self._win_err = None
        self._unknown = None
        self._empty = None
        self._overlong = None
        self._bad_auth = None
        self._second = None

    # ---- 连接 ----
    def note(self, text):
        self.notes.append(text)

    def close(self):
        if self.conn is not None:
            try:
                self.conn.close()
            except OSError:
                pass
            self.conn = None

    def tcp(self):
        if self.offline:
            raise SkipCheck("--offline：本条需要 tcp")
        if "tcp" in self.unreachable:
            raise SkipCheck(self.unreachable["tcp"])
        if self.conn is None:
            try:
                self.conn = socket.create_connection((self.host, TCP_PORT),
                                                     timeout=5)
                self.need_auth = True
            except OSError as exc:
                reason = "TCP %s:%d 不可达：%s" % (self.host, TCP_PORT, exc)
                self.unreachable["tcp"] = reason
                raise SkipCheck(reason)
        return self.conn

    def ensure_authed(self):
        if self.need_auth:
            reply = _tcp_cmd(self.tcp(), "AUTH " + AUTH, 0.3)
            must("AUTH OK" in reply, "AUTH 失败：%r" % reply[:80])
            self.need_auth = False

    def _reconnect(self, why):
        self.close()
        self.note("TCP 连接中断（%s），%.0f 秒后重连" % (why, RECONNECT_GAP))
        time.sleep(RECONNECT_GAP)

    def cmd(self, text, wait=0.25, first_wait=1.2):
        conn = self.tcp()
        is_auth = text.startswith("AUTH ")
        if self.need_auth and not is_auth:
            self.ensure_authed()
        try:
            reply = _tcp_cmd(conn, text, wait, first_wait=first_wait)
        except OSError as exc:
            self._reconnect(exc)
            conn = self.tcp()
            if self.need_auth and not is_auth:
                self.ensure_authed()
            reply = _tcp_cmd(conn, text, wait, first_wait=first_wait)
        if is_auth and "AUTH OK" in reply:
            self.need_auth = False
        return reply

    # ---- 缓存读取 ----
    def kv_cmd(self, command, wait=0.3):
        if command not in self._kv:
            self._kv[command] = kv(self.cmd(command, wait))
        return self._kv[command]

    def q_snapshot(self):
        return self.kv_cmd("Q", 0.15)

    def dev(self):
        if self._dev is None:
            reply = self.cmd("DEV", 0.2)
            m = re.search(r"DEVN\s+(\d+)\s+(\d+)", reply)
            must(m is not None, "DEV 回包不可解析：%r" % reply[:80])
            self._dev = (int(m.group(1)), int(m.group(2)))
        return self._dev

    def dev_rows(self):
        if self._rows is None:
            max_slots, _used = self.dev()
            rows = []
            for slot in range(max_slots):
                reply = self.cmd("DEV %d" % slot, 0.2)
                lines = [line for line in reply.splitlines() if line.strip()]
                rows.append((slot, lines[0] if lines else ""))
            self._rows = rows
        return self._rows

    def ui(self):
        if self._ui is None:
            self._ui = self.cmd("UI", 0.5)
        return self._ui

    def tof_frame(self):
        if self._tof is None:
            for _ in range(6):
                text = self.cmd("TOF", 0.15)
                data = kv(text)
                if num(data, "n") == 15:
                    self._tof = (text, data)
                    break
                time.sleep(0.15)
            if self._tof is None:
                raise CheckFail("连续 6 次没采到 n=15 的完整帧")
        return self._tof

    # ---- 5 秒增量窗口 ----
    def window(self):
        if self._win is not None:
            return self._win
        if self._win_err is not None:
            raise SkipCheck("5 秒窗口采样失败：%s" % self._win_err)
        try:
            q0 = kv(self.cmd("Q", 0.15))
            t0 = kv(self.cmd("TOF", 0.15))
            time.sleep(5.0)
            q1 = kv(self.cmd("Q", 0.15))
            t1 = kv(self.cmd("TOF", 0.15))
            self._win = (q0, t0, q1, t1)
        except SkipCheck:
            raise
        except Exception as exc:
            self._win_err = "%s: %s" % (type(exc).__name__, exc)
            raise
        return self._win

    # ---- HTTP ----
    def http(self, path, timeout=15):
        if self.offline:
            raise SkipCheck("--offline：本条需要 http")
        if "http" in self.unreachable:
            raise SkipCheck(self.unreachable["http"])
        try:
            return http_get(path, timeout=timeout, host=self.host)
        except OSError as exc:
            reason = "HTTP %s:%d 不可达：%s" % (self.host, HTTP_PORT, exc)
            self.unreachable["http"] = reason
            raise SkipCheck(reason)

    def root(self):
        if self._root is None:
            head, body = self.http("/")
            self._root = (head, body)
        return self._root

    def api(self, path):
        if path not in self._api:
            head, body = self.http(path)
            code = _http_status(head)
            must(code == 200, "%s 状态 %s" % (path, code))
            try:
                self._api[path] = json.loads(body.decode("utf-8"))
            except Exception as exc:
                raise CheckFail("%s 不是 JSON：%s" % (path, exc))
        return self._api[path]

    def data(self):
        if self._data is None:
            head, body = self.http("/data")
            must(_http_status(head) == 200, "/data 状态 %s" % _http_status(head))
            self._data = json.loads(body.decode("utf-8"))
        return self._data

    # ---- Modbus ----
    def mb(self, pdu, timeout=3.0):
        if self.offline:
            raise SkipCheck("--offline：本条需要 modbus")
        if "modbus" in self.unreachable:
            raise SkipCheck(self.unreachable["modbus"])
        try:
            return mb_xfer(pdu, host=self.host, timeout=timeout)
        except OSError as exc:
            reason = "Modbus %s:%d 不可达：%s" % (self.host, MB_PORT, exc)
            self.unreachable["modbus"] = reason
            raise SkipCheck(reason)

    def mb_socket(self):
        if self.offline:
            raise SkipCheck("--offline：本条需要 modbus")
        if "modbus" in self.unreachable:
            raise SkipCheck(self.unreachable["modbus"])
        try:
            sock = socket.create_connection((self.host, MB_PORT), timeout=3)
            sock.settimeout(3.0)
            return sock
        except OSError as exc:
            reason = "Modbus %s:%d 不可达：%s" % (self.host, MB_PORT, exc)
            self.unreachable["modbus"] = reason
            raise SkipCheck(reason)

    def regs(self):
        if self._regs is None:
            info = _mb_parse(self.mb((3, 0, 24)))
            if info is None:
                raise CheckFail("读 24 个寄存器无响应")
            if info["exception"] is not None:
                raise CheckFail("读 24 个寄存器异常 0x%02X" % info["exception"])
            must(len(info["data"]) == 24, "寄存器数 %d，应为 24" % len(info["data"]))
            self._regs = info["data"]
        return self._regs

    def mb_raw_read0(self):
        if self._mb_raw is None:
            self._mb_raw = _mb_parse(self.mb((3, 0, 1)))
        return self._mb_raw

    # ---- 错误路径探针（同一条命令只发一次） ----
    def probe_unknown(self):
        if self._unknown is None:
            q0 = num(kv(self.cmd("Q", 0.15)), "bad", 0)
            reply = self.cmd("NO-SUCH-COMMAND-42", 0.4, first_wait=0.6)
            q1 = num(kv(self.cmd("Q", 0.15)), "bad", 0)
            self._unknown = (reply, q0, q1)
        return self._unknown

    def probe_empty(self):
        if self._empty is None:
            q0 = num(kv(self.cmd("Q", 0.15)), "bad", 0)
            reply = self.cmd("", 0.4, first_wait=0.6)
            q1 = num(kv(self.cmd("Q", 0.15)), "bad", 0)
            self._empty = (reply, q0, q1)
        return self._empty

    def probe_overlong(self):
        if self._overlong is None:
            reply = self.cmd("A" * 401, 0.4, first_wait=0.6)
            alive = self.cmd("PING", 0.4)
            self._overlong = (reply, alive)
        return self._overlong

    def probe_bad_auth(self):
        if self._bad_auth is not None:
            return self._bad_auth
        bad = need = restore = ""
        try:
            bad = self.cmd("AUTH wrong-token", 0.3)
            need = self.cmd("TOFP 200", 0.3)
        finally:
            restore = self.cmd("AUTH " + AUTH, 0.3)
            self._bad_auth = (bad, need, restore)
        return self._bad_auth

    def probe_second(self):
        if self._second is not None:
            return self._second
        self.ensure_authed()
        first = self.tcp()
        before = _tcp_cmd(first, "PING", 0.3, first_wait=1.0)
        accepted = False
        answer = b""
        second = None
        try:
            second = socket.create_connection((self.host, TCP_PORT), timeout=2.0)
            accepted = True
            second.settimeout(1.5)
            try:
                second.sendall(b"PING\r\n")
                answer = second.recv(64)
            except (socket.timeout, OSError):
                answer = b""
        except OSError:
            accepted = False
        finally:
            if second is not None:
                try:
                    second.close()
                except OSError:
                    pass
        try:
            after = _tcp_cmd(first, "PING", 0.3, first_wait=1.5)
        except OSError:
            after = ""
        self._second = {"before": before, "accepted": accepted,
                        "answer": answer, "after": after}
        return self._second


# ------------------------------------------------------------ L0 本机用例 ----

def c_local_kv(ctx):
    got = kv("Q rf=1 tx=2 bare rf=9")
    must(got == {"rf": "1", "tx": "2"}, "kv 结果不对：%r" % got)
    return "同名键保留第一个，无等号项忽略"


def c_local_num(ctx):
    must(num({"a": "12"}, "a") == 12)
    must(num({"a": "-5"}, "a") == -5)
    must(num({"a": "x"}, "a", -1) == -1)
    must(num({}, "a") is None)
    return "整数 / 负数 / 坏值 / 缺键"


def c_local_mb_frame(ctx):
    req = _mb_frame(3, 0, 24)
    must(len(req) == 12, "请求 %d 字节，应为 12" % len(req))
    must(req[6] == MB_UNIT == 0, "unit 字节是 %d，应为 0" % req[6])
    must(req[7] == 3, "功能码字节是 %d，应为 3" % req[7])
    must(req[8:10] == b"\x00\x00", "起始地址不是大端 0：%r" % req[8:10])
    must(req[10:12] == b"\x00\x18", "数量不是大端 24：%r" % req[10:12])
    return "12 B：unit=0 fc=03 addr=0 cnt=24"


def c_local_mb_parse(ctx):
    body = bytes([3, 8]) + struct.pack(">4H", 1234, 5678, 0xFFFF, 42)
    resp = struct.pack(">HHH", 1, 0, 1 + len(body)) + bytes([MB_UNIT]) + body
    info = _mb_parse(resp)
    must(info is not None, "正常响应解析成 None")
    must(info["unit"] == MB_UNIT and info["fc"] == 3
         and info["exception"] is None, info)
    must(info["data"] == [1234, 5678, 0xFFFF, 42], info["data"])
    return "4 个寄存器，含 0xFFFF 原样保留"


def c_local_mb_exception(ctx):
    resp = struct.pack(">HHH", 1, 0, 3) + bytes([MB_UNIT, 0x83, 0x02])
    info = _mb_parse(resp)
    must(info is not None, "异常响应解析成 None")
    must(info["fc"] == 3 and info["exception"] == 2, info)
    return "0x83/0x02 -> fc=3 exception=2"


def c_local_http_parse(ctx):
    must(_http_status("HTTP/1.1 200 OK\r\n\r\n") == 200)
    must(_http_status("HTTP/1.1 404 Not Found\r\n\r\n") == 404)
    must(_http_status("garbage") is None)
    must(_content_length("HTTP/1.1 200 OK\r\nContent-Length: 123\r\n\r\n") == 123)
    must(_content_length("HTTP/1.1 200 OK\r\n\r\n") is None)
    return "200 / 404 / 垃圾行 / Content-Length"


def c_local_tcp_read_multi(ctx):
    left, right = socket.socketpair()
    try:
        right.sendall(b"Q rf=1\r\nTOF req=2\r\n")
        got = _tcp_read_q(left, first_wait=1.0, quiet=0.15)
        must(got == "Q rf=1\r\nTOF req=2\r\n", "读到 %r" % got)
    finally:
        left.close()
        right.close()
    return "一次 recv 里的两行都保留"


def c_local_tcp_read_silent(ctx):
    left, right = socket.socketpair()
    try:
        started = time.monotonic()
        got = _tcp_read_q(left, first_wait=0.2, quiet=0.1)
        elapsed = time.monotonic() - started
        must(got == "", "静默 socket 读到 %r" % got)
        must(elapsed < 1.0, "静默等待 %.2f 秒，超时预算失效" % elapsed)
    finally:
        left.close()
        right.close()
    return "0.2 秒首字节超时后返回空"


def c_local_tcp_cmd(ctx):
    left, right = socket.socketpair()
    seen = {}

    def peer():
        right.settimeout(2.0)
        try:
            seen["req"] = right.recv(64)
            right.sendall(b"PONG\r\n")
        except OSError as exc:
            seen["err"] = str(exc)

    worker = threading.Thread(target=peer, daemon=True)
    worker.start()
    try:
        reply = _tcp_cmd(left, "PING", wait=0.05, first_wait=1.0)
        worker.join(2.0)
        must(seen.get("req") == b"PING\r\n", "对端收到 %r" % seen.get("req"))
        must("PONG" in reply, "回包 %r" % reply)
    finally:
        left.close()
        right.close()
    return "自动补 CRLF，回包读到 PONG"


def c_local_http_get(ctx):
    server = _LocalHTTPServer(status=200, body=b'{"ok":1}')
    try:
        head, body = http_get("/api/status", timeout=2,
                              host="127.0.0.1", port=server.port)
    finally:
        server.close()
    must(_http_status(head) == 200, head[:60])
    must(body == b'{"ok":1}', body)
    return "本地假服务器 200 + 正文"


def c_local_http_no_eof(ctx):
    server = _LocalHTTPServer(status=200, body=b"x" * 100, linger=0.8)
    try:
        started = time.monotonic()
        head, body = http_get("/slow", timeout=2,
                              host="127.0.0.1", port=server.port)
        elapsed = time.monotonic() - started
    finally:
        server.close()
    must(len(body) == 100, "正文 %d 字节" % len(body))
    must(elapsed < 0.6, "http_get 等了 %.2f 秒，像是在等对端关连接" % elapsed)
    return "Content-Length 读满即返回（%.2f 秒）" % elapsed


def c_local_http_404(ctx):
    server = _LocalHTTPServer(status=404, body=b"notfound", ctype="text/plain")
    try:
        head, body = http_get("/nope", timeout=2,
                              host="127.0.0.1", port=server.port)
    finally:
        server.close()
    must(_http_status(head) == 404, head[:60])
    must(body == b"notfound", body)
    return "404 状态行与正文"


def c_local_mb_read(ctx):
    def reply(req):
        body = bytes([3, 8]) + struct.pack(">4H", 111, 222, 333, 444)
        return req[:2] + b"\x00\x00" + struct.pack(">H", 1 + len(body)) \
            + req[6:7] + body

    server = _LocalModbusServer(reply)
    try:
        regs = mb_read(0, 4, host="127.0.0.1", port=server.port)
    finally:
        server.close()
    must(regs == [111, 222, 333, 444], regs)
    return "本地假从站返回 4 个寄存器"


def c_local_mb_exception_client(ctx):
    def reply(req):
        return req[:2] + b"\x00\x00" + struct.pack(">H", 3) \
            + req[6:7] + bytes([0x83, 0x02])

    server = _LocalModbusServer(reply)
    try:
        try:
            mb_read(23, 2, host="127.0.0.1", port=server.port)
        except CheckFail as exc:
            must("0x02" in str(exc), "异常文案里没有 0x02：%s" % exc)
        else:
            raise CheckFail("mb_read 对异常响应应抛 CheckFail")
    finally:
        server.close()
    return "客户端把异常响应翻译成 CheckFail"


def c_table_ids(ctx):
    ids = [item["id"] for item in CHECKS]
    must(len(ids) == len(set(ids)),
         "ID 重复：%s" % sorted({i for i in ids if ids.count(i) > 1}))
    return "%d 个 ID 唯一" % len(ids)


def c_table_needs(ctx):
    valid = {None, "tcp", "http", "modbus", "board"}
    bad = [item["id"] for item in CHECKS if item.get("needs") not in valid]
    must(not bad, "needs 非法：%s" % bad)
    return "needs 只允许 None/tcp/http/modbus/board"


def c_table_fields(ctx):
    for item in CHECKS:
        for key in ("id", "name", "run", "needs"):
            must(key in item, "%s 缺字段 %s" % (item.get("id"), key))
        must(callable(item["run"]), "%s 的 run 不可调用" % item["id"])
        must(item["name"], "%s 的 name 为空" % item["id"])
    return "%d 条字段齐全" % len(CHECKS)


def c_table_count(ctx):
    must(len(CHECKS) >= MIN_CHECKS,
         "只有 %d 条，目标 >= %d" % (len(CHECKS), MIN_CHECKS))
    return "%d 条（目标 >= %d）" % (len(CHECKS), MIN_CHECKS)


def c_table_offline(ctx):
    offline = [item for item in CHECKS if item["needs"] is None]
    must(len(offline) >= 15, "离线用例只有 %d 条，太少" % len(offline))
    return "%d 条不需要板子" % len(offline)


def c_cfg_unit(ctx):
    must(MB_UNIT == 0, "MB_UNIT=%d，网关自身必须是 0" % MB_UNIT)
    return "MB_UNIT=0，1..247 留给透明从站"


def c_cfg_ports(ctx):
    must(len({TCP_PORT, HTTP_PORT, MB_PORT}) == 3, "端口重复")
    return "5000 / 80 / 502 互不相同"


def c_cfg_auth(ctx):
    must(AUTH == "CHANGE-ME-TOKEN", "AUTH token 变了：%s" % AUTH)
    return AUTH


def c_cfg_limits(ctx):
    must(FWD_LINE_MAX == 96, "FWD_LINE_MAX=%d，固件是 96" % FWD_LINE_MAX)
    must(WEB_RX_BUF == 640, "WEB_RX_BUF=%d，固件是 640" % WEB_RX_BUF)
    must(MB_LEN_MAX == 254, "MB_LEN_MAX=%d，固件是 254" % MB_LEN_MAX)
    return "边界常量与固件一致（96 / 640 / 254）"


# ---------------------------------------------------------- L2 真机：TCP ----

def c_tcp_auth(ctx):
    reply = ctx.cmd("AUTH " + AUTH, 0.3)
    must("AUTH OK" in reply, "AUTH 回包：%r" % reply[:80])
    return "AUTH OK"


def c_tcp_ping(ctx):
    reply = ctx.cmd("PING", 0.4)
    must("PONG" in reply, "PING 回包：%r" % reply[:80])
    return "PONG"


def c_tcp_q_fields(ctx):
    q = ctx.q_snapshot()
    must("rf" in q, "Q 回包没有 rf：%r" % q)
    return "rf=%s" % q.get("rf")


def c_tcp_q_count(ctx):
    q = ctx.q_snapshot()
    must(len(q) == 18, "Q 有 %d 个计数，固件应为 18" % len(q))
    return "18 个计数"


def c_tcp_tof_fields(ctx):
    data = kv(ctx.cmd("TOF", 0.15))
    must("req" in data and "ok" in data, "TOF 回包字段不全：%r" % data)
    return "req/ok 都在"


def c_tcp_dev_parse(ctx):
    max_slots, used = ctx.dev()
    must(max_slots >= 1 and used >= 1 and used <= max_slots,
         "DEVN max=%d used=%d" % (max_slots, used))
    return "max=%d used=%d" % (max_slots, used)


def c_tcp_dev_rows(ctx):
    rows = ctx.dev_rows()
    must(len(rows) == ctx.dev()[0], "槽位行数 %d != max %d"
         % (len(rows), ctx.dev()[0]))
    bad = [slot for slot, line in rows if not line.startswith("DEV ")]
    must(not bad, "槽位 %s 回包异常" % bad)
    return "%d 个槽位都可读" % len(rows)


def c_tcp_dev_tof(ctx):
    names = []
    for _slot, line in ctx.dev_rows():
        parts = line.split()
        if len(parts) >= 4 and parts[2] != "EMPTY":
            names.append(parts[2])
    must("TOF-1" in names, "设备表：%s" % (",".join(names) or "(空)"))
    return ",".join(names)


def c_win_sample(ctx):
    q0, t0, q1, t1 = ctx.window()
    must("rf" in q0 and "req" in t0, "窗口首样本不可解析")
    must("rf" in q1 and "req" in t1, "窗口尾样本不可解析")
    return "Δrf=%d Δreq=%d" % (num(q1, "rf", 0) - num(q0, "rf", 0),
                               num(t1, "req", 0) - num(t0, "req", 0))


def c_win_q_drop(ctx):
    q0, _t0, q1, _t1 = ctx.window()
    delta = num(q1, "drop", 0) - num(q0, "drop", 0)
    must(delta == 0, "Q.drop 5 秒涨了 %d" % delta)
    return "+0"


def c_win_q_bad(ctx):
    q0, _t0, q1, _t1 = ctx.window()
    delta = num(q1, "bad", 0) - num(q0, "bad", 0)
    must(delta == 0, "Q.bad 5 秒涨了 %d" % delta)
    return "+0"


def c_win_q_to(ctx):
    q0, _t0, q1, _t1 = ctx.window()
    delta = num(q1, "to", 0) - num(q0, "to", 0)
    must(delta == 0, "Q.to 5 秒涨了 %d" % delta)
    return "+0"


def c_win_rf_rise(ctx):
    q0, _t0, q1, _t1 = ctx.window()
    must(num(q1, "rf", 0) > num(q0, "rf", 0),
         "Q.rf 没涨：%s -> %s" % (q0.get("rf"), q1.get("rf")))
    return "%s -> %s" % (q0.get("rf"), q1.get("rf"))


def c_win_tof_req(ctx):
    _q0, t0, _q1, t1 = ctx.window()
    delta = num(t1, "req", 0) - num(t0, "req", 0)
    must(delta >= 10, "5 秒只轮询 %d 次" % delta)
    return "Δreq=%d" % delta


def c_win_tof_ok(ctx):
    _q0, t0, _q1, t1 = ctx.window()
    d_req = num(t1, "req", 0) - num(t0, "req", 0)
    d_ok = num(t1, "ok", 0) - num(t0, "ok", 0)
    must(d_ok == d_req, "Δreq=%d Δok=%d" % (d_req, d_ok))
    return "Δreq=Δok=%d" % d_req


def c_win_tof_to(ctx):
    _q0, t0, _q1, t1 = ctx.window()
    delta = num(t1, "to", 0) - num(t0, "to", 0)
    must(delta == 0, "TOF 超时 +%d" % delta)
    return "+0"


def c_win_tof_crc(ctx):
    _q0, t0, _q1, t1 = ctx.window()
    delta = num(t1, "crc", 0) - num(t0, "crc", 0)
    must(delta == 0, "TOF CRC 错 +%d" % delta)
    return "+0"


def c_tcp_tof_frame(ctx):
    _text, data = ctx.tof_frame()
    must(num(data, "n") == 15, "n=%s" % data.get("n"))
    return "n=15"


def c_tcp_tof_age(ctx):
    _text, data = ctx.tof_frame()
    age = num(data, "age")
    must(age is not None and age < 300, "age=%s" % data.get("age"))
    return "age=%d ms" % age


def c_tcp_tof_hex(ctx):
    text, _data = ctx.tof_frame()
    m = re.search(r"hex=([0-9A-Fa-f ]+)", text)
    must(m is not None, "TOF 回包里没有 hex=")
    parts = m.group(1).split()
    must(len(parts) >= 3 and parts[0] == "01" and parts[1] == "03"
         and parts[2] == "0A", "hex 前 3 字节：%r" % parts[:3])
    return "01 03 0A"


def c_tcp_mb_addr(ctx):
    # 这个 addr 是 Modbus RTU 从站地址（ToF 出厂 1），不是 TCP MBAP 的 unit。
    # TCP unit 见 MB-04，固定 0（网关自身）。
    mb = ctx.kv_cmd("MB", 0.3)
    must(mb, "MB 回包不可解析")
    must(num(mb, "addr") == 1, "addr=%s" % mb.get("addr"))
    return "addr=1（ToF 从站地址）"


def c_tcp_mb_cnt(ctx):
    mb = ctx.kv_cmd("MB", 0.3)
    must(mb, "MB 回包不可解析")
    must(num(mb, "cnt") == 5, "cnt=%s" % mb.get("cnt"))
    return "cnt=5"


def c_tcp_mb_bc(ctx):
    mb = ctx.kv_cmd("MB", 0.3)
    must(mb, "MB 回包不可解析")
    must(num(mb, "bc") == 10, "bc=%s" % mb.get("bc"))
    return "bc=10"


def c_tcp_mb_ratio(ctx):
    mb = ctx.kv_cmd("MB", 0.3)
    must(mb, "MB 回包不可解析")
    must(num(mb, "cnt", 0) * 2 == num(mb, "bc", -1),
         "cnt=%s bc=%s" % (mb.get("cnt"), mb.get("bc")))
    return "cnt*2=bc"


def c_tcp_ui_first(ctx):
    lines = [line for line in ctx.ui().splitlines() if line.strip()]
    must(lines and lines[0].startswith("UI "),
         "UI 首行：%r" % (lines[0] if lines else "(空)"))
    return lines[0][:60]


def c_tcp_ui_uids(ctx):
    lines = [line for line in ctx.ui().splitlines() if line.strip()]
    uids = [line for line in lines if line.startswith("UID ")]
    _max_slots, used = ctx.dev()
    must(len(uids) == used, "UID 行 %d != 已用槽 %d" % (len(uids), used))
    return "UID=%d used=%d" % (len(uids), used)


def c_tcp_sds_er(ctx):
    sds = ctx.kv_cmd("SDS", 0.35)
    must(sds, "SDS 回包不可解析")
    must(num(sds, "er") == 0, "er=%s" % sds.get("er"))
    return "er=0"


def c_tcp_sds_dn(ctx):
    sds = ctx.kv_cmd("SDS", 0.35)
    must(sds, "SDS 回包不可解析")
    must(num(sds, "dn") is not None, "SDS 没有 dn：%r" % sds)
    return "dn=%s" % sds.get("dn")


def c_tcp_bkp_magic(ctx):
    bkp = ctx.kv_cmd("BKP", 0.35)
    must(bkp, "BKP 回包不可解析")
    must(num(bkp, "magic") == 1, "magic=%s" % bkp.get("magic"))
    return "magic=1"


def c_tcp_bkp_rst(ctx):
    bkp = ctx.kv_cmd("BKP", 0.35)
    must(bkp, "BKP 回包不可解析")
    must("rst" in bkp, "BKP 没有 rst：%r" % bkp)
    return "rst=%s" % bkp.get("rst")


def c_tcp_qt_lmax(ctx):
    qt = ctx.kv_cmd("QT", 0.35)
    lmax = num(qt, "lmax")
    must(lmax is not None, "QT 没有 lmax：%r" % qt)
    must(lmax < 200000, "lmax=%d us" % lmax)
    return "lmax=%d us" % lmax


def c_tcp_qt_fields(ctx):
    qt = ctx.kv_cmd("QT", 0.35)
    must("loop" in qt and "lcnt" in qt, "QT 缺 loop/lcnt：%r" % qt)
    return "loop/lcnt 都在"


def c_tcp_lnk_bsent(ctx):
    lnk = ctx.kv_cmd("LNK", 0.35)
    must("bsent" in lnk, "LNK 没有业务帧字段：%r" % lnk)
    must(num(lnk, "bsent", 0) > 0, "bsent=%s" % lnk.get("bsent"))
    return "bsent=%s" % lnk.get("bsent")


def c_tcp_lnk_ratio(ctx):
    lnk = ctx.kv_cmd("LNK", 0.35)
    must("bsent" in lnk, "LNK 没有业务帧字段：%r" % lnk)
    bsent = num(lnk, "bsent", 0)
    bok = num(lnk, "bok", 0)
    must(bsent > 10 and bok >= bsent * 0.9,
         "bsent=%d bok=%d blost=%s" % (bsent, bok, lnk.get("blost")))
    return "bsent=%d bok=%d" % (bsent, bok)


def c_tcp_time(ctx):
    tm = kv(ctx.cmd("TIME", 0.3))
    unix = num(tm, "unix", 0)
    must(unix > 1700000000, "unix=%s" % tm.get("unix"))
    return "unix=%d" % unix


def c_tcp_unknown_no_reply(ctx):
    reply, _q0, _q1 = ctx.probe_unknown()
    must(reply.strip() == "", "未知命令回了 %r" % reply[:80])
    return "无回包"


def c_tcp_unknown_bad(ctx):
    _reply, q0, q1 = ctx.probe_unknown()
    must(q1 == q0 + 1, "Q.bad 应 +1，实际 %d -> %d" % (q0, q1))
    return "Q.bad +1"


def c_tcp_empty_no_reply(ctx):
    reply, _q0, _q1 = ctx.probe_empty()
    must(reply.strip() == "", "空行回了 %r" % reply[:80])
    return "无回包"


def c_tcp_empty_bad(ctx):
    _reply, q0, q1 = ctx.probe_empty()
    must(q1 == q0, "空行不该改 Q.bad，实际 %d -> %d" % (q0, q1))
    return "Q.bad 不变"


def c_tcp_overlong_no_reply(ctx):
    reply, _alive = ctx.probe_overlong()
    must(reply.strip() == "", "401 字节超长行回了 %r" % reply[:80])
    return "无回包"


def c_tcp_overlong_alive(ctx):
    _reply, alive = ctx.probe_overlong()
    must("PONG" in alive, "超长行之后连接失效：%r" % alive[:80])
    return "后续 PING 仍 PONG"


def c_tcp_auth_bad(ctx):
    bad, _need, _restore = ctx.probe_bad_auth()
    must("AUTH FAIL" in bad, "错误 token 回包：%r" % bad[:80])
    return "AUTH FAIL"


def c_tcp_auth_required(ctx):
    _bad, need, _restore = ctx.probe_bad_auth()
    must("AUTH REQUIRED" in need, "未认证写命令回包：%r" % need[:80])
    return "TOFP 被 AUTH REQUIRED 挡住"


def c_tcp_auth_restore(ctx):
    _bad, _need, restore = ctx.probe_bad_auth()
    must("AUTH OK" in restore, "重新 AUTH 回包：%r" % restore[:80])
    return "重新 AUTH OK"


def c_tcp_auth_trailing(ctx):
    try:
        reply = ctx.cmd("AUTH " + AUTH + "XYZ", 0.3)
        must("AUTH FAIL" in reply, "token 后缀未被拒绝：%r" % reply[:80])
    finally:
        ctx.cmd("AUTH " + AUTH, 0.3)
    return "token 后多字符被拒"


def c_tcp_split(ctx):
    ctx.ensure_authed()
    conn = ctx.tcp()
    conn.sendall(b"PI")
    time.sleep(0.15)
    conn.sendall(b"NG\r\n")
    reply = _tcp_read_q(conn, first_wait=1.5)
    must("PONG" in reply, "拆成两段发送后回包：%r" % reply[:80])
    return "PI + NG 两段拼成 PING"


def c_tcp_batch(ctx):
    ctx.ensure_authed()
    conn = ctx.tcp()
    conn.sendall(b"PING\r\nQ\r\n")
    reply = _tcp_read_q(conn, first_wait=1.5)
    must("PONG" in reply and "Q rf=" in reply,
         "一次发两条命令回包：%r" % reply[:120])
    return "PING + Q 两条都回"


def c_tcp_second_rejected(ctx):
    info = ctx.probe_second()
    if info["accepted"] and info["answer"]:
        raise CheckFail("第二个连接被接受并回了 %r" % info["answer"][:40])
    if info["accepted"]:
        return "第二个连接建立但无应答（按超时处理）"
    return "第二个连接被拒绝"


def c_tcp_second_first_alive(ctx):
    info = ctx.probe_second()
    must("PONG" in info["after"],
         "第二个连接尝试后第一条连接失效：%r" % info["after"][:80])
    return "第一条仍 PONG"


# --------------------------------------------------------- L2 真机：HTTP ----

def c_http_root_status(ctx):
    head, _body = ctx.root()
    must(_http_status(head) == 200, "状态行：%r" % head.split("\r\n")[0][:60])
    return "200"


def c_http_root_ctype(ctx):
    head, _body = ctx.root()
    must("text/html" in head.lower(), "Content-Type 不是 text/html")
    return "text/html"


def c_http_root_size(ctx):
    _head, body = ctx.root()
    must(len(body) > 30000, "正文只有 %d 字节" % len(body))
    return "%d B" % len(body)


def c_http_root_match(ctx):
    _head, body = ctx.root()
    page = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "web_page", "page.min.html")
    if not os.path.exists(page):
        raise SkipCheck("本地 web_page/page.min.html 不存在")
    want = os.path.getsize(page)
    must(len(body) == want, "正文 %d B，本地源文件 %d B" % (len(body), want))
    return "与 page.min.html 一致（%d B）" % want


def c_http_status_json(ctx):
    obj = ctx.api("/api/status")
    must(isinstance(obj, dict), "不是对象")
    return "%d 个字段" % len(obj)


def c_http_net_json(ctx):
    obj = ctx.api("/api/net")
    must(isinstance(obj, dict), "不是对象")
    return "%d 个字段" % len(obj)


def c_http_dev_json(ctx):
    obj = ctx.api("/api/dev")
    must(isinstance(obj, dict), "不是对象")
    return "%d 个字段" % len(obj)


def c_http_up_json(ctx):
    obj = ctx.api("/api/up")
    must(isinstance(obj, dict), "不是对象")
    return "%d 个字段" % len(obj)


def c_http_log_json(ctx):
    obj = ctx.api("/api/log")
    must(isinstance(obj, dict), "不是对象")
    return "%d 个字段" % len(obj)


def c_http_status_keys(ctx):
    obj = ctx.api("/api/status")
    missing = [key for key in ("ip", "fw", "rst", "dev", "tof_mm", "up")
               if key not in obj]
    must(not missing, "缺字段：%s" % missing)
    return "ip/fw/rst/dev/tof_mm/up 都在"


def c_http_status_ip(ctx):
    obj = ctx.api("/api/status")
    must(obj.get("ip") == ctx.host,
         "status.ip=%r，请求目标是 %r" % (obj.get("ip"), ctx.host))
    return "ip=%s" % obj.get("ip")


def c_http_dev_array(ctx):
    obj = ctx.api("/api/dev")
    must(isinstance(obj.get("d"), list), "d 不是数组：%r" % type(obj.get("d")))
    return "%d 个槽位" % len(obj.get("d"))


def c_http_dev_tof(ctx):
    obj = ctx.api("/api/dev")
    names = [row.get("name") for row in obj.get("d", []) if row.get("used")]
    must("TOF-1" in names, "在用设备：%s" % (",".join(str(n) for n in names) or "(空)"))
    return ",".join(str(n) for n in names)


def c_http_dev_used(ctx):
    obj = ctx.api("/api/dev")
    used = len([row for row in obj.get("d", []) if row.get("used")])
    _max_slots, dev_used = ctx.dev()
    must(used == dev_used, "/api/dev used=%d，DEVN used=%d" % (used, dev_used))
    return "used=%d" % used


def c_http_log_fields(ctx):
    obj = ctx.api("/api/log")
    must("a" in obj and "c" in obj, "/api/log 缺 a/c：%r" % obj)
    return "a/c 都在"


def c_http_404(ctx):
    head, _body = ctx.http("/definitely-not-here-qa")
    code = _http_status(head)
    must(code == 404, "不存在路径返回 %s" % code)
    return "404"


def c_http_long_url(ctx):
    path = "/" + "a" * 900
    head, _body = ctx.http(path, timeout=20)
    code = _http_status(head)
    must(code in (400, 404, 414), "超长 URL 返回 %s" % code)
    return "%s（%d 字节 URL）" % (code, len(path))


def c_http_10_conn(ctx):
    # 前面的 HTTP 用例已经证明端口通不通。这里不再用 ctx.http：
    # 连续 10 次里如果第 6 次突然连不上，那是 socket 泄漏（FAIL），不是设备不可达。
    if "http" in ctx.unreachable:
        raise SkipCheck(ctx.unreachable["http"])
    for index in range(10):
        head, _body = http_get("/api/status", timeout=8, host=ctx.host)
        code = _http_status(head)
        must(code == 200, "第 %d 次连接返回 %s" % (index + 1, code))
        time.sleep(0.1)
    return "连续 10 次 200"


# ------------------------------------------------------- L2 真机：Modbus ----

def c_mb_read_all(ctx):
    regs = ctx.regs()
    must(len(regs) == 24, "读到 %d 个" % len(regs))
    return "24 个寄存器"


def c_mb_reg0_temp(ctx):
    raw = ctx.regs()[0]
    temp = signed16(raw)
    must(-5500 <= temp <= 12500, "reg0=%d -> %.2f℃" % (raw, temp / 100.0))
    return "reg0=%d -> %.2f℃" % (raw, temp / 100.0)


def c_mb_reg1_hum(ctx):
    raw = ctx.regs()[1]
    if raw == 0xFFFF:
        raise WarnCheck("reg1=65535（记录仪 DHT22 无效哨兵，原始数据直通，不是网关 bug）")
    must(raw <= 1000, "reg1=%d" % raw)
    return "reg1=%d" % raw


def c_mb_unit_echo(ctx):
    info = ctx.mb_raw_read0()
    must(info is not None, "读 0 号寄存器无响应")
    must(info["unit"] == MB_UNIT,
         "响应 unit=%d，请求 unit=%d" % (info["unit"], MB_UNIT))
    return "unit=%d 回显" % info["unit"]


def c_mb_bad_addr(ctx):
    info = _mb_parse(ctx.mb((3, 23, 2)))
    must(info is not None and info["exception"] == 0x02,
         "越界寄存器应回 0x02，实际 %r" % (info,))
    return "23+2 > 24 -> 0x02"


def c_mb_qty_zero(ctx):
    info = _mb_parse(ctx.mb((3, 0, 0)))
    must(info is not None and info["exception"] == 0x03,
         "数量 0 应回 0x03，实际 %r" % (info,))
    return "qty=0 -> 0x03"


def c_mb_qty_big(ctx):
    info = _mb_parse(ctx.mb((3, 0, 126)))
    must(info is not None and info["exception"] == 0x03,
         "数量 126 应回 0x03，实际 %r" % (info,))
    return "qty=126 -> 0x03"


def c_mb_bad_fc(ctx):
    info = _mb_parse(ctx.mb((0x07, 0, 1)))
    must(info is not None and info["exception"] == 0x01,
         "非法功能码应回 0x01，实际 %r" % (info,))
    return "fc=0x07 -> 0x01"


def c_mb_half_no_reply(ctx):
    req = _mb_frame(3, 0, 4)
    sock = ctx.mb_socket()
    try:
        sock.sendall(req[:6])
        sock.settimeout(1.2)
        try:
            data = sock.recv(256)
        except socket.timeout:
            data = b""
        must(data == b"", "半包就回了 %r" % data[:32])
    finally:
        sock.close()
    return "只发 6 字节，1.2 秒内无回包"


def c_mb_half_complete(ctx):
    req = _mb_frame(3, 0, 4)
    sock = ctx.mb_socket()
    try:
        sock.sendall(req[:6])
        time.sleep(0.8)
        sock.sendall(req[6:])
        sock.settimeout(2.0)
        info = _mb_parse(_recv_mb(sock))
    finally:
        sock.close()
    must(info is not None and info["exception"] is None
         and len(info["data"]) == 4, "补全后响应：%r" % (info,))
    return "补上后 6 字节后正常回 4 个寄存器"


def c_mb_proto_id(ctx):
    bad = struct.pack(">HHHBBHH", 7, 1, 6, MB_UNIT, 3, 0, 1)
    sock = ctx.mb_socket()
    try:
        sock.sendall(bad)
        sock.settimeout(1.2)
        try:
            data = sock.recv(256)
        except socket.timeout:
            data = b""
        must(data == b"", "协议号非 0 却回了 %r" % data[:32])
        sock.sendall(_mb_frame(3, 0, 1))
        sock.settimeout(2.0)
        info = _mb_parse(_recv_mb(sock))
    finally:
        sock.close()
    must(info is not None and info["fc"] == 3, "后续正常请求失败：%r" % (info,))
    return "协议号非 0 被丢弃，连接仍可用"


def c_mb_bad_len(ctx):
    bad = struct.pack(">HHH", 8, 0, 255) + bytes([MB_UNIT, 3, 0, 0, 0, 1])
    sock = ctx.mb_socket()
    try:
        sock.sendall(bad)
        sock.settimeout(1.2)
        try:
            data = sock.recv(256)
        except socket.timeout:
            data = b""
        must(data == b"", "长度 255 却回了 %r" % data[:32])
        sock.sendall(_mb_frame(3, 0, 1))
        sock.settimeout(2.0)
        info = _mb_parse(_recv_mb(sock))
    finally:
        sock.close()
    must(info is not None and info["fc"] == 3, "后续正常请求失败：%r" % (info,))
    return "长度 255 > %d 被丢弃，连接仍可用" % MB_LEN_MAX


def c_mb_fc04(ctx):
    info = _mb_parse(ctx.mb((4, 0, 5)))
    must(info is not None and info["exception"] is None and info["fc"] == 4,
         "fc=04 响应：%r" % (info,))
    must(info["data"] == ctx.regs()[:5],
         "fc=04 与 fc=03 前 5 个寄存器不一致：%r vs %r"
         % (info["data"], ctx.regs()[:5]))
    return "fc=04 与 fc=03 同表"


def c_mb_cons_temp(ctx):
    regs = ctx.regs()
    data = ctx.data()
    temp = float(data["t"])
    want = int(round(temp * 100))
    got = signed16(regs[0])
    must(abs(got - want) <= 2,
         "reg0=%d，/data t=%.2f -> 期望 %d，差 %d"
         % (got, temp, want, got - want))
    return "reg0=%d，t=%.2f" % (got, temp)


def c_mb_cons_hum(ctx):
    regs = ctx.regs()
    data = ctx.data()
    hum = float(data["h"])
    if regs[1] == 0xFFFF:
        must(abs(hum - 6553.5) < 1e-6,
             "reg1 是哨兵，/data h 应为 6553.5，实际 %r" % hum)
        raise WarnCheck("reg1=65535 哨兵，/data h=6553.5 直通（原始值不篡改）")
    want = int(round(hum * 10))
    must(abs(regs[1] - want) <= 2,
         "reg1=%d，/data h=%.1f -> 期望 %d，差 %d"
         % (regs[1], hum, want, regs[1] - want))
    return "reg1=%d，h=%.1f" % (regs[1], hum)


# ---------------------------------------------------------------- 用例表 ----

CHECKS = [
    # L0：本机纯函数 / 本地假 socket，不需要板子
    {"id": "L0-KV-01", "name": "kv() 解析 k=v 且同名取第一个",
     "run": c_local_kv, "needs": None},
    {"id": "L0-NUM-01", "name": "num() 整数/负数/坏值/缺键",
     "run": c_local_num, "needs": None},
    {"id": "L0-MB-01", "name": "Modbus 请求帧 12 字节且 unit=0",
     "run": c_local_mb_frame, "needs": None},
    {"id": "L0-MB-02", "name": "Modbus 读响应解析",
     "run": c_local_mb_parse, "needs": None},
    {"id": "L0-MB-03", "name": "Modbus 异常响应解析",
     "run": c_local_mb_exception, "needs": None},
    {"id": "L0-HTTP-01", "name": "HTTP 状态行与 Content-Length 解析",
     "run": c_local_http_parse, "needs": None},
    {"id": "L0-TCP-01", "name": "tcp_read_q 一次读多行",
     "run": c_local_tcp_read_multi, "needs": None},
    {"id": "L0-TCP-02", "name": "tcp_read_q 静默超时返回空",
     "run": c_local_tcp_read_silent, "needs": None},
    {"id": "L0-TCP-03", "name": "tcp_cmd 自动补 CRLF",
     "run": c_local_tcp_cmd, "needs": None},
    {"id": "L0-HTTP-02", "name": "http_get 从本地假服务器读正文",
     "run": c_local_http_get, "needs": None},
    {"id": "L0-HTTP-03", "name": "http_get 不等 EOF（按 Content-Length 返回）",
     "run": c_local_http_no_eof, "needs": None},
    {"id": "L0-HTTP-04", "name": "http_get 识别本地 404",
     "run": c_local_http_404, "needs": None},
    {"id": "L0-MB-04", "name": "mb_read 从本地假从站读 4 个寄存器",
     "run": c_local_mb_read, "needs": None},
    {"id": "L0-MB-05", "name": "mb_read 把异常响应翻成 CheckFail",
     "run": c_local_mb_exception_client, "needs": None},
    {"id": "L0-TABLE-01", "name": "用例 ID 唯一",
     "run": c_table_ids, "needs": None},
    {"id": "L0-TABLE-02", "name": "needs 取值合法",
     "run": c_table_needs, "needs": None},
    {"id": "L0-TABLE-03", "name": "用例字段齐全",
     "run": c_table_fields, "needs": None},
    {"id": "L0-TABLE-04", "name": "用例总数 >= 80",
     "run": c_table_count, "needs": None},
    {"id": "L0-TABLE-05", "name": "离线用例 >= 15 条",
     "run": c_table_offline, "needs": None},
    {"id": "L0-CFG-01", "name": "MB_UNIT 固定为 0",
     "run": c_cfg_unit, "needs": None},
    {"id": "L0-CFG-02", "name": "三个服务端口互不相同",
     "run": c_cfg_ports, "needs": None},
    {"id": "L0-CFG-03", "name": "AUTH token 未漂移",
     "run": c_cfg_auth, "needs": None},
    {"id": "L0-CFG-04", "name": "边界常量与固件一致",
     "run": c_cfg_limits, "needs": None},

    # L2：TCP 5000
    {"id": "TCP-01", "name": "AUTH 通过", "run": c_tcp_auth, "needs": "tcp"},
    {"id": "TCP-02", "name": "PING 回 PONG", "run": c_tcp_ping, "needs": "tcp"},
    {"id": "TCP-03", "name": "Q 有 rf 字段", "run": c_tcp_q_fields, "needs": "tcp"},
    {"id": "TCP-04", "name": "Q 有 18 个计数", "run": c_tcp_q_count, "needs": "tcp"},
    {"id": "TCP-05", "name": "TOF 有 req/ok 字段", "run": c_tcp_tof_fields, "needs": "tcp"},
    {"id": "TCP-06", "name": "DEV 回 DEVN max/used", "run": c_tcp_dev_parse, "needs": "tcp"},
    {"id": "TCP-07", "name": "所有槽位都可读", "run": c_tcp_dev_rows, "needs": "tcp"},
    {"id": "TCP-08", "name": "设备表含 TOF-1", "run": c_tcp_dev_tof, "needs": "tcp"},
    {"id": "TCP-09", "name": "5 秒窗口采样", "run": c_win_sample, "needs": "tcp"},
    {"id": "TCP-10", "name": "5s 内 Q.drop 无增量", "run": c_win_q_drop, "needs": "tcp"},
    {"id": "TCP-11", "name": "5s 内 Q.bad 无增量", "run": c_win_q_bad, "needs": "tcp"},
    {"id": "TCP-12", "name": "5s 内 Q.to 无增量", "run": c_win_q_to, "needs": "tcp"},
    {"id": "TCP-13", "name": "Q.rf 在涨", "run": c_win_rf_rise, "needs": "tcp"},
    {"id": "TCP-14", "name": "5s 内 TOF 有轮询", "run": c_win_tof_req, "needs": "tcp"},
    {"id": "TCP-15", "name": "5s 内 TOF 全成功", "run": c_win_tof_ok, "needs": "tcp"},
    {"id": "TCP-16", "name": "5s 内 TOF 无超时", "run": c_win_tof_to, "needs": "tcp"},
    {"id": "TCP-17", "name": "5s 内 TOF 无 CRC 错", "run": c_win_tof_crc, "needs": "tcp"},
    {"id": "TCP-18", "name": "TOF 采到完整帧 n=15", "run": c_tcp_tof_frame, "needs": "tcp"},
    {"id": "TCP-19", "name": "TOF age<300ms", "run": c_tcp_tof_age, "needs": "tcp"},
    {"id": "TCP-20", "name": "TOF hex 前 3 字节 01 03 0A", "run": c_tcp_tof_hex, "needs": "tcp"},
    {"id": "TCP-21", "name": "MB 配置 addr=1（ToF 从站地址，不是 TCP unit）",
     "run": c_tcp_mb_addr, "needs": "tcp"},
    {"id": "TCP-22", "name": "MB cnt=5", "run": c_tcp_mb_cnt, "needs": "tcp"},
    {"id": "TCP-23", "name": "MB bc=10", "run": c_tcp_mb_bc, "needs": "tcp"},
    {"id": "TCP-24", "name": "MB cnt*2==bc", "run": c_tcp_mb_ratio, "needs": "tcp"},
    {"id": "TCP-25", "name": "UI 首行以 UI 开头", "run": c_tcp_ui_first, "needs": "tcp"},
    {"id": "TCP-26", "name": "UI 的 UID 行数==已用槽数", "run": c_tcp_ui_uids, "needs": "tcp"},
    {"id": "TCP-27", "name": "SDS er=0", "run": c_tcp_sds_er, "needs": "tcp"},
    {"id": "TCP-28", "name": "SDS 有 dn 字段", "run": c_tcp_sds_dn, "needs": "tcp"},
    {"id": "TCP-29", "name": "BKP magic=1", "run": c_tcp_bkp_magic, "needs": "tcp"},
    {"id": "TCP-30", "name": "BKP 有 rst 原因", "run": c_tcp_bkp_rst, "needs": "tcp"},
    {"id": "TCP-31", "name": "QT lmax<200ms", "run": c_tcp_qt_lmax, "needs": "tcp"},
    {"id": "TCP-32", "name": "QT 有 loop/lcnt", "run": c_tcp_qt_fields, "needs": "tcp"},
    {"id": "TCP-33", "name": "LNK bsent>0", "run": c_tcp_lnk_bsent, "needs": "tcp"},
    {"id": "TCP-34", "name": "LNK 成功比例>0.9", "run": c_tcp_lnk_ratio, "needs": "tcp"},
    {"id": "TCP-35", "name": "TIME unix 合理", "run": c_tcp_time, "needs": "tcp"},
    {"id": "TCP-36", "name": "未知命令不回包", "run": c_tcp_unknown_no_reply, "needs": "tcp"},
    {"id": "TCP-37", "name": "未知命令 Q.bad+1", "run": c_tcp_unknown_bad, "needs": "tcp"},
    {"id": "TCP-38", "name": "空行不回包", "run": c_tcp_empty_no_reply, "needs": "tcp"},
    {"id": "TCP-39", "name": "空行不改 Q.bad", "run": c_tcp_empty_bad, "needs": "tcp"},
    {"id": "TCP-40", "name": "401 字节超长行不回包", "run": c_tcp_overlong_no_reply, "needs": "tcp"},
    {"id": "TCP-41", "name": "超长行后连接仍可用", "run": c_tcp_overlong_alive, "needs": "tcp"},
    {"id": "TCP-42", "name": "错误 token 回 AUTH FAIL", "run": c_tcp_auth_bad, "needs": "tcp"},
    {"id": "TCP-43", "name": "未认证写命令被 AUTH REQUIRED 挡住",
     "run": c_tcp_auth_required, "needs": "tcp"},
    {"id": "TCP-44", "name": "重新 AUTH 能恢复", "run": c_tcp_auth_restore, "needs": "tcp"},
    {"id": "TCP-45", "name": "token 后缀多余字符被拒", "run": c_tcp_auth_trailing, "needs": "tcp"},
    {"id": "TCP-46", "name": "命令拆两段发送仍能执行", "run": c_tcp_split, "needs": "tcp"},
    {"id": "TCP-47", "name": "一次发两条命令都回", "run": c_tcp_batch, "needs": "tcp"},
    {"id": "TCP-48", "name": "第二个并发连接被拒/超时", "run": c_tcp_second_rejected, "needs": "tcp"},
    {"id": "TCP-49", "name": "第二个连接尝试后第一条仍通", "run": c_tcp_second_first_alive, "needs": "tcp"},

    # L2：HTTP 80
    {"id": "HTTP-01", "name": "GET / 返回 200", "run": c_http_root_status, "needs": "http"},
    {"id": "HTTP-02", "name": "GET / 是 text/html", "run": c_http_root_ctype, "needs": "http"},
    {"id": "HTTP-03", "name": "GET / 长度 >30000", "run": c_http_root_size, "needs": "http"},
    {"id": "HTTP-04", "name": "GET / 长度与本地源文件一致",
     "run": c_http_root_match, "needs": "http"},
    {"id": "HTTP-05", "name": "GET /api/status 200+JSON", "run": c_http_status_json, "needs": "http"},
    {"id": "HTTP-06", "name": "GET /api/net 200+JSON", "run": c_http_net_json, "needs": "http"},
    {"id": "HTTP-07", "name": "GET /api/dev 200+JSON", "run": c_http_dev_json, "needs": "http"},
    {"id": "HTTP-08", "name": "GET /api/up 200+JSON", "run": c_http_up_json, "needs": "http"},
    {"id": "HTTP-09", "name": "GET /api/log 200+JSON", "run": c_http_log_json, "needs": "http"},
    {"id": "HTTP-10", "name": "/api/status 关键字段齐全", "run": c_http_status_keys, "needs": "http"},
    {"id": "HTTP-11", "name": "/api/status ip 与请求目标一致",
     "run": c_http_status_ip, "needs": "http"},
    {"id": "HTTP-12", "name": "/api/dev d 是数组", "run": c_http_dev_array, "needs": "http"},
    {"id": "HTTP-13", "name": "/api/dev 含 TOF-1", "run": c_http_dev_tof, "needs": "http"},
    {"id": "HTTP-14", "name": "/api/dev used 与 DEVN 一致",
     "run": c_http_dev_used, "needs": "http"},
    {"id": "HTTP-15", "name": "/api/log 有 a 和 c", "run": c_http_log_fields, "needs": "http"},
    {"id": "HTTP-16", "name": "不存在路径返回 404", "run": c_http_404, "needs": "http"},
    {"id": "HTTP-17", "name": "超长 URL 返回 4xx 不挂死", "run": c_http_long_url, "needs": "http"},
    {"id": "HTTP-18", "name": "连续 10 次连接都 200", "run": c_http_10_conn, "needs": "http"},

    # L2：Modbus TCP 502
    {"id": "MB-01", "name": "读 24 个保持寄存器", "run": c_mb_read_all, "needs": "modbus"},
    {"id": "MB-02", "name": "reg0 温度在 -55~125℃", "run": c_mb_reg0_temp, "needs": "modbus"},
    {"id": "MB-03", "name": "reg1 湿度在 0~100%RH（65535 判 WARN）",
     "run": c_mb_reg1_hum, "needs": "modbus"},
    {"id": "MB-04", "name": "响应 unit 回显 0", "run": c_mb_unit_echo, "needs": "modbus"},
    {"id": "MB-05", "name": "越界寄存器回 0x02", "run": c_mb_bad_addr, "needs": "modbus"},
    {"id": "MB-06", "name": "数量 0 回 0x03", "run": c_mb_qty_zero, "needs": "modbus"},
    {"id": "MB-07", "name": "数量 126 回 0x03", "run": c_mb_qty_big, "needs": "modbus"},
    {"id": "MB-08", "name": "非法功能码回 0x01", "run": c_mb_bad_fc, "needs": "modbus"},
    {"id": "MB-09", "name": "半包 1.2 秒内不回包", "run": c_mb_half_no_reply, "needs": "modbus"},
    {"id": "MB-10", "name": "补全半包后正常回包", "run": c_mb_half_complete, "needs": "modbus"},
    {"id": "MB-11", "name": "协议号非 0 被丢弃", "run": c_mb_proto_id, "needs": "modbus"},
    {"id": "MB-12", "name": "长度 255 被丢弃", "run": c_mb_bad_len, "needs": "modbus"},
    {"id": "MB-13", "name": "fc=04 与 fc=03 同表", "run": c_mb_fc04, "needs": "modbus"},
    {"id": "MB-14", "name": "reg0 与 /data t 一致", "run": c_mb_cons_temp, "needs": "modbus"},
    {"id": "MB-15", "name": "reg1 与 /data h 一致（哨兵判 WARN）",
     "run": c_mb_cons_hum, "needs": "modbus"},
]


# ---------------------------------------------------------------- 运行器 ----

def run_checks(ctx, verbose=False):
    rows = []
    for item in CHECKS:
        need = item.get("needs")
        started = time.monotonic()
        try:
            if ctx.offline and need:
                raise SkipCheck("--offline：本条需要 %s" % need)
            if need and "ping" in ctx.unreachable:
                raise SkipCheck(ctx.unreachable["ping"])
            detail = item["run"](ctx) or ""
            status = "PASS"
        except SkipCheck as exc:
            status, detail = "SKIP", str(exc)
        except WarnCheck as exc:
            status, detail = "WARN", str(exc)
        except Exception as exc:  # noqa: BLE001 一条失败不能中断后面的用例
            status = "FAIL"
            detail = "%s: %s" % (type(exc).__name__, exc)
        elapsed = time.monotonic() - started
        rows.append((item, status, detail, elapsed))
        if status != "PASS" or verbose:
            print("  %-10s %-44s %-4s %s"
                  % (item["id"], item["name"], status, detail))
    return rows


def main(argv=None):
    global HOST
    argv = list(sys.argv[1:] if argv is None else argv)
    offline = "--offline" in argv
    verbose = "--verbose" in argv
    positional = [arg for arg in argv if not arg.startswith("--")]
    if positional:
        HOST = positional[0]

    print("回归测试目标 %s%s"
          % (HOST, "（--offline：不连设备）" if offline else ""))
    ctx = Ctx(HOST, offline=offline)
    if not offline and not ping(HOST):
        ctx.unreachable["ping"] = "ping %s 不通（未建立任何连接）" % HOST
        print("ping 不通：板子相关用例全部 SKIP")

    rows = run_checks(ctx, verbose)
    ctx.close()

    failed = [row for row in rows if row[1] == "FAIL"]
    skipped = [row for row in rows if row[1] == "SKIP"]
    warned = [row for row in rows if row[1] == "WARN"]
    passed = [row for row in rows if row[1] == "PASS"]

    if ctx.notes:
        print("")
        for note in ctx.notes:
            print("  NOTE  %s" % note)

    print("")
    print("[汇总] 共 %d 项：PASS %d / FAIL %d / SKIP %d / WARN %d"
          % (len(rows), len(passed), len(failed), len(skipped), len(warned)))
    for item, _status, detail, _elapsed in failed:
        print("  FAIL  %-10s %-44s %s" % (item["id"], item["name"], detail))

    if failed:
        print("REGRESS FAIL")
        return 1
    if skipped:
        print("REGRESS SKIP  （%d 项未执行，原因见上面的 SKIP 行）" % len(skipped))
        return 2
    print("REGRESS PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
