# -*- coding: utf-8 -*-
"""gwlink 离线自检，不连网关也不开串口。

在 stm32\\上位机 目录运行：python -m gwlink.selftest
全部通过退出码 0，任何一项失败退出码 1。
用例里的 DEV 原文是 2026-11-28 12:05 从真网关抓下来的，防止解析器回归。
"""

import socket
import sys
import threading
import time

from . import discovery, recparse, tcpchan, uds
from .crc import crc16_kermit

FAILED = []


def _check(name, func):
    """跑一个用例，异常就算失败，成功打印它返回的说明。"""
    try:
        detail = func()
    except Exception as exc:  # noqa: BLE001 自检要把任何异常都算成失败
        FAILED.append(name)
        print(f"[FAIL] {name}")
        print(f"       {type(exc).__name__}: {exc}")
        return
    suffix = f"  {detail}" if detail else ""
    print(f"[PASS] {name}{suffix}")


def test_crc():
    """CRC 锚点，design.md 第 4.1 节冻结。"""
    assert crc16_kermit(b"123456" b"789") == 0x2189, "锚点必须是 0x2189"
    assert crc16_kermit(b"") == 0x0000, "空串结果必须是 0"
    assert crc16_kermit(b"123456" b"788") != 0x2189, "改一个字节结果必须变"
    pattern = bytes(((i * 7 + 3) & 0xFF) for i in range(256))
    # 0x0201 是 2026-11-28 用本实现按 isotp_test.py 同款图案算出的回归锚点，
    # 不是独立的第三方结果；改算法时这里和 uds.download 的 CRC 会一起对不上。
    assert crc16_kermit(pattern) == 0x0201, "256 字节图案的 CRC 变了"
    return "锚点 0x2189，256 字节图案 0x0201"


def test_isotp():
    """ISO-TP 分帧再重组，必须和原报文逐字节一致。"""
    payload = bytes(((i * 7 + 3) & 0xFF) for i in range(256))
    frames = uds.iso_tp_frames(payload)
    assert len(frames) == 37, f"256 字节应拆 37 帧，实际 {len(frames)}"
    assert all(len(frame) == 8 for frame in frames), "每帧必须补齐 8 字节"
    assert frames[0][0] == 0x11 and frames[0][1] == 0x00, "首帧头不对"
    assert frames[1][0] == 0x21, "第一个连续帧序号应为 1"
    assert frames[-1][0] == (0x20 | (36 & 0x0F)), "最后一个连续帧序号不对"
    assert uds.iso_tp_reassemble(frames) == payload, "256 字节重组对不上"
    short = payload[:7]
    assert len(uds.iso_tp_frames(short)) == 1, "7 字节应走单帧"
    assert uds.iso_tp_frames(short)[0][0] == 0x07, "单帧长度字段不对"
    assert uds.iso_tp_reassemble(uds.iso_tp_frames(short)) == short
    assert len(uds.iso_tp_frames(payload[:8])) == 2, "8 字节应是首帧加一帧"
    return "256B 拆 37 帧并原样拼回"


def test_recparse():
    """REC 行解析、k=v 解析、行分类，原文来自记录仪固件的 printf。"""
    line = ("REC,seq<1>,tick<12345>,press<100123>,rtc<1764300000>,"
            "ax<-1234>,ay<2345>,az<16384>,gx<-56>,gy<78>,gz<90>,"
            "temp_ds<2531>,temp_chip<3100>,humi<456>,light<1234>,"
            "vbat<2068>,crc<30583>")
    rec = recparse.parse_rec(line)
    assert rec is not None, "完整 REC 行不该返回 None"
    assert len(rec) == 16, f"REC 应有 16 个字段，实际 {len(rec)}"
    assert rec["seq"] == 1 and rec["rtc"] == 1764300000
    assert rec["ax"] == -1234 and rec["temp_ds"] == 2531
    assert rec["crc"] == 30583
    assert recparse.parse_rec("REC,seq<1>,tick<2>") is None, "字段不齐应返回 None"
    # 下面这行是 2026-09-28 实测的旧格式（11 个字段），旧格式（11 个字段）
    # 现在固件的 REC 有 16 个字段，旧行应当被跳过而不是解析出半个字典
    legacy = ("REC,seq<1031>,tick<103100>,ax<1031>,ay<1031>,az<1031>,"
              "gx<1031>,gy<1031>,gz<1031>,temp_chip<2531>,light<1>")
    assert recparse.parse_rec(legacy) is None, "旧 11 字段格式应返回 None"
    assert recparse.classify(legacy) == "REC"
    assert recparse.parse_kv("STAT acq=1 proc=2 sd=3 rf=4") == {
        "acq": 1, "proc": 2, "sd": 3, "rf": 4}
    assert recparse.classify(line) == "REC"
    assert recparse.classify("STAT acq=1") == "STAT"
    assert recparse.classify("TIME unix=1764300000") == "TIME"
    assert recparse.classify("SD: [4] opened") == "SD"
    assert recparse.classify("!!! STACK OVERFLOW") == "ERR"
    assert recparse.classify("UDS 22 F1 A0 -> 62 F1 A0") == "UDS"
    assert recparse.classify("随便一行") == "TXT"
    assert recparse.classify("   ") == ""
    assert recparse.classify_pair(line) == ("rec", "REC")
    assert recparse.classify_pair("") == (None, None)
    assert set(recparse.CATEGORIES) == set(recparse.CAT_TAG)
    return "16 字段 REC 与 9 个类别"


def test_uds_messages():
    """UDS 正负响应构造，以及密钥算法回归锚点。"""
    positive = bytes.fromhex("500200321388")
    assert len(positive) == 6
    assert uds.iso_tp_reassemble(uds.iso_tp_frames(positive)) == positive
    assert uds.is_positive(positive) and not uds.is_negative(positive)
    assert uds.nrc(positive) is None
    negative = bytes.fromhex("7F2724")
    assert uds.is_negative(negative)
    assert uds.nrc(negative) == 0x24, "NRC 应取第 3 个字节"
    assert not uds.is_positive(negative)
    pending = bytes.fromhex("7F3178")
    assert uds.is_pending(pending)
    assert not uds.is_pending(negative)
    assert uds.fmt(None) == "无响应"
    assert uds.fmt(negative) == "7F 27 24"
    assert uds.calc_key(bytes.fromhex("11223344")) == bytes.fromhex("B730B8B8")
    assert uds.calc_key(bytes.fromhex("00000000")) == bytes.fromhex("4FDF71C0")
    return "正响应 50 02 / 否定响应 7F 27 24 / 密钥锚点"


class _FakeChan:
    """只实现 Uds 用到的方法，用来离线验证请求和抓帧回读。"""

    def __init__(self, replies=None):
        self.replies = list(replies or [])
        self.cap_ids = []
        self.sent = []

    def cap(self, can_id):
        self.cap_ids.append(can_id)

    def send_line(self, text):
        self.sent.append(text)

    def capq(self):
        return self.replies.pop(0) if self.replies else None


def test_uds_request():
    """Uds 复用外部 Chan：发帧格式、抓帧 ID、响应截取都对。"""
    fake = _FakeChan([bytes([0x06]) + bytes.fromhex("6701AABBCCDD")])
    client = uds.Uds(fake)
    resp = client.request(bytes.fromhex("2701"), timeout=0.2)
    assert resp == bytes.fromhex("6701AABBCCDD"), "单帧响应截取不对"
    assert fake.cap_ids == [uds.ID_RSP], "抓帧 ID 必须是 0x3E0"
    assert fake.sent == ["CAN 2E0 0227010000000000"], "发出去的帧不对"
    fake = _FakeChan([
        bytes([0x03]) + bytes.fromhex("7F3178"),
        bytes([0x05]) + bytes.fromhex("7101FF0000"),
    ])
    final = uds.Uds(fake).request_final(bytes.fromhex("3101FF00"), timeout=0.2)
    assert final == bytes.fromhex("7101FF0000"), "request_final 没跳过 0x78"
    return "请求帧 CAN 2E0，0x78 跳过"


def test_dev_lines():
    """用 2026-11-28 真网关抓到的 5 行原文喂解析器。"""
    assert tcpchan.parse_devn_line("DEVN 4 2") == (4, 2)
    row0 = tcpchan.parse_dev_line(
        "DEV 0 RECORDER ONL 1 0 257 261 1500 300 100 0 FF")
    assert row0["slot"] == 0 and row0["name"] == "RECORDER"
    assert row0["state"] == "ONL" and row0["type"] == 1
    assert row0["id_lo"] == 257 and row0["id_hi"] == 261, "id 必须按十进制解析"
    assert row0["id_lo_hex"] == "0x101" and row0["id_hi_hex"] == "0x105"
    assert row0["id_range_str"] == "0x101 ~ 0x105"
    assert row0["frames"] == 1500 and row0["units"] == 300
    assert row0["rate_x10"] == 100 and row0["has_info"] == 0
    assert row0["caps"] == 0xFF, "caps 必须按十六进制解析"
    assert row0["extra"] == {}, "13 段旧回包不该多出 extra 字段"
    row1 = tcpchan.parse_dev_line(
        "DEV 1 NODE-2 ONL 2 0 417 434 912 909 300 0 40")
    assert row1["id_range_str"] == "0x1A1 ~ 0x1B2"
    assert row1["caps"] == 0x40
    empty = tcpchan.parse_dev_line("DEV 2 EMPTY")
    assert empty["state"] == "EMP" and empty["slot"] == 2
    assert "id_lo" not in empty and "frames" not in empty, "空槽不该补字段"
    try:
        tcpchan.parse_dev_line("DEV BAD")
    except tcpchan.DevError:
        pass
    else:
        raise AssertionError("DEV BAD 必须抛 DevError")
    try:
        tcpchan.parse_dev_line("DEV")
    except tcpchan.DevError:
        pass
    else:
        raise AssertionError("不认识的 DEV 回包必须抛 DevError")
    return "5 行真机原文全部解析正确"


def test_chan_lines():
    """Chan 的 Q、TIME、CAPQ 行解析，原文取自真网关。"""
    assert tcpchan.TOKEN == "CHANGE-ME-TOKEN", "AUTH token 变了"
    q = tcpchan.parse_time_line(
        "TIME unix=1795838552 src=1 cnt=0 trust=1 rec=1795838552")
    assert q["unix"] == 1795838552 and q["rec"] == 1795838552
    assert q["trust"] == 1 and q["src"] == 1
    assert tcpchan.parse_time_line("TIME OK unix=1764300000 trust=1")["ok"] is True
    assert tcpchan.parse_time_line("TIME BAD")["ok"] is False
    counters = tcpchan.parse_q_line(
        "Q rf=1456 tx=1 ok=0 drop=0 bad=2 ack=0 ff=0 cf=0 fc=0 to=0 "
        "wms=0 wmax=0 cfd=0 c2=253 c2rx=0 c2tx=3 c2rt=1141 txd=1131")
    assert len(counters) == 18, f"Q 应有 18 个计数，实际 {len(counters)}"
    assert counters["rf"] == 1456 and counters["txd"] == 1131
    assert counters["bad"] == 2 and counters["c2"] == 253
    assert tcpchan.parse_capq_line("NONE") is None
    frame = tcpchan.parse_capq_line("RX 3E0 02 7E 00 00 00 00 00 00")
    assert frame == bytes.fromhex("027E000000000000")
    assert len(frame) == 8
    return "Q 18 个计数，TIME 读/写/失败，CAPQ 帧"


def test_capq_id():
    """capq_full 必须把 CAN ID 一起交出来，capq 仍只给数据。"""
    line = "RX 1A1 4E 32 08 21 01 C7 8F 01"
    fake = _FakeCapChan([line])
    got = fake.capq_full()
    assert got == (0x1A1, bytes.fromhex("4E32082101C78F01")), \
        f"capq_full 的 ID 或数据不对：{got!r}"
    assert fake.sent == ["CAPQ"], "capq_full 只该发一条 CAPQ"
    assert fake.expects == [("RX", "NONE")], f"CAPQ 的 expect 不对：{fake.expects!r}"
    fake = _FakeCapChan([line])
    assert fake.capq() == bytes.fromhex("4E32082101C78F01"), "capq 仍只返回数据"
    fake = _FakeCapChan(["NONE"])
    assert fake.capq_full() is None, "NONE 应返回 None，不抛异常"
    fake = _FakeCapChan(["NONE"])
    assert fake.capq() is None
    assert tcpchan.parse_capq_line_full(line) == (
        0x1A1, bytes.fromhex("4E32082101C78F01"))
    return "(0x1A1, 8 字节)，NONE 返回 None"


class _FakeCapChan(tcpchan.Chan):
    """不建链的 Chan，只重写 cmd，用来离线验证 capq 系列。"""

    def __init__(self, replies):
        self.replies = list(replies)
        self.sent = []
        self.expects = []

    def cmd(self, text, expect=None, resync=3):
        self.sent.append(text)
        self.expects.append(expect)
        if not self.replies:
            raise AssertionError(f"没有预备回包，却还要发 {text!r}")
        return self.replies.pop(0)


class _FakeSock:
    """脚本化的假 socket：recv 按顺序吐字节，sendall 只记账。

    刻意让 fileno 抛异常：Chan._drain_input 里的 select 会失败，
    正好验证"没有可丢字节时命令照常工作"。
    """

    def __init__(self, chunks=()):
        self.chunks = list(chunks)
        self.sent = bytearray()

    def recv(self, size):
        if not self.chunks:
            raise AssertionError("假 socket 的脚本数据用完了")
        return self.chunks.pop(0)

    def sendall(self, data):
        self.sent += bytes(data)

    def fileno(self):
        raise OSError("假 socket 故意没有文件描述符")

    def close(self):
        pass


class _OfflineChan(tcpchan.Chan):
    """不建链的 Chan，sock 换成脚本化的假对象。"""

    def __init__(self, chunks=(), buf=b""):
        self.host = "offline"
        self.port = 0
        self.timeout = 0.0
        self.buf = buf
        self.dropped = []
        self.sock = _FakeSock(chunks)


class _PairChan(tcpchan.Chan):
    """用真实 socketpair 的 Chan，验证发送前真的从 socket 里丢字节。"""

    def __init__(self, sock):
        self.host = "offline"
        self.port = 0
        self.timeout = 1.0
        self.buf = b""
        self.dropped = []
        self.sock = sock


class _RecordingChan(tcpchan.Chan):
    """不建链的 Chan：记录 cmd 收到的 expect，返回预置的合法回包。

    回包首词全部按 F407 固件 net_tcp.c 的 snprintf 填，
    这样 expect 表和固件实现写的是同一个来源。
    """

    REPLIES = {
        "AUTH CHANGE-ME-TOKEN": "AUTH OK",
        "PING": "PONG",
        "Q": ("Q rf=1 tx=2 ok=0 drop=0 bad=0 ack=0 ff=0 cf=0 fc=0 to=0 "
              "wms=0 wmax=0 cfd=0 c2=253 c2rx=0 c2tx=3 c2rt=4 txd=5"),
        "TIME": "TIME unix=1795838552 src=1 cnt=0 trust=1 rec=1795838552",
        "DEV": "DEVN 4 2",
        "DEV 0": "DEV 0 RECORDER ONL 1 1 257 261 1500 300 100 1 FF",
        "TIME 1764300000": "TIME OK unix=1764300000 trust=1",
        "CAP 101": "CAP 101",
        "CAPQ": "RX 1A1 4E 32 08 21 01 C7 8F 01",
        "CAPN": "N 5",
    }

    def __init__(self):
        self.host = "offline"
        self.port = 0
        self.timeout = 0.0
        self.buf = b""
        self.dropped = []
        self.sock = None
        self.calls = []

    def cmd(self, text, expect=None, resync=3):
        self.calls.append((text, expect))
        if text not in self.REPLIES:
            raise AssertionError(f"没有预置回包：{text!r}")
        return self.REPLIES[text]


def test_chan_resync():
    """错位时：旧回包被跳过，本条命令拿到自己的回包，dropped 留痕。

    任务书里"buf 预置 Q+TIME"描述的是字节已经从 socket 到达的场景；
    这些字节在发送前不算 buf，由假 socket 的 recv 交出来。
    """
    chan = _OfflineChan([b"Q rf=1 tx=2\nTIME unix=5\n"])
    line = chan.cmd("TIME", expect="TIME")
    assert line == "TIME unix=5", line
    assert chan.dropped == ["Q rf=1 tx=2"], chan.dropped
    assert bytes(chan.sock.sent) == b"TIME\n", chan.sock.sent
    # 跳过两行再命中也要能过，dropped 记的是全部中间行
    chan = _OfflineChan([b"x\n", b"y\n", b"Q rf=7 tx=8\n"])
    line = chan.cmd("Q", expect="Q ")
    assert line == "Q rf=7 tx=8", line
    assert chan.dropped == ["x", "y"], chan.dropped
    return "跳过 1 行与 2 行错位，dropped 留痕"


def test_chan_resync_giveup():
    """连续对不上就抛 ChanError，错误信息里要带丢弃的行。"""
    chan = _OfflineChan([b"garbage\n", b"still bad\n", b"worse\n"])
    try:
        chan.cmd("Q", expect="Q ")
    except tcpchan.ChanError as exc:
        text = str(exc)
        assert "garbage" in text and "worse" in text, text
    else:
        raise AssertionError("连续 3 行对不上必须抛 ChanError")
    # resync=1 时一行不对就放弃，用来验证参数真的生效
    chan = _OfflineChan([b"garbage\n"])
    try:
        chan.cmd("Q", expect="Q ", resync=1)
    except tcpchan.ChanError as exc:
        assert "garbage" in str(exc), str(exc)
    else:
        raise AssertionError("resync=1 时单行垃圾必须抛 ChanError")
    return "默认 3 行、resync=1 各验一次"


def test_chan_drain_buf():
    """发送前 buf 里的旧字节必须清掉，不能当本条命令的回包。"""
    chan = _OfflineChan([b"Q rf=9 tx=9\n"], buf=b"Q rf=1 tx=2\nstale tail\n")
    line = chan.cmd("Q", expect="Q ")
    assert line == "Q rf=9 tx=9", line
    assert chan.buf == b"", chan.buf
    assert chan.dropped == [], "预置在 buf 里的旧行应在发送前丢掉，不算错位"
    return "buf 清空，返回的是新回包"


def test_chan_drain_socket():
    """用真 socketpair 验证：发送前已经躺在 socket 里的字节会被丢掉。"""
    left, right = socket.socketpair()
    left.settimeout(1.0)
    try:
        right.sendall(b"stale from previous command\n")

        def answer():
            try:
                right.recv(64)
                right.sendall(b"Q rf=1 tx=2\n")
            except OSError:
                pass

        worker = threading.Thread(target=answer, daemon=True)
        worker.start()
        chan = _PairChan(left)
        line = chan.cmd("Q", expect="Q ")
        worker.join(1.0)
        assert line == "Q rf=1 tx=2", line
        assert chan.dropped == [], chan.dropped
    finally:
        left.close()
        right.close()
    return "socketpair 上的旧字节被丢弃"


def test_chan_dropped_cap():
    """dropped 最多留 8 条，多了丢最旧的。"""
    chunks = [f"junk{i:02d}\n".encode() for i in range(9)] + [b"Q rf=1\n"]
    chan = _OfflineChan(chunks)
    line = chan.cmd("Q", expect="Q ", resync=10)
    assert line == "Q rf=1", line
    assert len(chan.dropped) == 8, chan.dropped
    assert chan.dropped[0] == "junk01" and chan.dropped[-1] == "junk08"
    return "9 行只留最近 8 行"


def test_chan_expect_table():
    """各命令必须把 expect 填上，值来自固件 net_tcp.c 的回包首词。"""
    chan = _RecordingChan()
    chan._auth()
    assert chan.ping()
    chan.q()
    chan.time()
    chan.dev_max()
    chan.dev_used()
    chan.dev(0)
    chan.set_time(1764300000)
    chan.cap(0x101)
    chan.capq_full()
    chan.capn()
    expected = [
        ("AUTH CHANGE-ME-TOKEN", "AUTH"),
        ("PING", "PONG"),
        ("Q", "Q "),
        ("TIME", "TIME"),
        ("DEV", "DEV"),
        ("DEV", "DEV"),
        ("DEV 0", "DEV"),
        ("TIME 1764300000", "TIME"),
        ("CAP 101", "CAP"),
        ("CAPQ", ("RX", "NONE")),
        ("CAPN", "N "),
    ]
    assert chan.calls == expected, chan.calls
    return "10 个命令的 expect 与 net_tcp.c 首词一致"


def test_dev_extra():
    """2026-11-30 固件给 DEV 回包末尾加了 mm=，14 段必须能解析。

    真实回包来自 net_tcp.c:1346 的 snprintf，CAN 设备的 mm 恒为 0，
    所以以后所有设备都是 14 段，解析器不能只认 13 段。
    """
    line = "DEV 2 TOF-1 ONL 3 3 32767 32767 1281 1281 60 0 40 mm=113"
    row = tcpchan.parse_dev_line(line)
    assert row["slot"] == 2 and row["name"] == "TOF-1"
    assert row["state"] == "ONL" and row["type"] == 3 and row["dev_class"] == 3
    assert row["id_lo"] == 32767 and row["id_hi"] == 32767
    assert row["frames"] == 1281 and row["units"] == 1281
    assert row["rate_x10"] == 60 and row["has_info"] == 0
    assert row["caps"] == 0x40
    assert row["extra"] == {"mm": 113}, row["extra"]
    # 前 13 段的解析结果必须和 13 段旧回包完全一致，只多一个 extra
    base = tcpchan.parse_dev_line(
        "DEV 2 TOF-1 ONL 3 3 32767 32767 1281 1281 60 0 40")
    base.pop("extra", None)
    same = {key: value for key, value in row.items() if key != "extra"}
    assert same == base, (same, base)
    # 13 段的旧回包仍然能解析
    old = tcpchan.parse_dev_line(
        "DEV 0 RECORDER ONL 1 1 257 261 1500 300 100 1 FF")
    assert old["extra"] == {} and old["name"] == "RECORDER"
    # 12 段仍然抛 DevError
    try:
        tcpchan.parse_dev_line("DEV 0 RECORDER ONL 1 1 257 261 1500 300 100")
    except tcpchan.DevError:
        pass
    else:
        raise AssertionError("12 段回包必须抛 DevError")
    # 尾部多一个不带等号的段：格式真坏了，必须抛
    try:
        tcpchan.parse_dev_line(
            "DEV 2 TOF-1 ONL 3 3 32767 32767 1281 1281 60 0 40 junk")
    except tcpchan.DevError:
        pass
    else:
        raise AssertionError("尾部非 key=value 段必须抛 DevError")
    # 多个尾部字段都要进 extra，值能转 int 就转
    multi = tcpchan.parse_dev_line(
        "DEV 2 TOF-1 ONL 3 3 32767 32767 1281 1281 60 0 40 mm=113 echo=1 tag=abc")
    assert multi["extra"] == {"mm": 113, "echo": 1, "tag": "abc"}, multi["extra"]
    return "14 段 mm=113，13 段回归，12 段与坏尾巴抛错"


def test_boot_module():
    """串口模块能导入，并且接口齐全（不打开端口）。"""
    try:
        from . import boot
    except ImportError:
        # 没装 pyserial 时 boot 不能导入；它是可选串口依赖，
        # 不该让整个离线自检判失败（2026-12-01 未装 pyserial 实测报 1 项 FAIL）。
        return "跳过：没装 pyserial（pip install pyserial 后重跑）"
    assert boot.BLOCK_BYTES == 128 and boot.APP_SIZE == 108 * 1024
    assert boot.APP_BASE == 0x08004000
    for name in ("probe", "erase", "write", "finish", "upgrade", "close"):
        assert hasattr(boot.SerialBoot, name), f"SerialBoot 缺 {name}"
    assert callable(boot.auto_upgrade), "缺 auto_upgrade"
    import gwlink
    assert gwlink.SerialBoot is boot.SerialBoot, "包的延迟导入没接上"
    return "SerialBoot 与 auto_upgrade 接口齐全"


def test_discovery_parse():
    """GW! 应答解析、广播地址计算与本机网卡枚举。"""
    line = "GW! F407-GW 1.0.0 192.168.1.100 020000000001 5000"
    info = discovery.parse_reply(line)
    assert info == {
        "ip": "192.168.1.100",
        "mac": "020000000001",
        "fw": "1.0.0",
        "model": "F407-GW",
        "port": 5000,
    }, info
    # 段数、首词、mac、端口任一不对都必须忽略
    assert discovery.parse_reply(
        "GW! F407-GW 1.0.0 192.168.1.100 020000000001") is None
    assert discovery.parse_reply(
        "GW2! F407-GW 1.0.0 192.168.1.100 020000000001 5000") is None
    assert discovery.parse_reply(
        "GW! F407-GW 1.0.0 192.168.1.100 020000000001 0") is None
    assert discovery.parse_reply(
        "GW! F407-GW 1.0.0 192.168.1.100 zz0000000001 5000") is None
    assert discovery.parse_reply("garbage") is None
    # 由地址和掩码算定向广播
    assert discovery.subnet_broadcast("192.168.1.10", "255.255.255.0") == "192.168.1.255"
    assert discovery.subnet_broadcast("10.1.2.3", "255.255.0.0") == "10.1.255.255"
    assert discovery.subnet_broadcast("bad", "255.255.255.0") is None
    targets = discovery.broadcast_targets(source_ip="192.168.1.10")
    assert ("192.168.1.255", discovery.DISCOVERY_PORT) in targets, targets
    assert ("255.255.255.255", discovery.DISCOVERY_PORT) in targets, targets
    # 本机网卡枚举不应抛异常，每项都要有地址和掩码
    interfaces = discovery.local_ipv4_interfaces()
    assert isinstance(interfaces, list)
    for item in interfaces:
        assert item["ip"] and item["mask"], item
    return "6 段解析、定向广播、本机网卡 %d 块" % len(interfaces)


def test_discovery_udp():
    """本地起假网关：discover 能收单播应答；没人答时返回空且不超时。"""
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(("127.0.0.1", 0))
    port = server.getsockname()[1]
    got = {}

    def serve():
        server.settimeout(2.0)
        try:
            data, peer = server.recvfrom(512)
            got["probe"] = data
            server.sendto(
                b"GW! F407-GW 1.0.0 192.168.1.100 020000000001 5000\r\n", peer)
        except OSError:
            pass

    worker = threading.Thread(target=serve, daemon=True)
    worker.start()
    found = discovery.discover(timeout=0.5, retries=1,
                               targets=[("127.0.0.1", port)])
    worker.join(1.0)
    server.close()
    assert got.get("probe") == b"GW? 1\r\n", got
    assert len(found) == 1, found
    assert found[0]["ip"] == "192.168.1.100"
    assert found[0]["mac"] == "020000000001"
    assert found[0]["port"] == 5000

    # 没人应答：返回空列表，耗时不超过 timeout
    silent = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    silent.bind(("127.0.0.1", 0))
    silent_port = silent.getsockname()[1]
    started = time.monotonic()
    empty = discovery.discover(timeout=0.3, retries=1,
                               targets=[("127.0.0.1", silent_port)])
    elapsed = time.monotonic() - started
    silent.close()
    assert empty == [], empty
    assert elapsed <= 0.3 + 0.25, elapsed
    return "单播应答解析成功，静默 %.2f 秒返回空" % elapsed


def test_discovery_interfaces_filter():
    """多网卡枚举：过滤回环/链路本地/0.0.0.0/坏地址，去重，补默认掩码。"""
    original = discovery._windows_interfaces
    discovery._windows_interfaces = lambda: [
        {"ip": "192.168.1.10", "mask": "255.255.255.0", "name": "以太网"},
        {"ip": "192.168.1.10", "mask": "255.255.255.0", "name": "重复项"},
        {"ip": "127.0.0.1", "mask": "255.0.0.0", "name": "回环"},
        {"ip": "169.254.1.1", "mask": "255.255.0.0", "name": "链路本地"},
        {"ip": "0.0.0.0", "mask": "0.0.0.0", "name": "未配置"},
        {"ip": "bad-ip", "mask": "255.255.255.0", "name": "坏地址"},
        {"ip": "10.1.2.3", "mask": "", "name": "无掩码"},
        {"ip": "172.16.0.5", "mask": "255.240.0.0", "name": "另一块"},
    ]
    try:
        items = discovery.local_ipv4_interfaces()
    finally:
        discovery._windows_interfaces = original
    assert [item["ip"] for item in items] == [
        "192.168.1.10", "10.1.2.3", "172.16.0.5"], items
    assert items[0]["mask"] == "255.255.255.0"
    assert items[1]["mask"] == discovery.DEFAULT_MASK, items[1]
    assert items[0]["name"] == "以太网", items[0]
    return "8 条原始项过滤成 3 块"


def test_discovery_targets_multi_nic():
    """/16 掩码、同子网去重、指定网卡、未枚举网卡按 /24 兜底。"""
    original = discovery._windows_interfaces
    discovery._windows_interfaces = lambda: [
        {"ip": "192.168.1.10", "mask": "255.255.255.0", "name": "A"},
        {"ip": "10.1.2.3", "mask": "255.255.0.0", "name": "B"},
        {"ip": "192.168.1.11", "mask": "255.255.255.0", "name": "C"},
    ]
    try:
        all_targets = discovery.broadcast_targets()
        one_target = discovery.broadcast_targets(source_ip="10.1.2.3")
        unknown = discovery.broadcast_targets(source_ip="172.20.1.9")
    finally:
        discovery._windows_interfaces = original
    port = discovery.DISCOVERY_PORT
    assert all_targets == [
        ("192.168.1.255", port),
        ("10.1.255.255", port),
        ("255.255.255.255", port),
    ], all_targets
    assert one_target == [("10.1.255.255", port),
                          ("255.255.255.255", port)], one_target
    assert unknown == [("172.20.1.255", port),
                       ("255.255.255.255", port)], unknown
    return "/16 定向广播 + 同子网去重 + 指定网卡 + /24 兜底"


def test_discovery_parse_edges():
    """非法应答：字段多/少、端口 0/65536、IPv6、非 hex、None、大小写。"""
    base = "GW! F407-GW 1.0.0 192.168.1.100 020000000001 5000"
    assert discovery.parse_reply(base + " extra") is None, "7 段应忽略"
    assert discovery.parse_reply(
        "GW! F407-GW 1.0.0 192.168.1.100 020000000001") is None, "5 段应忽略"
    assert discovery.parse_reply(
        "GW! F407-GW 1.0.0 192.168.1.100 020000000001 65536") is None
    assert discovery.parse_reply(
        "GW! F407-GW 1.0.0 192.168.1.100 020000000001 -1") is None
    assert discovery.parse_reply(
        "GW! F407-GW 1.0.0 ::1 020000000001 5000") is None, "IPv6 应忽略"
    assert discovery.parse_reply(
        "GW! F407-GW 1.0.0 192.168.1.100 02000000000G 5000") is None
    assert discovery.parse_reply(None) is None
    info = discovery.parse_reply(
        "  GW! F407-GW 1.0.0 192.168.1.100 02AABBCCDDEE 5000 \r\n")
    assert info is not None and info["mac"] == "02aabbccddee", info
    assert info["port"] == 5000, info
    return "7 种坏应答忽略，大写 MAC 归一成小写"


def test_discovery_timeout_budget():
    """静默目标的重试预算，以及非法 timeout/retries 立即返回空。"""
    silent = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    silent.bind(("127.0.0.1", 0))
    port = silent.getsockname()[1]
    try:
        started = time.monotonic()
        found = discovery.discover(timeout=0.2, retries=2,
                                   targets=[("127.0.0.1", port)])
        elapsed = time.monotonic() - started
    finally:
        silent.close()
    assert found == [], found
    assert elapsed <= 1.0, elapsed
    started = time.monotonic()
    assert discovery.discover(timeout="bad", retries="bad") == []
    assert time.monotonic() - started < 0.5, "非法参数不该先建 socket 再等"
    return "2 次重试 %.2f 秒内返回空；非法参数立即返回" % elapsed


def test_discovery_targets_injection():
    """targets 注入两个本地假网关：都收到 GW? 1，两条应答都解析。"""
    servers = []
    probes = []
    for index, ip in enumerate(("192.168.1.60", "192.168.1.61")):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", 0))
        sock.settimeout(2.0)
        servers.append((sock, ip, "02%010X" % (index + 1)))

    def serve(sock, ip, mac):
        try:
            data, peer = sock.recvfrom(512)
            probes.append(data)
            sock.sendto(
                ("GW! F407-GW 1.0.0 %s %s 5000\r\n" % (ip, mac)).encode(), peer)
        except OSError:
            pass

    workers = [threading.Thread(target=serve, args=(sock, ip, mac), daemon=True)
               for sock, ip, mac in servers]
    for worker in workers:
        worker.start()
    try:
        found = discovery.discover(
            timeout=0.5, retries=1,
            targets=[("127.0.0.1", sock.getsockname()[1])
                     for sock, _ip, _mac in servers])
    finally:
        for worker in workers:
            worker.join(1.0)
        for sock, _ip, _mac in servers:
            sock.close()
    assert probes == [b"GW? 1\r\n", b"GW? 1\r\n"], probes
    assert [item["ip"] for item in found] == [
        "192.168.1.60", "192.168.1.61"], found
    assert [item["mac"] for item in found] == [
        "020000000001", "020000000002"], found
    return "两个 targets 各收到 GW? 1，两条应答都解析"


def test_discovery_dedup_bad_reply():
    """同一台网关连答两次只留一条；垃圾行不影响后面的合法应答。"""
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(("127.0.0.1", 0))
    server.settimeout(2.0)
    port = server.getsockname()[1]

    def serve():
        try:
            _data, peer = server.recvfrom(512)
            server.sendto(b"garbage\r\n", peer)
            good = (b"GW! F407-GW 1.0.0 192.168.1.100 020000000001 5000\r\n")
            server.sendto(good, peer)
            server.sendto(good, peer)
        except OSError:
            pass

    worker = threading.Thread(target=serve, daemon=True)
    worker.start()
    try:
        found = discovery.discover(timeout=0.5, retries=1,
                                   targets=[("127.0.0.1", port)])
    finally:
        worker.join(1.0)
        server.close()
    assert len(found) == 1, found
    assert found[0]["ip"] == "192.168.1.100"
    return "垃圾行被忽略，重复应答按 (ip, mac) 去重"


def test_discovery_subnet_broadcast_edges():
    """/32、/31、/0、非连续掩码、非法掩码、IPv6 掩码。"""
    assert discovery.subnet_broadcast(
        "10.0.0.5", "255.255.255.255") == "10.0.0.5"
    assert discovery.subnet_broadcast(
        "10.0.0.5", "255.255.255.254") == "10.0.0.5"
    assert discovery.subnet_broadcast(
        "10.0.0.5", "0.0.0.0") == "255.255.255.255"
    assert discovery.subnet_broadcast(
        "10.0.0.5", "255.0.255.0") == "10.255.0.255"
    assert discovery.subnet_broadcast(
        "10.0.0.5", "255.255.255.999") is None
    assert discovery.subnet_broadcast(
        "::1", "255.255.255.0") is None
    return "/32 原样、/0 全广播、非连续掩码按位或"


def test_chan_partial_line():
    """一行被 TCP 拆成两次 recv，Chan 必须拼回来再解析。"""
    chan = _OfflineChan([b"Q rf=1", b" tx=2\n"])
    line = chan.cmd("Q", expect="Q ")
    assert line == "Q rf=1 tx=2", line
    return "两段字节拼成 Q rf=1 tx=2"


def test_chan_timeout():
    """recv 超时必须向上抛 OSError，不能被 cmd 吞成空回包。"""
    class TimeoutSock:
        def __init__(self):
            self.sent = bytearray()

        def recv(self, size):
            raise socket.timeout("timed out")

        def sendall(self, data):
            self.sent += bytes(data)

        def fileno(self):
            raise OSError("假 socket 没有文件描述符")

        def close(self):
            pass

    class TimeoutChan(tcpchan.Chan):
        def __init__(self):
            self.host = "offline"
            self.port = 0
            self.timeout = 0.01
            self.buf = b""
            self.dropped = []
            self.sock = TimeoutSock()

    chan = TimeoutChan()
    try:
        chan.cmd("Q", expect="Q ")
    except socket.timeout:
        pass
    else:
        raise AssertionError("recv 超时必须抛 socket.timeout")
    assert bytes(chan.sock.sent) == b"Q\n", chan.sock.sent
    return "超时抛 OSError，命令已经发出"


def test_uds_message_edges():
    """空报文、短否定响应、坏种子、坏 ISO-TP 帧都要明确报错。"""
    assert uds.fmt(b"") == ""
    assert uds.fmt(None) == "无响应"
    assert uds.is_positive(b"") is False
    assert uds.is_negative(b"\x7f\x27") is False
    assert uds.nrc(b"\x7f\x27") is None
    assert uds.nrc(b"\x7f\x27\x78") == 0x78
    assert uds.is_pending(b"\x7f\x27\x78")
    assert not uds.is_pending(b"\x7f\x27\x24")
    try:
        uds.calc_key(b"\x01\x02\x03")
    except ValueError:
        pass
    else:
        raise AssertionError("3 字节种子必须抛 ValueError")
    for frames in ([], [b""], [b"\x00" + bytes(7)], [b"\x10\x10"]):
        try:
            uds.iso_tp_reassemble(frames)
        except ValueError:
            pass
        else:
            raise AssertionError("非法 ISO-TP 帧必须抛 ValueError: %r" % (frames,))
    return "空报文/短帧/坏种子/坏 ISO-TP 都明确报错"


def test_recparse_edges():
    """parse_kv 的非数字忽略与重复键覆盖，以及 classify 的判断优先级。"""
    # RE_KV 只认整数，d=3.5 会被截成 d=3；STAT 行不会出现小数，这里锁定现状。
    parsed = recparse.parse_kv("STAT a=1 b=-2 c=x d=3.5")
    assert parsed == {"a": 1, "b": -2, "d": 3}, parsed
    assert recparse.parse_kv("a=1 a=2") == {"a": 2}, "重复键后者覆盖"
    assert recparse.parse_kv("") == {}
    assert recparse.classify("APP: img ver=1 build=2") == "BOOT"
    assert recparse.classify("DISP temp=20") == "DBG"
    assert recparse.classify("DHT22 FAILED") == "ERR", "错误判据在 DBG 前面"
    assert recparse.classify("  REC,seq<1>  ") == "REC", "首尾空白不影响分类"
    assert recparse.classify_pair("   ") == (None, None)
    return "整数截断、重复键覆盖、ERR 优先于 DBG"


def test_dev_line_malformed_edges():
    """DEV/DEVN/CAPQ 的坏行必须抛专用异常，不能静默返回半个字典。"""
    for bad in ("DEV x EMPTY", "DEV 0 EMPTY extra", "DEV 0", "DEV"):
        try:
            tcpchan.parse_dev_line(bad)
        except tcpchan.DevError:
            pass
        else:
            raise AssertionError("坏 DEV 行必须抛 DevError: %r" % bad)
    bad_caps = "DEV 0 RECORDER ONL 1 1 257 261 1500 300 100 1 ZZ"
    try:
        tcpchan.parse_dev_line(bad_caps)
    except tcpchan.DevError:
        pass
    else:
        raise AssertionError("caps 非十六进制必须抛 DevError")
    for bad in ("DEVN 4", "DEVN x 2", "DEVN 4 2 9", "DEV 4 2"):
        try:
            tcpchan.parse_devn_line(bad)
        except tcpchan.DevError:
            pass
        else:
            raise AssertionError("坏 DEVN 行必须抛 DevError: %r" % bad)
    for bad in ("RX 101 zz", "RX ZZZ 00"):
        try:
            tcpchan.parse_capq_line_full(bad)
        except tcpchan.ChanError:
            pass
        else:
            raise AssertionError("坏 CAPQ 行必须抛 ChanError: %r" % bad)
    return "DEV/DEVN/CAPQ 的坏行都抛专用异常"


def test_package():
    """包的基础导出。"""
    import gwlink
    assert gwlink.__version__ == "1.0.0"
    assert gwlink.Chan is tcpchan.Chan
    assert gwlink.Uds is uds.Uds
    assert gwlink.crc16_kermit is crc16_kermit
    return f"版本 {gwlink.__version__}"


def main() -> int:
    print("gwlink 自检（不连网关，不开串口）")
    print("")
    cases = [
        ("CRC-16/KERMIT 锚点", test_crc),
        ("ISO-TP 256 字节分帧与重组", test_isotp),
        ("REC 行解析与行分类", test_recparse),
        ("UDS 正负响应与密钥", test_uds_messages),
        ("Uds 请求复用外部 Chan", test_uds_request),
        ("DEV 五条真机原文解析", test_dev_lines),
        ("DEV 14 段 mm= 向前兼容", test_dev_extra),
        ("Chan 的 Q/TIME/CAPQ 行解析", test_chan_lines),
        ("CAPQ 带 ID 与 NONE", test_capq_id),
        ("命令回包错位后自愈", test_chan_resync),
        ("错位超过 resync 抛 ChanError", test_chan_resync_giveup),
        ("发送前清掉 buf 废字节", test_chan_drain_buf),
        ("发送前清掉 socket 废字节", test_chan_drain_socket),
        ("dropped 只留最近 8 条", test_chan_dropped_cap),
        ("各命令 expect 与固件首词一致", test_chan_expect_table),
        ("网关发现：应答解析与广播地址", test_discovery_parse),
        ("网关发现：UDP 单播应答与静默", test_discovery_udp),
        ("网关发现：多网卡枚举与过滤", test_discovery_interfaces_filter),
        ("网关发现：/16 掩码与多网卡广播目标", test_discovery_targets_multi_nic),
        ("网关发现：非法应答边界", test_discovery_parse_edges),
        ("网关发现：重试超时预算", test_discovery_timeout_budget),
        ("网关发现：targets 注入两个假网关", test_discovery_targets_injection),
        ("网关发现：重复应答去重", test_discovery_dedup_bad_reply),
        ("网关发现：子网广播掩码边界", test_discovery_subnet_broadcast_edges),
        ("Chan：一行拆两次 recv", test_chan_partial_line),
        ("Chan：recv 超时向上抛", test_chan_timeout),
        ("UDS：空报文与坏帧边界", test_uds_message_edges),
        ("REC：非数字/重复键与分类优先级", test_recparse_edges),
        ("DEV/DEVN/CAPQ：坏行抛专用异常", test_dev_line_malformed_edges),
        ("boot 串口模块接口", test_boot_module),
        ("包导出", test_package),
    ]
    for name, func in cases:
        _check(name, func)
    print("")
    if FAILED:
        print(f"失败 {len(FAILED)} 项：" + "、".join(FAILED))
        return 1
    print(f"全部通过（{len(cases)} 项）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
