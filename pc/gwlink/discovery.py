# -*- coding: utf-8 -*-
"""UDP 广播发现网关（端口 5002）。

协议（详见 docs/04-协议-网关发现.md）：
    PC  → 广播        GW? 1
    网关 → 单播回答    GW! <model> <fw> <ip> <mac> <tcp_port>

为什么单独成模块：发现要枚举本机多块网卡、算子网广播、重试等待，
放在 GUI 里既不好离线测试，也容易堵住界面线程。
本模块不 import tkinter、不建 TCP 连接、不修改任何全局状态。

为什么不做二层发现：W5500 要做 MACRAW 裸收发以太网帧才能发现
"还没 IP 的设备"，代价远大于收益；网关有静态 IP，广播就够。
"""

import ipaddress
import socket
import sys
import time

# 端口避开 5000 命令 / 5001 上行 / 502 Modbus / 80 HTTP
DISCOVERY_PORT = 5002

# 版本号只在查询行里；以后改协议就升这个数
PROBE_VERSION = 1
PROBE_LINE = "GW? %d\r\n" % PROBE_VERSION
REPLY_PREFIX = "GW!"

# 两次重试之间等 300 ms（WIZnet Configuration Tool 的同类工具也是这个量级）
RETRY_GAP = 0.3

# 收到第一台应答后再多等这么久，用来收同一批广播里其它网关的回包。
# 为什么不收到就立刻返回：多网关现场几台几乎同时回，立刻返回会漏掉后面的。
# 为什么取 0.25：局域网 UDP 往返实测 3~5 ms（F407 侧 2026-11-30 实测），250 ms 足够收齐。
HIT_GRACE = 0.25
REPLY_MAX = 512

# 非 Windows 的兜底枚举拿不到掩码，按 /24 估（家庭和实验室网络最常见）
DEFAULT_MASK = "255.255.255.0"


def _windows_interfaces():
    """Windows：用 iphlpapi.GetAdaptersInfo 枚举 IPv4 地址和掩码。

    为什么不用 socket.getaddrinfo(hostname)：Windows 的 DNS 注册常常只登记
    默认网卡，实测这台机器只返回 WLAN 的地址，以太网的地址
    完全看不到（2026-11-30 实测），只发全局广播会搜不到网关。
    ctypes 是标准库，这里没有引入第三方依赖。
    """
    if sys.platform != "win32":
        return []
    try:
        import ctypes
        from ctypes import wintypes
    except ImportError:
        return []

    class IP_ADDR_STRING(ctypes.Structure):
        pass

    IP_ADDR_STRING._fields_ = [
        ("Next", ctypes.POINTER(IP_ADDR_STRING)),
        ("IpAddress", ctypes.c_char * 16),
        ("IpMask", ctypes.c_char * 16),
        ("Context", wintypes.DWORD),
    ]

    class IP_ADAPTER_INFO(ctypes.Structure):
        pass

    IP_ADAPTER_INFO._fields_ = [
        ("Next", ctypes.POINTER(IP_ADAPTER_INFO)),
        ("ComboIndex", wintypes.DWORD),
        ("AdapterName", ctypes.c_char * 260),
        ("Description", ctypes.c_char * 132),
        ("AddressLength", wintypes.UINT),
        ("Address", ctypes.c_ubyte * 8),
        ("Index", wintypes.DWORD),
        ("Type", wintypes.UINT),
        ("DhcpEnabled", wintypes.UINT),
        ("CurrentIpAddress", ctypes.POINTER(IP_ADDR_STRING)),
        ("IpAddressList", IP_ADDR_STRING),
        ("GatewayList", IP_ADDR_STRING),
        ("DhcpServer", IP_ADDR_STRING),
        ("HaveWins", wintypes.BOOL),
        ("PrimaryWinsServer", IP_ADDR_STRING),
        ("SecondaryWinsServer", IP_ADDR_STRING),
        ("LeaseObtained", ctypes.c_int64),
        ("LeaseExpires", ctypes.c_int64),
    ]

    try:
        iphlpapi = ctypes.WinDLL("iphlpapi.dll")
        iphlpapi.GetAdaptersInfo.argtypes = [ctypes.c_void_p,
                                             ctypes.POINTER(wintypes.ULONG)]
        iphlpapi.GetAdaptersInfo.restype = wintypes.ULONG
    except (OSError, AttributeError):
        return []

    size = wintypes.ULONG(0)
    # 111 = ERROR_BUFFER_OVERFLOW，第一次调用只问需要多大缓冲
    if iphlpapi.GetAdaptersInfo(None, ctypes.byref(size)) not in (0, 111):
        return []
    if size.value == 0:
        return []
    buffer = (ctypes.c_ubyte * size.value)()
    if iphlpapi.GetAdaptersInfo(ctypes.byref(buffer), ctypes.byref(size)) != 0:
        return []

    def cstr(field, encoding="latin-1"):
        return bytes(field).split(b"\0", 1)[0].decode(encoding, "replace")

    result = []
    node = ctypes.cast(buffer, ctypes.POINTER(IP_ADAPTER_INFO))
    while node:
        info = node.contents
        name = cstr(info.Description, "gbk")
        entry = info.IpAddressList
        while True:
            ip = cstr(entry.IpAddress)
            mask = cstr(entry.IpMask)
            if ip and ip != "0.0.0.0":
                result.append({"ip": ip, "mask": mask, "name": name})
            if not entry.Next:
                break
            entry = entry.Next.contents
        node = info.Next if info.Next else None
    return result


def _fallback_interfaces():
    """非 Windows 或系统接口不可用时的兜底枚举。

    主机名解析只能拿到登记在 DNS 或主机名上的地址，掩码也拿不到，
    所以按 /24 估；默认路由地址再补一条。这是尽力而为，不是精确枚举。
    """
    found = []
    seen = set()

    def add(ip, name):
        if ip and ip not in seen:
            seen.add(ip)
            found.append({"ip": ip, "mask": DEFAULT_MASK, "name": name})

    try:
        infos = socket.getaddrinfo(socket.gethostname(), None,
                                   socket.AF_INET, socket.SOCK_DGRAM)
    except OSError:
        infos = []
    for info in infos:
        add(info[4][0], "主机名")
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        # UDP connect 不发包，只让系统选默认出口网卡
        probe.connect(("8.8.8.8", 80))
        add(probe.getsockname()[0], "默认路由")
    except OSError:
        pass
    finally:
        probe.close()
    return found


def local_ipv4_interfaces():
    """本机所有可用 IPv4 网卡，每项含 ip / mask / name。

    过滤 0.0.0.0、回环和 169.254 链路本地地址。
    """
    raw = _windows_interfaces() or _fallback_interfaces()
    out = []
    seen = set()
    for item in raw:
        ip = str(item.get("ip") or "")
        try:
            addr = ipaddress.ip_address(ip)
        except ValueError:
            continue
        if addr.is_loopback or addr.is_link_local or str(addr) == "0.0.0.0":
            continue
        if str(addr) in seen:
            continue
        seen.add(str(addr))
        out.append({"ip": str(addr),
                    "mask": item.get("mask") or DEFAULT_MASK,
                    "name": item.get("name") or ""})
    return out


def local_ipv4_addresses():
    """只要地址列表，界面上的网卡下拉框用。"""
    return [item["ip"] for item in local_ipv4_interfaces()]


def subnet_broadcast(ip, mask=DEFAULT_MASK):
    """由地址和掩码算定向广播地址；参数不合法返回 None。

    例：192.168.1.10 + 255.255.255.0 -> 192.168.1.255
    """
    try:
        addr = ipaddress.ip_address(str(ip))
        netmask = ipaddress.ip_address(str(mask))
    except ValueError:
        return None
    if addr.version != 4 or netmask.version != 4:
        return None
    value = int(addr) | (~int(netmask) & 0xFFFFFFFF)
    return str(ipaddress.ip_address(value))


def broadcast_targets(source_ip=None, port=DISCOVERY_PORT):
    """本次探测要发往的 (地址, 端口) 列表。

    source_ip 为空时枚举所有网卡，每个子网一条定向广播；指定网卡时只算那一块。
    末尾一定补一条 255.255.255.255：部分网络只认全局广播，
    但 Windows 只从默认路由那块网卡发它，所以定向广播不能省。
    """
    targets = []
    seen = set()
    matched = False
    for item in local_ipv4_interfaces():
        if source_ip and item["ip"] != source_ip:
            continue
        matched = True
        bcast = subnet_broadcast(item["ip"], item.get("mask") or DEFAULT_MASK)
        if bcast and bcast not in seen:
            seen.add(bcast)
            targets.append((bcast, port))
    if source_ip and not matched:
        # 下拉框里选了但系统枚举不到（例如虚拟网卡），仍按 /24 试一次
        bcast = subnet_broadcast(source_ip, DEFAULT_MASK)
        if bcast and bcast not in seen:
            seen.add(bcast)
            targets.append((bcast, port))
    if "255.255.255.255" not in seen:
        targets.append(("255.255.255.255", port))
    return targets


def parse_reply(line):
    """解析一行 GW! 应答；格式不对返回 None。

    格式固定 6 段：GW! <model> <fw> <ip> <mac> <tcp_port>。
    mac 必须 12 位十六进制，tcp_port 必须 1..65535。
    首词不是 GW! 的应答一律忽略，留给以后的新版本格式扩展。
    """
    parts = str(line).strip().split()
    if len(parts) != 6 or parts[0] != REPLY_PREFIX:
        return None
    model, fw, ip, mac, port_text = parts[1:]
    try:
        addr = ipaddress.ip_address(ip)
    except ValueError:
        return None
    if addr.version != 4:
        return None
    if len(mac) != 12:
        return None
    try:
        int(mac, 16)
    except ValueError:
        return None
    try:
        port = int(port_text)
    except ValueError:
        return None
    if not 1 <= port <= 65535:
        return None
    return {
        "ip": str(addr),
        "mac": mac.lower(),
        "fw": fw,
        "model": model,
        "port": port,
    }


def discover(timeout=1.0, retries=3, source_ip=None, targets=None):
    """返回找到的网关列表；找不到返回空列表，不抛异常。

    每项含 ip / mac / fw / model / port。timeout 是单次尝试的等待上限，
    总耗时不超过 timeout * retries（300 ms 重试间隔也算在这个预算里）。
    source_ip 是界面网卡下拉框选中的本机地址，None 表示全部网卡。
    targets 只给离线自检用（例如指向 127.0.0.1 的假网关），正常调用不传。
    """
    try:
        timeout = max(0.05, float(timeout))
        retries = max(1, int(retries))
    except (TypeError, ValueError):
        return []

    if targets is None:
        targets = broadcast_targets(source_ip=source_ip)
    else:
        targets = [(str(host), int(port)) for host, port in targets]

    probe = PROBE_LINE.encode("ascii")
    found = {}
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.bind((source_ip or "0.0.0.0", 0))
        deadline = time.monotonic() + timeout * retries
        for attempt in range(retries):
            for host, port in targets:
                try:
                    sock.sendto(probe, (host, port))
                except OSError:
                    continue
            wait_until = min(deadline, time.monotonic() + timeout)
            grace_until = None
            while True:
                wait_end = wait_until
                if grace_until is not None:
                    wait_end = min(wait_until, grace_until)
                remain = wait_end - time.monotonic()
                if remain <= 0:
                    break
                sock.settimeout(remain)
                try:
                    data, _peer = sock.recvfrom(REPLY_MAX)
                except socket.timeout:
                    break
                except OSError:
                    break
                info = parse_reply(data.decode("ascii", "replace"))
                if info is not None:
                    found[(info["ip"], info["mac"])] = info
                    if grace_until is None:
                        grace_until = time.monotonic() + HIT_GRACE
            if found:
                # 已经有结果就别再重试：实测一台网关 3~5 ms 就回齐，
                # 等满 timeout*retries 只是把 0.1 秒的事拖成 3 秒。
                break
            if attempt + 1 < retries:
                remain = deadline - time.monotonic()
                if remain <= 0:
                    break
                time.sleep(min(RETRY_GAP, remain))
    except OSError:
        return []
    finally:
        sock.close()
    return [found[key] for key in sorted(found)]
