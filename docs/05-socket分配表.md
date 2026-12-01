# 05 · W5500 socket 分配表

> W5500 一共 **8 个 socket**（0~7），每个默认 2 KB 收发缓冲。全部已分配，没有空余。
> 加网络模块前先看这张表，再搜代码里的"范围宏"（`WEB_SN_*`），不要只看单个 `#define XXX_SN`。

---

## 1. 分配

| socket | 归属 | 端口 / 协议 | 文件 | 说明 |
|---:|---|---|---|---|
| 0 | 命令通道 | TCP **5000** | `net_tcp.c` | PING / Q / CAN 转发，一行一问一答 |
| 1 | Modbus TCP 从站 | TCP **502** | `modbus_tcp.c` | 24 个保持寄存器 + 8 线圈 |
| 2 | HTTP | TCP **80** | `web_srv.c` | 与 3、4 轮转，3 个并发连接 |
| 3 | HTTP | TCP **80** | `web_srv.c` | 同上 |
| 4 | HTTP | TCP **80** | `web_srv.c` | 同上 |
| 5 | 网关发现 | UDP **5002** | `net_tcp.c` | `GW? 1` → `GW!`，单播应答 |
| 6 | **预留** | — | — | 不开 socket；不要随便占 |
| 7 | 文件补传 | TCP **5001** | `net_up.c` | 按 PC 请求的 offset 发 CSV 块 |

代码里的常量：

| 常量 | 值 | 位置 |
|---|---:|---|
| `TCP_SN`（命令通道） | 0 | `net_tcp.c` |
| `MB_SN` | 1 | `modbus_tcp.c` |
| `WEB_SN_FIRST` / `WEB_SN_COUNT` | 2 / **3** | `web_srv.h` |
| `DISC_SN` | 5 | `net_tcp.c` |
| `NET_UP_SN` | 7 | `net_up.c` |
| 预留 | 6 | 无宏 |

`/api/net` 的 `s[]` 数组把 8 个 socket 的状态都列出来：0=TCP、1=MB、2~4=WEB、5=DISC、6=RESERVED、7=UP。

---

## 2. 为什么单独拿一张表出来：一次真实的撞车

第一版把补传通道放在 **socket 3**，而 `web_srv.c` 当时是 `WEB_SN_FIRST=2` + `WEB_SN_COUNT=6`，
**占了 2~7**。表现是：

- 5001 端口永远不监听；
- `g_up` 全零；
- 但**没有任何报错**。

原因：Web 把 socket 3 重新 `socket()` + `listen(80)` 了，
`getSn_SR(3)` 读到的是 `LISTEN`（80 端口的），看起来"很正常"。

修法：Web 从 6 个减到 3 个（2~4），补传改 socket 7，发现用 socket 5。
完整过程见 [06-故障案例.md](06-故障案例.md) 案例 7。

**教训**：`WEB_SN_FIRST + idx` 这种"范围占用"最容易撞。新模块上线前先搜：

```bash
grep -rn "WEB_SN_\|#define .*_SN\s" firmware/F407/Drivers/User/
```

---

## 3. 规矩

1. **新加网络模块前，先搜 `WEB_SN_FIRST` / `WEB_SN_COUNT`**。
2. 改 socket 号之后，**必须同时确认五个端口都在**：

   ```powershell
   foreach ($p in 5000, 502, 80, 5001) {
       "$p : " + (Test-NetConnection 192.168.1.100 -Port $p -InformationLevel Quiet)
   }
   # 再加一条 UDP 5002：
   python -c "from gwlink.discovery import discover; print(discover(timeout=0.3, retries=1))"
   ```

   全 True / 能发现才算没撞。

3. 每个 socket 的 2 KB 缓冲是硬约束：
   - 网页 38,459 B 必须分块发（按 `getSn_TX_FSR`，每次 ≤1 KB 正文）；
   - 补传块 ≤512 B（hex 后 1024 字符 + 帧头 ≈1.07 KB，塞得进 2 KB）；
   - 命令通道回包上限 400 B。
4. **自愈要按 socket 单独做**：`Net_TcpReopen()` / `Modbus_TcpReopen()` /
   `Web_SrvReopen()` / `Net_DiscoveryReopen()` / `Net_UpReopen()` 只重开自己那一个，
   不重置寄存器和连接以外的东西。

---

## 4. 症状对照

| 症状 | 最可能的原因 |
|---|---|
| 端口不监听，`g_up` 全零，但别的端口都好 | socket 号撞了（尤其和 Web 的 2~4 范围撞） |
| `g_up.stage` 停在 1 | 轮询进了但没走到 `socket()` 分支 |
| `g_up.stage` 停在 2 | `socket()` 成功但 `listen()` 失败 |
| `g_up.poll_cnt` 不涨 | `Net_UpPoll()` 根本没被调用（查主循环） |
| `last_sr` 一直是 `0x14`（LISTEN）但连不上 | 监听在错的端口，或 socket 被别的模块抢走 |
| `DISC` 的 `sr` 不是 `0x22`（UDP） | UDP socket 没开成功，或 `socket()` 还在等 TCP 状态 |
| 网页打开几次后 80 端口不响应 | HTTP socket 泄漏；看 `/api/log` 的 `reopen` 计数 |

---

## 5. 和 socket 相关的命令

| 命令 | 看什么 |
|---|---|
| `Q` | `drop` / `bad` / `c2*` 等转发计数 |
| `DISC` | `sn=5 sr=34 port=5002 req=.. ok=.. bad=.. drop=.. rc=.. rf=..` |
| `TRACE` | 命令通道 32 条状态变化（含 `Sn_SR` / `Sn_IR`） |
| `TCPD` | send 失败 / 部分写 / CLOSE_WAIT / 重开次数 |
| `WDRST` | 主动跑一次 W5500 自愈（会短暂断网） |
| `/api/net` | 8 个 socket 的当前状态、W5500 版本、链路 |

---

## 6. 当前限制

| 限制 | 说明 |
|---|---|
| 0 个空余 socket | 要再加服务，必须复用或砍掉一个（例如把 HTTP 3 降到 1） |
| TCP 5000 单连接 | 一次只服务一个客户端；第二个会 RST/超时 |
| HTTP 3 并发 | 第 4 个连接要等前面的释放；大页面分块发送期间占用较久 |
| 无动态端口 | 所有端口编译期固定 |
