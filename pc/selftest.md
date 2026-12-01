# PC 侧自检怎么跑

> 三个自检都**不需要板子**，用于回归"解析器、CRC、状态机"这些纯逻辑。
> 真机回归是另一套：`tools/regress.py <网关IP>`，需要网关在线。

---

## 0. 环境

- Python **3.8+**（开发机用 3.14）
- 标准库即可；`recorder_gui.pyw` 需要 **pyserial**（`pip install pyserial`）
- 两个 GUI 需要 tkinter（Windows 官方 Python 自带）
- 在 **`pc/` 目录下**执行（`gwlink` 是包，要靠当前目录导入）

```bash
cd pc
```

---

## 1. `gwlink` 协议库自检

```bash
python -m gwlink.selftest
```

覆盖（31 项，2026-11-30）：

| 组 | 检查什么 |
|---|---|
| CRC | CRC-16/KERMIT 锚点 `0x2189`；改一个字节结果必须变 |
| 行解析 | `REC` / `KV` 行的字段数、单位、哨兵值 |
| 通道 | `tcpchan.Chan` 的拆包/粘包/超时/错位自愈 |
| ISO-TP | 单帧、首帧+连续帧、流控、超缓冲拒收 |
| UDS | 会话、安全访问、读取 DID、例程控制 |
| Boot | 串口升级帧格式、CRC、重试 |
| 发现 | 6 段应答解析、非法首词/段数/端口、广播地址计算、多网卡枚举、去重、超时预算 |

判据：**退出码 0**，输出末尾 `全部通过（31 项）`。
没装 pyserial 时 `Boot` 一项会打印 `跳过：没装 pyserial…`，其余照跑、仍然退出码 0
（串口升级功能本身需要 pyserial，见第 3 节）。

---

## 2. 网关上位机自检

```bash
python gateway_gui.pyw --selftest
```

覆盖：

- 设备表的在线/离线/灰化状态机；
- 时间页三个钟的差值计算；
- 哨兵值显示（65535 / -32768 / 0 不画成正常值）；
- 断线状态机（CONNECTED → STALE → OFFLINE）；
- 发现成功/失败/多台的界面路径（用假数据，不连真机）；
- 连接成功后标签文字、失败时不清空已输入 IP。

判据：输出 `SELFTEST PASS`，**退出码 0**。失败会打印具体断言。

---

## 3. 记录仪上位机自检

```bash
python recorder_gui.pyw --selftest
```

覆盖：哨兵量程、曲线断点、断线状态机、ISO-TP 抓帧解析、Boot 升级向导的纯逻辑部分。

判据：输出 `检查 N 项，失败 0 项`，**退出码 0**。
2026-11-30 实测 N = **125**（这个数字会随用例增加，别把它当常量）。

---

## 4. 离线回归 `regress.py`

```bash
python ../tools/regress.py --offline --verbose
```

或者先 `cd` 到仓库根：

```bash
python tools/regress.py --offline --verbose
```

覆盖：表结构、行解析、本地假 HTTP / 假 Modbus / 假 TCP、配置常量。

2026-11-30 实测：

```
105 项：PASS 23 / FAIL 0 / SKIP 82，退出码 2
```

**退出码 2 不是失败**：表示"没有 FAIL，但有 SKIP（需要板子的项没跑）"。
判据：

| 退出码 | 含义 |
|---:|---|
| 0 | 全部 PASS（可以有 WARN） |
| 1 | 至少一条 FAIL |
| 2 | 没有 FAIL，但有 SKIP（设备不可达或 `--offline`） |

**看到 2 就是"这次没测全"，不是通过。** 上板后跑：

```bash
python tools/regress.py 192.168.1.100 --verbose
```

---

## 5. 常见失败

| 现象 | 原因 / 处理 |
|---|---|
| `ModuleNotFoundError: gwlink` | 不在 `pc/` 目录下执行 |
| `缺少 pyserial` | `pip install pyserial` |
| `No module named tkinter` | 用了精简版 Python；换官方安装包 |
| `--selftest` 卡住 | 某个用例在等网络/串口；自检不应该连硬件，检查是否混入了真机路径 |
| `regress.py` 报 `AUTH FAIL` | 固件/PC/回归三处 token 不一致（见根 README 第 9 节） |
| 真机回归第二遍失败 | TCP 5000 单连接；两遍之间至少等 6 秒，并确认没有别的客户端占着 |

---

## 6. 真机回归的硬约束（摘要）

- TCP 5000 **一次只容一条连接**；跑之前先确认没有上位机/脚本占着。
- 两次连接之间至少等 **6 秒**。
- 连之前先 `PING`，确认链路活着。
- `SKIP` 不能改写成 `PASS`；`WARN` 不是 `FAIL`（例如湿度 65535 是已知哨兵）。
- 每条结果都存原始输出，不要只写"全过"。

完整测试矩阵（L0/L1/L2/L3 分层、每条防什么风险）见 `docs/` 与
`tools/regress.py` 的 `CHECKS` 表。
