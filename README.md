# gc-gateway · STM32F407 工业 CAN 网关

> 一块 240×240 彩屏的 CAN 网关。它把现场 CAN 总线上的一组 8 字节帧，解成**有名字、有单位、有地址**的量，
> 再通过 Modbus TCP、HTTP/JSON、文件补传、无线摘要四条出口对外提供；本机屏幕和 SD 卡镜像账本是另外两条本地出口。
>
> 仓库里是：F407 固件自研代码 + PC 侧协议库/两个上位机 + 网页源模板 + 离线回归脚本 + 一套项目教学文档。

---

## 1. 30 秒看懂

| 项 | 内容 |
|---|---|
| 主控 | STM32F407ZGT6，168 MHz，1 MB Flash / 128 KB SRAM（FreeRTOS 双任务） |
| 网络 | W5500 硬协议栈（SPI1，42 MHz），8 个 socket 已全部规划（6 号预留） |
| 总线 | CAN1 + CAN2，500 kbps，11 位标准帧 |
| 显示 | ST7789 1.54" 240×240（SPI3）+ LVGL 8.3.9，EC11 编码器导航 |
| 南向 | F103 工业记录仪节点（0x101~0x105 遥测、0x201/0x301 命令、0x2E0/0x3E0 诊断/OTA、0x0A0 对时） |
| 北向 | TCP 5000 行命令、Modbus TCP 502（24 寄存器）、HTTP 80（38 KB 单页 + 5 个只读 JSON）、TCP 5001 文件补传（uplink）、UDP 5002 发现 |
| 扩展 | USART3 接 ToF 激光测距（Modbus RTU 主站）、USART6 接 ESP32-S3（1 Hz 业务摘要） |
| 存储 | SDIO 4 位 SD 卡，CSV 镜像账本 + 断网补传 |

**它不是采集板**，是"中转 + 解码 + 多出口 + 展示"的网关；数据源头是 F103 记录仪（其完整工程不在本仓库）。

**三块板各管一段**：F103 记录仪（现场层：传感器采集 + 本地原始账本，代码不在本仓库）→
F407 网关（本仓库：CAN 解码 + Modbus/HTTP/TCP 出口 + 屏幕）→ ESP32-S3（无线摘要，代码不在本仓库）。
W5500 是挂在 F407 上的以太网控制器，不是独立单板；PC 是外部客户端，不是节点。

---

## 2. 架构

下图里 **板① = F103 记录仪**、**板② = F407 网关（本仓库）**、**板③ = ESP32-S3**；
W5500（以太网控制器）和 PC（客户端）不是单板。箭头方向一律按"谁发给谁"画。

```
        现场层（CAN 500 kbps，双绞线，两端 120 Ω）
  ┌──────────────────────┐
  │ F103 工业记录仪       │  0x101 温/湿/压
  │ 传感器 10 Hz          │  0x102 序号/状态/布局版本/RTC
  │ 本地 SD 原始账本      │  0x103 加速度 + 电池
  └──────────┬───────────┘  0x104 角速度 + 光照
             │              0x105 芯片温度 + 距离 + tick
             │  CAN1 (PB8/PB9)
             ▼
  ┌──────────────────────────────────────────────────────────────┐
  │ F407 网关（168 MHz）                                          │
  │                                                              │
  │  CAN1 接收中断 ──只入队──► 主循环解码 ──► s_data（带单位）     │
  │                                   │                          │
  │        ┌──────────────────────────┼───────────────────┐      │
  │        ▼                          ▼                   ▼      │
  │   SD 镜像账本               Modbus/HTTP/TCP        LVGL 屏幕   │
  │   0:\REC\GWxxxx.CSV         （W5500 以太网）        240×240     │
  │        │                          │                   ▲      │
  │        ▼                          │                   │      │
  │   补传服务 :5001                  │             EC11 编码器   │
  │        │                          │                          │
  │  CAN2 路由（0x101~0x105 原样转发）│                          │
  └────────┼──────────────────────────┼──────────────────────────┘
           │                          │
           │ SPI1                     │ USART6 115200
           ▼                          ▼
     ┌───────────┐            ┌──────────────┐
     │ W5500     │            │ ESP32-S3     │──WiFi/MQTT──► 手机/远程看板
     │ 10/100M   │            │ （代码不在   │
     └─────┬─────┘            │  本仓库）     │
           │ RJ45             └──────────────┘
           ▼
   PC：浏览器 / Modbus Poll / gwlink 上位机 / 补传 sink
```

链路方向：

| 链路 | 方向 | 承载 |
|---|---|---|
| CAN1 | F103 → F407 | 遥测 0x101~0x105、告警 0x080、命令应答 0x301、诊断响应 0x3E0 |
| CAN1 | F407 → F103 | 命令 0x201、ISO-TP 请求 0x2E0、对时 0x0A0 |
| CAN2 | F407 ↔ 备用节点 | 正向 7 条（0x101~0x105 + 0x1B1/0x1B2）+ 反向 3 条（0x201~0x203） |
| SPI1 | F407 ↔ W5500 | W5500 寄存器/收发缓冲 |
| SPI3 | F407 → ST7789 | 显示刷新 |
| USART3 | F407 ↔ ToF | Modbus RTU 主站（9600 8N1） |
| USART6 | F407 ↔ ESP32 | 1 Hz ASCII 业务摘要 + ACK |
| USART1 | F407 → PC | 调试打印（115200 8N1） |

### 数据流（一条遥测的完整路径）

```
F103 传感器 10 Hz
  → 5 个 CAN 帧（0x101..0x105）
  → F407 CAN1 接收中断（只做入队）
  → CanGw_Poll 主循环解码，按点表写入 s_data
  → 五个消费者：
       Modbus 寄存器（24 个）/ HTTP JSON / TCP 命令查询
       / SD 镜像 CSV / ESP32 摘要
```

关键设计：**屏幕、Modbus、网页读同一份 `g_reg`，只有 `App_SyncFromCan()` 一处写入**。
换数据源只改这一个函数，不会出现"屏幕一个数、Modbus 另一个数"。

---

## 3. W5500 的 8 个 socket（全部占满）

| socket | 归属 | 端口 / 协议 | 实现 |
|---:|---|---|---|
| 0 | 命令通道 | TCP **5000**，一行一条命令 | `net_tcp.c` |
| 1 | Modbus TCP 从站 | TCP **502** | `modbus_tcp.c` |
| 2~4 | HTTP 服务器 | TCP **80**（3 个并发连接轮转） | `web_srv.c` |
| 5 | 网关发现 | UDP **5002**（`GW? 1` → `GW!`） | `net_tcp.c` |
| 6 | 预留 | 不开 socket | — |
| 7 | 文件补传（uplink） | TCP **5001** | `net_up.c` |

> 加新网络模块前，先搜 `WEB_SN_` 这类"范围宏"。历史上补传放 socket 3，
> 被 Web 服务器重新 `socket()+listen(80)` 抢走，端口永远不监听且**没有任何报错**。
> 详见 [docs/05-socket分配表.md](docs/05-socket分配表.md)。

---

## 4. 怎么跑

### 4.1 需要什么硬件

| 必需 | 说明 |
|---|---|
| F407ZGT6 开发板 | 本工程在 LXB407ZG-P1 上验证；需要 SWD 调试口 |
| W5500 模块 | SPI1：PA5/PA6/PA7 + PA4(CS) + PB1(RST) |
| ST7789 1.54" 240×240 | SPI3 + PD11/PD12/PD13 |
| CAN 收发器 ×2 | TJA1050（5 V）；CAN1 = PB8/PB9，CAN2 = PB12/PB13 |
| 网线 + PC | 网关默认静态 IP `192.168.1.100/24`，PC 设同网段（如 `192.168.1.10`） |
| 5 V 电源 | 两块板**不要共用**一个电源做单板掉电实验（会一起掉电） |
| ST-Link | 烧录；本工程没有 bootloader |

| 可选 | 说明 |
|---|---|
| F103 记录仪节点 | 没有它也能跑网页/Modbus，只是没有实时数据 |
| SD 卡（FAT32，≤32 GB） | 镜像账本与补传 |
| ToF 激光测距模块 | USART3，Modbus RTU 从站，9600 8N1 |
| ESP32-S3 | USART6 数据面 + USART2 控制面；代码不在本仓库 |

### 4.2 编译（Keil MDK5）

工程文件：`firmware/F407/MDK-ARM/F407ZG.uvprojx`，编译器 **ARM Compiler 5.06 update 7**，
器件包 `Keil.STM32F4xx_DFP 3.1.1`。

仓库**只含自研代码**。编译前按下表把第三方库放回原位（路径与工程里的相对路径一致）：

| 需要补齐 | 版本 / 来源 | 放置位置 |
|---|---|---|
| STM32F4 HAL 驱动 | STM32CubeF4，HAL **1.8.1**（`stm32f4xx_hal.c` 版本宏） | `firmware/F407/Drivers/STM32F4xx_HAL_Driver/` |
| CMSIS | CubeF4 内 `Drivers/CMSIS`（Device + Include） | `firmware/F407/Drivers/CMSIS/` |
| LVGL | **8.3.9**（github.com/lvgl/lvgl，v8.3.9） | `firmware/F407/Drivers/lvgl/` |
| WIZnet ioLibrary | W5500 驱动（`Ethernet/`、`Internet/`） | `firmware/F407/Drivers/wiznet/` |
| FreeRTOS | **10.3.1**，含 `portable/RVDS/ARM_CM4F` | `firmware/F407/FreeRTOS/` |
| FatFs | `FF_DEFINED = 87030`，含 `sd_diskio.c` | `firmware/F407/FatFs/` |

工程还引用 `Core/Src/stm32f4xx_it.c`、`stm32f4xx_hal_msp.c`、`system_stm32f4xx.c`——本仓库已附带。
如果需要重新用 CubeMX 生成，务必保留本仓库的 `main.c` 和 `stm32f4xx_it.c`（CAN1/CAN2 中断在里面），
并按 `main.c` 的 `SystemClock_Config()` 配同样的时钟树。

三个**必须沿用**的配置文件已放在 `firmware/F407/Config/`，不要用库里的默认值覆盖：

- `lv_conf.h` → 放到 `Drivers/lvgl/lv_conf.h`（`LV_MEM_SIZE = 24 KB`，中文字体未开）
- `FreeRTOSConfig.h` → 放到 `FreeRTOS/Inc/FreeRTOSConfig.h`（16 KB 内核堆）
- `ffconf.h` → 放到 `FatFs/ffconf.h`

**缺文件时先看到的是什么**（ARMCC5 的 `#include` 报错会一条条冒出来，按下面顺序补齐）：

| 缺哪部分 | 编译/链接报错关键词 | 第一处来源 |
|---|---|---|
| HAL 驱动 | `cannot open source input file "stm32f4xx_hal.h"` | `Core/Inc/main.h:30` |
| CMSIS（Device + Include） | `cannot open source input file "stm32f4xx.h"` / `"core_cm4.h"` | `Core/Src/system_stm32f4xx.c:48` |
| LVGL | `cannot open source input file "lvgl.h"`；`lv_conf.h` 没放到 `Drivers/lvgl/` 时**不报缺文件**，而是退回 LVGL 默认配置（`LV_MEM_SIZE` 48 KB，本工程要 24 KB），带一条 `#pragma message` 警告 | `Drivers/User/Inc/lv_port.h:17` |
| WIZnet ioLibrary | `cannot open source input file "wizchip_conf.h"` / `"socket.h"` | `Drivers/User/Src/w5500_port.c:27` |
| FreeRTOS | `cannot open source input file "FreeRTOS.h"`；`FreeRTOSConfig.h` 位置不对同样报 | `Core/Src/main.c:42` |
| FatFs | `cannot open source input file "ff.h"`；`ffconf.h` 版本对不上时报 `#error Wrong configuration file (ffconf.h)` | `Drivers/User/Src/sd_log.c:5` |
| 启动文件 / 分散加载 | 链接期 `Undefined symbol Reset_Handler`（缺 `startup_stm32f407xx.s`）或找不到 `F407ZG.sct` | `MDK-ARM/` |

> 表里的版本不是"随便一个都行"：HAL 的 SDIO/CAN 结构体、LVGL 的 API、FreeRTOS 的
> `portable` 目录都影响编译。更细的目录说明见 [firmware/F407/README.md](firmware/F407/README.md)。

编译：

```
UV4.exe -b firmware\F407\MDK-ARM\F407ZG.uvprojx -j0 -o build.log
```

预期 `0 Error(s), 18 Warning(s)`，18 条全部来自 LVGL 8.3.9 第三方源码（本仓库自研代码零警告）。

> **源码编码**：固件 `.c/.h` 保留 Keil 工程的原始编码（多数 GBK，`w5500_port.h` 为 UTF-8）。
> 在 GitHub 网页上中文注释可能显示为乱码，用 Keil 或 VSCode 以 GBK 打开正常。
> 不要批量转码——这是踩过的坑，见 [docs/06-故障案例.md](docs/06-故障案例.md) 案例 6。

### 4.3 上电与连线

**上电顺序**：① 断电接线（CAN 两端 120 Ω、网线、SWD）→ ② 给 F103 记录仪上电（先让现场层有真实帧）→
③ 给 F407 网关上电（两块板**分开供电**，不要共用一个 5 V）→ ④ PC 插网线、设同网段 IP。

1. 断电测 CANH–CANL：两端各 120 Ω 并联后约 **60 Ω**；上电隐性态约 2.5 V。
2. 网线直连 PC 与 W5500；PC 网卡设 `192.168.1.10/24`（网关默认 `192.168.1.100/24`，无 DHCP）。
3. 烧录后复位运行；串口 115200 应打印启动步骤（W5500 版本、四个服务、LVGL）。
4. 屏幕五页：环境 / 网络 / 链路 / 设备 / 记录仪（一级 + 二级导航）；EC11 旋转切页、按下确认。

### 4.4 五分钟验证

```bash
# 1) 命令通道（不需要认证；Windows 没有 nc 就用 PuTTY/telnet，或 python 的 socket）
printf 'PING\r\n' | nc 192.168.1.100 5000        # 期望 PONG
printf 'Q\r\n'    | nc 192.168.1.100 5000        # 期望一行 Q rf=.. tx=.. ...
printf 'DEV\r\n'  | nc 192.168.1.100 5000        # 期望 DEVN 4 2（4 个槽位，2 台在线）
printf 'DISC\r\n' | nc 192.168.1.100 5000        # 期望 DISC sn=5 sr=34 ...

# 2) 网页 + 5 个只读 JSON
curl -s -o page.html -w '%{size_download}\n' http://192.168.1.100/   # 38459
curl -s http://192.168.1.100/api/status                              # 一行 JSON（含 fw/uptime）
#    另外四个：/api/net /api/dev /api/up /api/log

# 3) Modbus TCP（unit 0、fc=03、起始 0、数量 1）
#    请求：00 01 00 00 00 06 00 03 00 00 00 01
#    响应：00 01 00 00 00 05 00 03 02 08 34（数据段 08 34 = 21.00 ℃）
python tools/regress.py 192.168.1.100 --verbose      # 自动跑 MB-01 ~ MB-15

# 4) 发现（PC 侧协议库）
python -c "from gwlink.discovery import discover; print(discover(timeout=0.3, retries=1))"

# 5) 离线回归（不需要板子；退出码 2 表示"没有 FAIL，但有 SKIP"）
python tools/regress.py --offline --verbose          # 105 项：PASS 23 / FAIL 0 / SKIP 82
python -m gwlink.selftest                            # 在 pc/ 目录下；没装 pyserial 时 Boot 一项显示跳过
python gateway_gui.pyw --selftest
```

写入类命令（`CAN` / `CMD` / `TOFP` / 时间设置）必须先 `AUTH CHANGE-ME-TOKEN`，
否则回 `AUTH REQUIRED`。

---

## 5. 验证过什么

只列有原始输出/原始计数的项。条件不同的数字不合并。

| 项 | 实测值 | 条件 / 来源 |
|---|---|---|
| 网页首页 | `GET /` 正文 **38,459 B**；SHA256 与 `page.min.html` 一致；3 个并发 GET 也都是 38,459 B | 2026-11-30 真机 |
| 网页接口 | 5 个 `/api/*` 全部 200 + JSON；页面 6 个标签页 | 同上 |
| Modbus | **24 个保持寄存器 + 8 个线圈**；功能码 01/03/04/05/06/10；读 0 号回 `01 03 02 08 34` | 同上 |
| CAN 负载 | 总帧率约 **80 帧/秒**（CAN1 50 + 第二节点 30）；500 kbps 下负载约 **2.1%** | 2026-11-28~30 |
| 主循环 | 空闲一圈 **2.15 ms**（`gw_main` + `gw_sd` 两任务，`vTaskDelay(2)`） | 2026-11-30 收尾 |
| CAN-OTA | 82,732 B / **324 块 × 256 B** / **19.86 s**（经网关转发，两级 CRC 全过） | 2026-11-30 复测 |
| 网关发现 | raw UDP 往返 **3.1~4.8 ms**；`discover()` 默认参数 **0.26 s**（收到应答后 250 ms 收尾即返回） | 2026-12-01 三次实测 |
| 文件补传 | 4 MB 账本 / 44,738 行逐行 CRC 全过 / 5.68 KB/s / `blk_retry=0` | 2026-11-27 |
| SD 写卡 | 4.9 小时 / 17,663 次落盘 / 67,660 扇区写 / 零错误 | 2026-11-28 |
| W5500 自愈 | 单项恢复 **1.145 s**，四个服务全回来 | 2026-11-30 |

**口径提醒**（细节见 [docs/06-故障案例.md](docs/06-故障案例.md)）：

- "主循环 2.15 ms" 是**空闲**一圈；60 s 窗口最大值 27.1 ms，含整屏重绘的长跑最大值 100.9 ms。三个数不能混着说。
- "OTA 19.86 s" 是 2026-11-30 那一版代码；11-28 的版本是 22.49 s，再早是 30.5 s / 34.4 s。
- "80 帧/秒" 包含第二个 CAN 节点的 30 帧/秒；只有 F103 时是 50 帧/秒。

---

## 6. 没做什么（诚实清单）

| 未做 | 现状 |
|---|---|
| TLS / HTTPS | 全部明文：HTTP、Modbus、TCP 命令、UDP 发现。设计假设是隔离的现场局域网 |
| DHCP | 静态 IP 写死；改 IP 要改 `w5500_port.c` 的 `s_netinfo` 并重编译 |
| 网关自身的远程升级 | CAN-OTA 的目标是 F103 记录仪；F407 只能 ST-Link 烧录（无 bootloader） |
| 72 小时长稳 | 只做过 4.9 小时 SD 浸泡和多次小时级压测，**没有 72 h 连续运行证据** |
| 多从站 Modbus 路由 | 当前只服务 unit 0（网关自身）；unit 1..247 原样回显但**不路由**到 ToF |
| 中文界面 | LVGL 未裁剪中文字体（省 100 KB+ Flash），屏幕全 ASCII；网页是英文 |
| 网页写配置 | 页面只读；旧 `POST /set` 仍在，但页面没有写配置表单 |
| 命令通道多客户端 | TCP 5000 一次只接受一条连接，第二个客户端会被拒绝/超时 |
| MQTT（F407 侧） | F407 不实现 MQTT；页面上的 MQTT 区块是"预留、禁用"，不编造配置值 |
| 安全启动 / 固件签名 | 未做；升级镜像的版本号是明文 |

---

## 7. 仓库结构

```
gc-gateway/
├── README.md
├── docs/                     设计、协议、点表、socket、故障案例
├── firmware/
│   ├── F407/
│   │   ├── Core/             main.c + CubeMX 生成的启动/中断
│   │   ├── Drivers/User/     自研代码（Src + Inc）
│   │   ├── Config/           lv_conf.h / FreeRTOSConfig.h / ffconf.h
│   │   └── MDK-ARM/          Keil 工程 + 分散加载 + 启动文件
│   └── F103-node/            节点在系统里的角色（不上传完整工程）
├── pc/
│   ├── gwlink/               自研协议库（CRC/行协议/ISO-TP/UDS/Boot/发现）
│   ├── gateway_gui.pyw       网关上位机（5 页）
│   ├── recorder_gui.pyw      记录仪上位机（串口 + 经网关双通道）
│   └── selftest.md           三个自检怎么跑
├── tools/
│   ├── regress.py            表驱动回归（离线 + 真机）
│   └── web_page/             网页源模板 + 生成脚本
├── teaching/                 项目教学七篇（00~06）
├── LICENSE
└── .gitignore
```

> `recorder_gui.pyw` 的「SD 分析」页依赖旧版工具目录 `pc/legacy`（本仓库不附带）；
> 该目录不存在时这一页只显示一句提示并跳过，串口和经网关两条通道不受影响。
> 第三方库（HAL/CMSIS/LVGL/WIZnet/FreeRTOS/FatFs）不在树里，编译前按 4.2 节补齐。

---

## 8. 协议与文档索引

| 文档 | 内容 |
|---|---|
| [docs/01-架构与数据流.md](docs/01-架构与数据流.md) | 模块职责、启动顺序、主循环、数据形状、五条出口 |
| [docs/02-协议-命令通道.md](docs/02-协议-命令通道.md) | TCP 5000 行协议：认证、命令、回包、错误行为 |
| [docs/03-协议-Modbus与点表.md](docs/03-协议-Modbus与点表.md) | 24 个寄存器、8 个线圈、CAN 帧→寄存器的点表 |
| [docs/04-协议-网关发现.md](docs/04-协议-网关发现.md) | UDP 5002：`GW? 1` / `GW!`，多网卡广播规则 |
| [docs/05-socket分配表.md](docs/05-socket分配表.md) | 8 个 socket 的归属、撞车症状、排查命令 |
| [docs/06-故障案例.md](docs/06-故障案例.md) | 8 个真实故障：现象→错判→证据→根因→验证 |
| [firmware/F407/README.md](firmware/F407/README.md) | 第三方库补齐、目录说明、构建产物 |
| [firmware/F103-node/README.md](firmware/F103-node/README.md) | 节点角色、CAN 接口、帧格式（代码不在本仓库） |
| [pc/selftest.md](pc/selftest.md) | `gwlink.selftest` / 两个 GUI 自检怎么跑、判据是什么 |
| [teaching/00-索引.md](teaching/00-索引.md) | 七篇教学文档的入口 |

---

## 9. 安全说明（上线前必改）

1. **命令通道口令是演示值**。仓库里所有位置统一为 `CHANGE-ME-TOKEN`：
   固件 `Drivers/User/Inc/net_tcp.h` 的 `NET_TCP_TOKEN`、PC 侧 `pc/gwlink/tcpchan.py` 的 `TOKEN`、
   回归脚本 `tools/regress.py` 的 `AUTH`。三处必须同时改，否则 `AUTH` 必失败。
2. **默认 IP/MAC 是演示值**：`192.168.1.100/24`、`02:00:00:00:00:01`。现场要按实际网段改。
3. **WiFi 热点**：演示默认 SSID `GW-F407`、密码 `********`（本仓库不含 ESP32 代码，密码请自行设置）。
4. 全部协议**无加密、无签名**；发现应答可被伪造，只能当"找地址"用，不能当身份认证。
5. `AUTH` 失败没有速率限制/锁定；口令是明文比较。这是演示级防护，不是生产级鉴权。

---

## 10. License

MIT，见 [LICENSE](LICENSE)。第三方库（HAL/LVGL/WIZnet/FreeRTOS/FatFs）各自的许可证随其源码，
本仓库不包含它们的源码，只包含本项目对它们的使用与配置。

---

## 11. 如何发布（git 命令）

> 本节只是**操作说明**：当前目录没有 `.git`，也没有远程仓库。下面命令按顺序执行即可。

### 11.1 发布前必须改的三处

1. **LICENSE 的年份和作者**：已填成 `Copyright (c) 2026 acnkx`，与项目1（工业记录仪）保持一致。
   如果你要把仓库挂到别的账号名下，改这一行即可。
2. **口令**：`firmware/F407/Drivers/User/Inc/net_tcp.h` 的 `NET_TCP_TOKEN`、
   `pc/gwlink/tcpchan.py` 的 `TOKEN`、`tools/regress.py` 的 `AUTH` —— 三处必须改成同一个值。
   **公开仓库建议保留 `CHANGE-ME-TOKEN`**，让使用者自己改；不要把现场口令提交上去。
3. **IP / MAC / 型号**：如果不想公开现场默认值，`w5500_port.c` 的 `s_netinfo`、
   `net_tcp.h` 的 `GW_MODEL_ID` / `GW_FW_VERSION` 保持示例值（`192.168.1.100` 等）即可。

### 11.2 首次发布

如果这台机器还没配过 git 身份，先执行一次（把两处占位换成你自己的）：

```bash
git config --global user.name  "<你的名字>"
git config --global user.email "<你的邮箱>"
```

然后：

```bash
cd gc-gateway          # 如果已经在仓库根目录，跳过这一行
git init
git add .
git status --short     # 先看一遍：不应出现 Objects/、*.o、*.hex、*.map、*.log、__pycache__
git commit -m "gc-gateway: STM32F407 CAN gateway + PC tools + docs"
git branch -M main
git remote add origin https://github.com/<你的账号>/gc-gateway.git
git push -u origin main
```

### 11.3 发布前检查清单

- [ ] `git status --short` 里没有构建产物：`.gitignore` 已覆盖 `**/MDK-ARM/F407ZG/`、`*.o`、`*.axf`、`*.hex`、`*.map`、`__pycache__/`
- [ ] `LICENSE` 的年份/作者已改成你自己的
- [ ] 口令、IP、MAC 是示例值（或你确认可以公开的现场值）
- [ ] 不含内部协作笔记、构建日志、备份文件（`*.bak*`）
- [ ] 第 5 节的数字与 `docs/` 里的原始记录一致
- [ ] 推之前跑一遍 `python tools/regress.py --offline --verbose`（退出码 2 = 没有 FAIL，但有 SKIP）

### 11.4 后续更新

```bash
git add -A
git commit -m "docs: 补一句说明"     # 或 fix: / feat: ...
git push
```
