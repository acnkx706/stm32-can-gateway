# F407 固件（自研部分）

> 这是 STM32F407ZGT6 网关的**自研代码**，不是完整可编译快照。
> 第三方库（HAL / CMSIS / LVGL / WIZnet / FreeRTOS / FatFs）按各自许可证分发，
> 没有放进本仓库；按下面的表补齐后即可编译。

---

## 1. 目录

```
F407/
├── Core/
│   ├── Inc/         main.h、stm32f4xx_hal_conf.h、stm32f4xx_it.h
│   └── Src/         main.c（主循环 + 全部 LVGL 界面）
│                    stm32f4xx_it.c / stm32f4xx_hal_msp.c / system_stm32f4xx.c
├── Drivers/User/
│   ├── Inc/         23 个自研头文件（can_gw / net_tcp / web_srv / modbus_tcp ...）
│   └── Src/         20 个自研源文件
├── Config/          必须沿用的三个工程配置（lv_conf.h / FreeRTOSConfig.h / ffconf.h）
└── MDK-ARM/         F407ZG.uvprojx、F407ZG.sct、startup_stm32f407xx.s
```

**不含**：`Objects/`、`Listings/`、`*.o/*.crf/*.axf/*.hex/*.map`、`*.bak*`、
`*.uvguix.*`、`*.uvoptx`、构建日志、`Drivers/{CMSIS,STM32F4xx_HAL_Driver,lvgl,wiznet}`、
`FreeRTOS/`、`FatFs/`、离线仿真的临时产物。

---

## 2. 第三方依赖（必须补齐）

| 依赖 | 版本 / 来源 | 放到 |
|---|---|---|
| STM32F4 HAL | STM32CubeF4，**HAL 1.8.1** | `Drivers/STM32F4xx_HAL_Driver/` |
| CMSIS | CubeF4 的 `Drivers/CMSIS`（Device + Include） | `Drivers/CMSIS/` |
| LVGL | **8.3.9**（github.com/lvgl/lvgl tag v8.3.9） | `Drivers/lvgl/` |
| WIZnet ioLibrary | W5500 驱动：`Ethernet/`、`Internet/` | `Drivers/wiznet/` |
| FreeRTOS | **10.3.1**，含 `Source/portable/RVDS/ARM_CM4F` | `FreeRTOS/` |
| FatFs | `FF_DEFINED = 87030`，含 `sd_diskio.c` | `FatFs/` |

> 版本不是"随便一个都行"：HAL 的 SDIO/CAN 结构体、LVGL 的 API、FreeRTOS 的
> `portable` 目录都影响编译。上表是工程实际使用的版本。

### 2.1 三个配置不能覆盖

`Config/` 里三个文件是**工程调过的**，直接拷到对应位置，不要用库里的默认值覆盖：

| 文件 | 目标位置 | 关键值 |
|---|---|---|
| `lv_conf.h` | `Drivers/lvgl/lv_conf.h` | `LV_MEM_SIZE = 24 KB`，中文字体关闭 |
| `FreeRTOSConfig.h` | `FreeRTOS/Inc/FreeRTOSConfig.h` | 内核堆 16 KB，tick 1 kHz |
| `ffconf.h` | `FatFs/ffconf.h` | `FF_MAX_SS = 512`、`FF_VOLUMES = 1` |

`lv_conf.h` **必须是纯 ASCII**：曾经因为写入中文注释导致 `LV_MEM_SIZE` 定义被吞，
ZI 从 17.5 KB 涨到 96 KB。

### 2.2 `Core/` 与 CubeMX

`Core/Src/main.c`、`stm32f4xx_it.c`、`stm32f4xx_hal_msp.c`、`system_stm32f4xx.c`
都是工程里的实际文件（含 CAN1/CAN2 中断、时钟树、引脚复用），已附带。
`Core/Inc/stm32f4xx_hal_conf.h` 里开了 `HAL_CAN_MODULE_ENABLED`、`HAL_SD_MODULE_ENABLED` 等，
**不要用 CubeMX 默认值覆盖**。

---

## 3. 编译

工具链：

| 项 | 值 |
|---|---|
| IDE | Keil MDK5 |
| 编译器 | **ARM Compiler 5.06 update 7**（`pCCUsed = 5060960::V5.06 update 7`） |
| 器件包 | `Keil.STM32F4xx_DFP 3.1.1`（`Device = STM32F407ZGTx`） |

```bat
UV4.exe -b MDK-ARM\F407ZG.uvprojx -j0 -o build.log
```

预期：

```
0 Error(s), 18 Warning(s)
```

18 条警告全部来自 LVGL 8.3.9 的第三方源码；本仓库自研代码零警告。

### 3.1 分散加载（CCM）

`MDK-ARM/F407ZG.sct` 把 FreeRTOS 的堆（`ucHeap`，16 KB）放进 **CCM（0x10000000）**，
SRAM1+SRAM2 的 128 KB 留给缓冲区。

**红线**：CCM 只有 CPU 能访问，DMA 写 CCM 会**静默失败**（目标缓冲保持旧内容，
表现为"偶发数据损坏"而不是报错）。这两个缓冲绝不能进 CCM：

- `s_dma_buf`（`link_esp.c`，USART6 RX DMA，4096 B）
- `s_sd_stage`（`sd_diskio.c`，SD 读写 DMA 暂存，4096 B）

散射文件用 `*heap_4.o (+ZI)` 只匹配 `heap_4.o`，避免误伤。

### 3.2 资源占用

2026-11-30 17:31 的构建快照：

| 项 | 值 |
|---|---|
| Code | 233,960 B |
| RO-data | 104,116 B |
| Flash 合计 | **338,076 B ≈ 330 KiB / 1 MiB** |
| ZI（SRAM） | **96,760 B / 131,072 B（73.8%）** |
| LVGL 绘制缓冲 | 240 × 40 × 2 B = 19.2 KB（条带式，不是全屏） |

> 之后又加过少量代码（网页/CCM 改动），上表是快照值，不是"永久不变"。

---

## 4. 烧录

- ST-Link SWD；本工程**没有 bootloader**，F407 只能整片烧录。
- 烧完必须复位运行：`UV4 -f` 不会自动复位 CPU。
- CAN-OTA 的目标是 **F103 记录仪**，不是 F407 自己。

---

## 5. 编码约定

固件源码保留 Keil 工程的原始编码：

| 文件 | 编码 |
|---|---|
| `Drivers/User/`、`Core/` 下多数 `.c/.h` | **GBK** |
| `Drivers/User/Inc/w5500_port.h` | **UTF-8** |

在 GitHub 网页上中文注释可能显示为乱码，用 Keil 或 VSCode 以 GBK 打开正常。
**不要批量转码**——2026-11 有过一次编码往返把 2914 个 token 的注释全毁的事故，
详见 [../../docs/06-故障案例.md](../../docs/06-故障案例.md) 案例 4。

改代码时建议：

1. 先确认文件编码（BOM → ASCII → 严格 UTF-8 → GBK）；
2. 写回保持原编码与原换行；
3. 改完做"读出来再原样写回"的 SHA256 比对。

---

## 6. 上线前必改

| 项 | 位置 | 改什么 |
|---|---|---|
| 命令通道口令 | `Drivers/User/Inc/net_tcp.h` 的 `NET_TCP_TOKEN` | `CHANGE-ME-TOKEN` → 现场唯一口令 |
| 网页/POST 口令 | 同上（`NET_TCP_TOKEN` 共用） | 同上 |
| 静态 IP / MAC | `Drivers/User/Src/w5500_port.c` 的 `s_netinfo` | `192.168.1.100` / `02:00:00:00:00:01` → 现场值 |
| 发现型号/版本 | `net_tcp.h` 的 `GW_MODEL_ID` / `GW_FW_VERSION` | 按产品命名 |

改口令时**三处必须同时改**：固件 `net_tcp.h`、PC 侧 `pc/gwlink/tcpchan.py` 的 `TOKEN`、
`tools/regress.py` 的 `AUTH`。三处不一致的现象是 `AUTH FAIL` / `AUTH REQUIRED`。

---

## 7. 想继续看什么

| 想看 | 去哪 |
|---|---|
| 模块职责、主循环、数据形状 | [../../docs/01-架构与数据流.md](../../docs/01-架构与数据流.md) |
| TCP 5000 命令 | [../../docs/02-协议-命令通道.md](../../docs/02-协议-命令通道.md) |
| 24 个 Modbus 寄存器与点表 | [../../docs/03-协议-Modbus与点表.md](../../docs/03-协议-Modbus与点表.md) |
| 8 个 socket 的分配 | [../../docs/05-socket分配表.md](../../docs/05-socket分配表.md) |
| 真实故障与定位过程 | [../../docs/06-故障案例.md](../../docs/06-故障案例.md) |
