# 网关自带 Web 界面（单文件、只读、6 个标签页）

> F407 网关 80 端口页面的**源模板 + 生成脚本**。页面不引用任何外部 CDN、字体或图片，
> 完全由网关自己发出；正文不占 RAM，以 `static const` 落在 Flash（`.rodata`）。

---

## 1. 文件

| 文件 | 作用 |
|---|---|
| `page.html` | 可读的页面源模板（HTML + CSS + JS 全内联） |
| `page.min.html` | 生成脚本顺带写出的压缩版，用来和真机响应逐字节比对 |
| `gen_page.py` | 去空白、拆成 2 KB 块，生成 `web_page.h` |

生成物 `firmware/F407/Drivers/User/Inc/web_page.h` **不要手改**。
它是头文件而不是 `.c`，由 `web_srv.c` 包含一次；这样 Keil 工程不需要新增源文件条目。

---

## 2. 重新生成

```bash
python tools/web_page/gen_page.py \
    tools/web_page/page.html \
    firmware/F407/Drivers/User/Src/web_page.c \
    firmware/F407/Drivers/User/Inc/web_page.h
```

> 第二个参数是历史遗留的 `.c` 输出路径：脚本只会在它存在时删掉它，
> 防止旧版本把页面编成两个目标文件；现在页面只生成头文件。

生成后会打印：

```
page 38459 bytes, 20 chunk(s), header-only (no extra .c in project)
```

**页面必须小于 40 KB**，原因：

- W5500 每个 socket 只有 2 KB 发送缓冲；`Web_SendPage` / `Web_StreamPoll`
  按 `getSn_TX_FSR` 每次最多写 1 KB 正文，发完才关连接。
- 页面长度同时写进 `WEB_PAGE_LEN`，`Content-Length` 用它；两者不一致就是截断。
- 页面正文零 RAM 拷贝：`s_p00` 等常量直接指向 `.rodata`。

---

## 3. 页面结构

六个竖向标签页：

| 标签 | 内容 |
|---|---|
| **Status** | 型号/固件/构建时间/IP/MAC/运行时长/复位原因/栈水位；两条 Canvas 曲线（ToF 距离、CAN1 帧率，各 120 点） |
| **Network** | IP/掩码/网关/MAC、W5500 版本/链路、8 个 socket、CAN1/CAN2、Modbus、ToF、ESP32 |
| **Bus & Protocol** | CAN 计数、ISO-TP、Modbus 请求/异常、ToF 22 个字段 |
| **Devices** | 4 个槽位的完整设备表（10 列，最后更新 >1500 ms 变红） |
| **Uplink** | socket 7 补传计数、ESP32 业务 ACK、MQTT"预留/禁用"说明 |
| **Diagnostics** | 32 条事件（可按断链/超时/恢复/状态变化过滤）+ 错误计数器 Δ/s |

右上角 DATA 状态：`CONNECTED` / `STALE`（>3 s 无成功请求）/ `OFFLINE`（>8 s）。
曲线在 ToF 年龄 >3 s 时推空点，折线断开，不会拿旧值连直线。

所有接口**只读**；页面没有任何写配置表单。MQTT 区块明确标"本固件未配置"，
不编造 broker 地址。

---

## 4. 数据接口

| 路径 | 内容 |
|---|---|
| `GET /` | 单文件 HTML，**38,459 B**，分 20 块发送 |
| `GET /api/status` | 型号、固件/构建日期、IP/MAC、运行时长、复位原因/次数、栈水位、ToF 最新值、Q 计数器 |
| `GET /api/net` | IP/掩码/网关/MAC、W5500 版本/链路、8 个 socket、CAN1/CAN2、Modbus、ToF、ESP32 |
| `GET /api/dev` | 4 个槽位的完整设备表 |
| `GET /api/up` | socket 7 补传计数、ESP32 业务 ACK、MQTT 预留信息 |
| `GET /api/log` | TRACE 最近 32 条 + TCP/ToF/CAN/ESP32 错误计数器 |

旧接口 `/data`（JSON）和 `/set`（POST）仍在，保持原语义，页面不再使用它们。

---

## 5. 已验证数字

- 编译：`0 Error(s), 18 Warning(s)`（18 条全是 LVGL 基线）。
- 真机 `GET /`：`RawContentLength = 38459`，下载体 SHA256 与 `page.min.html` 一致。
- 5 个 `/api/*` 全部 200 + JSON。
- 3 个并发 `GET /` 都返回 38,459 B。
- `.map`：`s_p00 ... Data 2001 web_srv.o(.constdata)`，属于 `ER_IROM1`。
- RAM：页面正文零拷贝，`web_page.h` 只增加 `.rodata`。

---

## 6. 改页面的规矩

1. 只改 `page.html`，**不要手改 `web_page.h`**；改完重新生成，并同步提交两个文件。
2. 页面是英文的：没裁中文字体（省 100 KB+ Flash）。
3. 不引入外部资源（CDN/字体/图片）：网关在隔离局域网里，外部链接会拖慢首屏甚至打不开。
4. 改完用浏览器对比 `page.min.html` 和真机响应，字节数必须一致。
5. MQTT 区块保持"预留、禁用"，除非 F407 侧真的实现了 MQTT。
