#ifndef __NET_TCP_H
#define __NET_TCP_H

/*==============================================================================
 *  网关命令通道（W5500 socket 0，端口 5000）
 *
 *  ★ 做什么
 *    给电脑开一条"能直接往 CAN 总线上打帧"的命令通道，文本协议，一行一条命令。
 *    原来这里是个回显服务器，只用来验证 socket 层通不通；现在它承担转发职责，
 *    PING 命令保留了原来那个冒烟测试的作用。
 *
 *  ★ 为什么需要它
 *    电脑上没有任何 CAN 硬件（只有 CH340 和 ST-Link），想把 ISO-TP 报文送进
 *    F103 只有一条路：电脑走 TCP 到这里，这里再发 CAN 帧。没有这条通道，
 *    F103 那边写的 ISO-TP 只能靠自环验证，证明不了它符合协议。
 *
 *  ★ 影响什么
 *    占用 socket 0 和 2 KB 收发缓冲，主循环每 2 ms 轮询一次。
 *    这条通道会往总线上发帧，正式产品里要么关掉，要么加访问控制。
 *
 *  ★ 怎么验证
 *    电脑 telnet 192.168.1.100 5000，敲 PING 应回 PONG，敲 Q 应回一行计数。
 *    逐条命令与判据见 77 号文档 §7。
 *============================================================================*/

#include <stdint.h>

/* ★ 命令通道端口。原来叫回显端口，改成命令通道后端口号不变，
 *   免得所有已经写好的测试脚本和笔记都要跟着改 */
#define NET_TCP_CMD_PORT   5000u

/* ★ 网关口令（2026-11-24 从 net_tcp.c 挪过来）
 * · 命令通道的 AUTH 和网页的 POST /set 共用同一把
 * · 放头文件是为了让 web_srv.c 也能看到 —— 两处各写一份一定会走差，
 *   到时候改了一边忘了另一边，现象是"命令通道能过、网页改不了"
 */
#define NET_TCP_TOKEN   "CHANGE-ME-TOKEN"

/* ★ 网关身份字符串（2026-11-30 加，网页和发现应答共用）
 *
 * 做什么
 *   固件版本和发现协议用的型号集中在这里；网页 /api/status 的 fw 也读这里。
 *
 * 为什么发现协议不能用 GW_MODEL_NAME
 *   web_srv.c 里那个长名字含空格，发现应答按空格切 6 段，带空格会让上位机
 *   解析失败；这里用协议文档第 3 节示例里的无空格写法 F407-GW。
 *
 * 影响什么
 *   只定义字符串宏，不占 RAM；改版本只改这一行。
 *
 * 怎么验证
 *   /api/status 的 fw 与改动前一致；UDP 5002 应答的 model 无空格。
 */
#define GW_FW_VERSION   "1.0.0"
#define GW_MODEL_ID     "F407-GW"

/* ★ 打开 socket 0 监听
 *   返回 0 = 成功，非 0 = 失败 */
int8_t Net_TcpInit(void);

/* ★ 状态机轮询：必须由主循环定期调用
 *   内部处理 连接 / 收命令 / 发 CAN 帧 / 回包 / 断开重连 */
void Net_TcpPoll(void);

/* ★ 只重开 socket 0（2026-11-30 加，自愈用）
 *   不做 Net_TcpInit 开头的等链路，恢复动作里不能阻塞 5 s */
int8_t Net_TcpReopen(void);

/* ★ UDP 5002 发现应答（2026-11-30 加）
 * 做什么：socket 5 开 UDP 5002，只认 "GW? 1"，单播回一行 GW!。
 * 为什么：上位机不填 IP 也能找到网关；协议见 docs/04-协议-网关发现.md。
 * 影响什么：占 socket 5，静态 RAM 约 180 B；不周期发包。
 * 怎么验证：PC 侧 discover() 返回 1 台；发 GW? 2 无应答。
 */
int8_t Net_DiscoveryInit(void);
int8_t Net_DiscoveryReopen(void);
void Net_DiscoveryPoll(void);

/* ★ 往黑匣子写一条事件（2026-11-30 加）
 *   ev：1=状态变化 2=DISCON 3=TIMEOUT 5=自愈恢复 */
void Net_TraceMark(uint8_t ev);

/* ★ 统计量，供屏幕或串口显示 */
extern volatile uint32_t g_tcp_conn_cnt;      /* 累计连接次数 */
extern volatile uint32_t g_tcp_rx_bytes;      /* 累计收到字节 */
extern volatile uint32_t g_tcp_tx_bytes;      /* 累计发出字节 */
extern volatile uint8_t  g_tcp_connected;     /* 1 = 当前有客户端连接 */

/* ★ 转发通道自己的计数：脚本用 Q 命令读，判断是不是自己发太快丢了帧
 *   · can_ok   成功装进发送邮箱的帧数
 *   · can_drop 邮箱满导致丢掉的帧数（说明电脑发太快了）
 *   · bad_cmd  解析失败或超长的行数 */
extern volatile uint32_t g_fwd_cmd_cnt;
extern volatile uint32_t g_fwd_can_ok;
extern volatile uint32_t g_fwd_can_drop;
extern volatile uint32_t g_fwd_bad_cmd;

/* ★ 2026-11-30 加：命令通道黑匣子对 Web 只读开放
 *
 * 做什么
 *   把 net_tcp.c 里 32 条 TRACE 环形记录和 TCPD 诊断计数按"最新在前"
 *   的顺序暴露给 web_srv.c，供 /api/log 组装 JSON。
 *
 * 为什么不再记一份日志
 *   TRACE 已经在记断链、TIMEOUT 和 W5500 自愈事件；再记一份会多占 RAM，
 *   而且两份日志对不上时无法判断哪份才是现场。
 *
 * 影响什么
 *   只读，不改变任何状态；条目深度由 net_tcp.c 的 TRACE_DEPTH 决定。
 *
 * 怎么验证
 *   连一次 5000 再断开，Net_TraceAt(0) 应是最近一次状态变化；
 *   超过 32 条后 Net_TraceOverflow() 开始增长。
 */
typedef struct
{
    uint32_t tick;     /* HAL_GetTick() */
    uint16_t txfsr;    /* 发送缓冲剩余字节 */
    uint16_t rxrsr;    /* 接收缓冲待读字节 */
    uint16_t txwr;     /* 发送写指针 */
    uint16_t txrd;     /* 发送读指针 */
    uint8_t  sr;       /* Sn_SR */
    uint8_t  ir;       /* Sn_IR */
    uint8_t  ev;       /* 事件码：1 状态变化 2 DISCON 3 TIMEOUT 4 手动 5 自愈 */
} NetTraceEntry_t;

/* 累计写入条数（不等于可用条数） */
uint32_t Net_TraceWritten(void);

/* 环形缓冲满后被覆盖的条数 */
uint32_t Net_TraceOverflow(void);

/* 取第 newest 条记录，0 = 最新；超出可用范围返回 NULL */
const NetTraceEntry_t *Net_TraceAt(uint8_t newest);

/* ★ 2026-11-30 加：TCPD 诊断计数的只读快照
 *
 * 做什么
 *   把 net_tcp.c 里的静态 send / close 计数拷出来给 /api/log。
 *
 * 为什么
 *   /api/log 要回答"回包没发出去还是被对端断掉"，这两个数缺一不可。
 *
 * 影响什么
 *   只读，24 字节结构由调用方提供；不改任何计数。
 *
 * 怎么验证
 *   正常空闲时 send_fail 不涨；客户端主动断开时 close_wait 涨一。
 */
typedef struct
{
    uint32_t send_fail;    /* send() 返回 <= 0 的次数 */
    uint32_t send_part;    /* send() 只写出一部分的次数 */
    uint32_t close_wait;   /* 因 CLOSE_WAIT 主动 close 的次数 */
    uint32_t reopen_ok;    /* socket + listen 重开成功次数 */
    uint32_t timeout_irq;  /* Sn_IR TIMEOUT 上升沿次数 */
    uint32_t ir_bits;      /* Sn_IR 累计位图 */
} NetTcpDiag_t;

void Net_TcpDiag(NetTcpDiag_t *out);

void Net_TcpSelfTest(void);

#endif /* __NET_TCP_H */
