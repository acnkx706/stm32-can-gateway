/**
  ******************************************************************************
  * @file    net_tcp.c
  * @brief   网关命令通道：TCP 5000 收文本命令，往 CAN 总线发帧
  ******************************************************************************
  * ★ 做什么
  *   给电脑开一条可以直接往 CAN 总线打帧的通道。原来这里是个回显服务器，
  *   现在改成一行一条命令的文本协议，PING 保留下来当 socket 层的冒烟测试。
  *
  * ★ 为什么改
  *   电脑上没有 CAN 硬件，要把 ISO-TP 报文送进 F103 只能走这条路。
  *   不改的话 F103 那边的传输层只能自环验证，证明不了它符合协议。
  *
  * ★ 影响什么
  *   占 socket 0 和 2 KB 缓冲；会往总线上发帧，正式产品要么关掉要么加鉴权。
  *   回显功能没有了，原来那条"发什么回什么"的验证改由 PING 顶替。
  *
  * ★ 怎么验证
  *   telnet 192.168.1.100 5000，PING 回 PONG，Q 回一行计数，
  *   CAN 201 0102 之后 F103 侧应看到对应的帧。命令表见 77 号文档 §7。
  ******************************************************************************
  */

#include "net_tcp.h"
#include "w5500_port.h"
#include "usart.h"
#include "main.h"
#include "can_gw.h"
#include "gw_dev.h"     /* 2026-11-28 加：DEV 命令要读设备表 */
#include "sd_log.h"     /* 2026-11-28 加：SDS 命令要读落盘耗时 */
#include "can_gw_prof.h"    /* 2026-11-28 加：QT 命令读耗时探针 */
#include "link_esp.h"   /* 2026-11-29 加：LNK 命令要读链路统计与错误名 */
#include "tof.h"        /* 2026-11-30 加：TOF 命令要读 ToF 探测结果 */
#include <stdlib.h>     /* 2026-11-29 加：LNK 的帧数与波特率用 strtoul 解析 */

/* 2026-11-30 加：数据面接收中断的两个诊断计数，定义在 link_esp.c。
 * 不进头文件：它们只在 LNK 回包里出现，不是驱动对外接口的一部分。
 * ore 是 USART6 硬件溢出次数，drop 是接收环满丢掉的字节数；正常都应为 0。 */
extern uint32_t Link_DiagOre(void);
extern uint32_t Link_DiagDrop(void);
extern uint32_t Link_DiagIdle(void);   /* 2026-11-30 加：IDLE 中断次数，变体验证用 */
extern uint32_t Link_DiagIrq(void);    /* 2026-11-30 加：USART6 中断进入次数，正对照用 */

/* 2026-11-28 加：RTOS 命令要读任务栈水位，rawq 溢出数定义在 can_gw.c */
#include "FreeRTOS.h"
#include "task.h"
extern volatile uint32_t g_gw_rawq_ovf;

/* 2026-11-29 加：RTOS 命令要读编码器噪声闸门的两个观测量，
 * 定义在 Drivers\User\Src\lv_port.c。理由同上：只在诊断期用，
 * 不进头文件，免得把内部实现细节变成对外接口。 */
extern volatile uint32_t g_enc_noise;
extern volatile uint32_t g_enc_peak;

/* 2026-11-28 加：SDS 命令要读 SD 写路径的分项耗时，定义在 FatFs\sd_diskio.c。
 *  为什么不放进头文件：这些计数只在迁移期观测用，加进 sd_diskio.h 会把
 *  一个内部实现的细节变成对外接口。
 */
extern volatile uint32_t g_sd_dma_calls;
extern volatile uint32_t g_sd_dma_wait_us;
extern volatile uint32_t g_sd_dma_wait_sum_us;
extern volatile uint32_t g_sd_dma_gap_us;
extern volatile uint32_t g_sd_dma_gap_sum_us;
extern volatile uint32_t g_sd_card_wait_us;
extern volatile uint32_t g_sd_card_wait_sum_us;
extern volatile uint32_t g_sd_dma_timeout;

/* 2026-11-30 加：f_lseek 耗时统计，定义在 Drivers\User\Src\sd_log.c。
 * 只给 SDS 回包用，同样不进头文件：这是"要不要上 FASTSEEK 映射表"的判据。 */
extern volatile uint32_t g_sd_seek_sum_us;
extern volatile uint32_t g_sd_seek_max_us;
extern volatile uint32_t g_sd_seek_cnt;
extern volatile uint32_t g_sd_dma_err;

/* 2026-11-28 加：RTOS 命令顺便读 SD 任务与抢锁统计，定义在 main.c。
 * 为什么放这条命令里：R1 期间要看 gw_sd 到底跑没跑、主循环被挡了几次。 */
extern volatile uint32_t g_sd_loops;
extern volatile uint32_t g_sd_poll_us_max;
extern volatile uint32_t g_fs_busy;

/* 2026-11-28 加：主循环里两段没打点的代码（LVGL 刷屏、补传读卡）。
 * 单位是 DWT 周期（168 MHz），不是微秒 —— 这一行里混着多种单位，
 * 所以特意用 uic / upc 这种带 c 后缀的名字，免得被当成微秒。 */
extern volatile uint32_t g_ui_max_cyc;
extern volatile uint32_t g_up_max_cyc;

#include <stdarg.h>

#include <stdio.h>

#include "wizchip_conf.h"
#include "socket.h"

/* ★ socket 0：W5500 一共 8 个 socket，0 号原来做回显，现在做命令通道 */
#define TCP_SN          0u
#define TCP_BUF_SZ      1024u

/* ★ 保活时间：Sn_KPALVTR 单位是 5 秒，写 4 = 20 秒
 *   · 拔网线、电脑休眠这类异常断开，20 秒内会自己回收 socket
 *   · 不设的话对端不见了这边也不知道，socket 会一直占着 */
#define TCP_KEEPALIVE   4u

/* ★ 一行命令最长多少字符，以及一次回包最长多少字符
 *   · 最长的命令是 CAN 加 3 位 ID 加 8 字节数据的十六进制，约 28 个字符
 *   · 回包最长的是 Q：2026-11-23 加四个流控计数后按最长取值约 98 个字符
 *   · 2026-11-28：QT 读数要约 340 字符，从 160 加到 400（多占 240 字节 RAM） */
#define FWD_LINE_MAX    96u
#define FWD_TX_MAX      400u

/* ★ 命令通道口令（2026-11-24 加）
 * · 做什么：往总线发帧（CAN 命令）之前必须先发一行 AUTH，读操作不设门槛
 * · 为什么：5000 端口原来完全裸奔，同一网段任何人 telnet 进来就能往 CAN 发任意帧
 * · 影响什么：PC 侧每个新连接都要先认证，否则 CAN 命令回 AUTH REQUIRED
 * · 怎么验证：不认证发 CAN 被拒，认证之后正常发出
 * · 局限：口令写死在固件里，属于演示级防护；量产应换成每台设备唯一的密钥
 * · 2026-11-24：定义已挪到 net_tcp.h，因为 web_srv.c 的 POST 也要用同一把
 */

volatile uint32_t g_tcp_conn_cnt  = 0u;
volatile uint32_t g_tcp_rx_bytes  = 0u;
volatile uint32_t g_tcp_tx_bytes  = 0u;
volatile uint8_t  g_tcp_connected = 0u;

volatile uint32_t g_fwd_cmd_cnt  = 0u;
volatile uint32_t g_fwd_can_ok   = 0u;
volatile uint32_t g_fwd_can_drop = 0u;
volatile uint32_t g_fwd_bad_cmd   = 0u;
volatile uint32_t g_fwd_auth_fail = 0u;

/* 1 = 本次连接已通过 AUTH。新连接必须重新认证，所以建链时清零 */
static uint8_t s_authed = 0u;

/* ★ WDRST 排队（2026-11-30 加）
 * · >0 表示已经回过 "WDRST start"，等 start 的回包发出去再执行恢复
 * · 恢复会把承载回包的 socket 0 一起复位，所以不能在命令里同步做 */
static uint8_t s_wdrst_wait = 0u;

/* ★ TCPD 诊断计数（2026-11-30 加）
 *
 * 做什么：把命令通道状态机、send 结果、Sn_IR 位都记成只增不减的 uint32_t，
 *   用只读命令 TCPD 一次读出来，用来区分"send 失败丢回包"和"假读 CLOSE_WAIT 关 socket"。
 *
 * 为什么：10054 是偶发的，现场没串口、也不能靠上位机反复连进来问；
 *   只能让固件自己记账，崩过之后连一次就把账读走。
 *
 * 影响什么：多占 16 个静态变量约 66 字节 RAM；不改变任何状态机行为。
 *
 * 怎么验证：正常空闲时 sfl 恒 0；客户端主动断开时 ocl 涨一次；TCPD 回包约 190 字符。
 */
static uint32_t s_tcpd_es;       /* 读到 SOCK_ESTABLISHED 的次数 */
static uint32_t s_tcpd_cw;       /* 读到 SOCK_CLOSE_WAIT 的次数 */
static uint32_t s_tcpd_cl;       /* 读到 SOCK_CLOSED 的次数 */
static uint32_t s_tcpd_in;       /* 读到 SOCK_INIT 的次数 */
static uint32_t s_tcpd_ot;       /* 读到其它状态的次数（default 分支，不含 LISTEN） */
static uint32_t s_tcpd_ls;       /* 读到 SOCK_LISTEN 的次数（空闲时约等于轮询次数） */
static uint8_t  s_tcpd_last_other; /* default 分支最后一次读到的 sr 值 */
static uint32_t s_tcpd_ocl;      /* 因 CLOSE_WAIT 调 close() 的次数 */
static uint32_t s_tcpd_rop;      /* socket+listen 重开成功的次数 */
static uint32_t s_tcpd_sok;      /* send() 返回 > 0 的次数 */
static uint32_t s_tcpd_sfl;      /* send() 返回 <= 0 的次数 */
static uint32_t s_tcpd_spart;    /* send() 只写出一部分的次数（0 < ret < olen） */
static uint32_t s_tcpd_ird;      /* Sn_IR 累计位图：CON/DISCON/RECV/SENDOK/TIMEOUT */
static uint16_t s_tcpd_rsm;      /* getSn_RX_RSR 读到的最大值 */
static uint32_t s_tcpd_rsn;      /* Sn_IR 里 TIMEOUT 位 0->1 的次数 */
static uint8_t  s_tcpd_ir_prev;  /* 上一次 Sn_IR 采样，用于 TIMEOUT 上升沿 */

/* ★ TRACE 黑匣子（2026-11-30 加）
 *
 * 做什么：状态变化、或 Sn_IR 出现 DISCON/TIMEOUT 上升沿时，把当时的
 *   HAL_GetTick / Sn_SR / Sn_IR / Sn_TX_FSR / Sn_RX_RSR 记进 32 条环形缓冲；
 *   只读命令 TRACE 分页读出来（page 0 是最新 6 条，共 6 页）。
 *
 * 为什么：10054 偶发且会自己停，加压撞它等于赌运气；留现场比赌复现值钱。
 *
 * 影响什么：多占 32 x 16 = 512 字节 RAM；只在事件写，空闲时不写。
 *
 * 怎么验证：正常连一次再断一次，TRACE 应看到 0x16 -> 0x17 -> 0x1C -> 0x00 几条；
 *   ovf 只在记录超过 32 条后才开始涨。
 */
#define TRACE_DEPTH     32u
#define TRACE_PAGE      6u

/* 结构体定义已提到 net_tcp.h（2026-11-30，Web 的 /api/log 要读它） */
typedef NetTraceEntry_t TcpdTrace_t;

static TcpdTrace_t s_tr[TRACE_DEPTH];
static uint8_t     s_tr_w;          /* 下一个要写的位置 */
static uint32_t    s_tr_n;          /* 累计写入条数 */
static uint32_t    s_tr_ovf;        /* 环形满后被覆盖的条数 */
static uint8_t     s_tr_last_sr = 0xFFu; /* 上一次记录时的 sr，用于判别状态变化 */

/* ★ 记一条 TRACE
 * 做什么：读 Sn_TX_FSR / Sn_RX_RSR，和时间、sr、ir 一起写进环形缓冲。
 * 为什么在事件里现读：崩溃前几毫秒的 TX/RX 缓冲剩余是最关键的现场。
 * 影响什么：一次事件多两次 SPI 读；不写任何 W5500 寄存器。
 * 怎么验证：TRACE 回包里空闲时 fsr 应接近 2048，rsr 平时为 0。
 */
static void Tcpd_Trace(uint8_t sr, uint8_t ir, uint8_t ev)
{
    TcpdTrace_t *e = &s_tr[s_tr_w];

    e->tick  = HAL_GetTick();
    e->sr    = sr;
    e->ir    = ir;
    e->ev    = ev;
    e->txfsr = getSn_TX_FSR(TCP_SN);
    e->rxrsr = getSn_RX_RSR(TCP_SN);
    e->txwr  = getSn_TX_WR(TCP_SN);
    e->txrd  = getSn_TX_RD(TCP_SN);

    s_tr_w = (uint8_t)((s_tr_w + 1u) % (uint8_t)TRACE_DEPTH);
    if (s_tr_n >= (uint32_t)TRACE_DEPTH)
    {
        s_tr_ovf++;
    }
    s_tr_n++;
    s_tr_last_sr = sr;
}

/* ★ 2026-11-30 加：给 Web 的只读 TRACE 接口
 *
 * 做什么
 *   Net_TraceAt(0) 返回最新一条，序号越大越旧；复制指针由调用方只读。
 *
 * 为什么用"返回指针"而不是"拷进数组"
 *   /api/log 要 32 条，拷一份要多 512 字节 RAM；这里只读 ring，零拷贝。
 *
 * 影响什么
 *   只读；写指针由命令通道主循环维护，Web 也在同一任务里轮询，不存在并发写。
 *
 * 怎么验证
 *   Net_TraceWritten() 与 TRACE 回包的 n 相同；超 32 条后 overflow 开始涨。
 */
uint32_t Net_TraceWritten(void)
{
    return s_tr_n;
}

uint32_t Net_TraceOverflow(void)
{
    return s_tr_ovf;
}

const NetTraceEntry_t *Net_TraceAt(uint8_t newest)
{
    uint32_t avail = (s_tr_n < (uint32_t)TRACE_DEPTH) ? s_tr_n : (uint32_t)TRACE_DEPTH;
    uint32_t idx;

    if ((uint32_t)newest >= avail)
    {
        return 0;
    }

    idx = ((uint32_t)s_tr_w + (uint32_t)TRACE_DEPTH - 1u - (uint32_t)newest) %
          (uint32_t)TRACE_DEPTH;

    return &s_tr[idx];
}

/* 见 net_tcp.h 的字段说明 */
void Net_TcpDiag(NetTcpDiag_t *out)
{
    if (out == 0)
    {
        return;
    }

    out->send_fail   = s_tcpd_sfl;
    out->send_part   = s_tcpd_spart;
    out->close_wait  = s_tcpd_ocl;
    out->reopen_ok   = s_tcpd_rop;
    out->timeout_irq = s_tcpd_rsn;
    out->ir_bits     = s_tcpd_ird;
}

static uint8_t  s_buf[TCP_BUF_SZ];
static uint8_t  s_tx[FWD_TX_MAX];
static char     s_line[FWD_LINE_MAX];
static uint16_t s_line_len;

/*==============================================================================
 *  ★ 等 PHY 链路起来（最长 5 秒）
 *
 *  ★ 为什么必须先等：
 *    W5500 在 PHY 链路 DOWN 时会静默忽略 socket 命令，
 *    PHYCFGR 的 LNK 位必须是 1 才能碰任何 socket 寄存器。
 *
 *  ★ 2026-11-22 修：这个函数以前写了但没人调用，
 *    导致"等了链路还是失败"那条历史结论其实没被测过。
 *============================================================================*/
static void Net_WaitLink(void)
{
    uint8_t i;

    for (i = 0u; i < 50u; i++)
    {
        if (W5500_LinkUp() != 0u)
        {
            printf("[NET] link up after %u ms\r\n", (unsigned)(i * 100u));
            return;
        }
        HAL_Delay(100u);
    }

    printf("[NET] link still down after 5s\r\n");
}

/* ★ 只重开 socket 0（自愈用，2026-11-30 加）
 * 做什么：close + socket + listen + 保活，清连接相关状态；不等待链路。
 * 为什么单独一个：Net_TcpInit 开头会等链路最多 5 s，恢复动作里不能阻塞这么久。
 * 影响什么：不动 LNK 统计和 TRACE，不清诊断计数。
 * 怎么验证：WDRST 之后 s0=0，5000 端口能连。
 */
int8_t Net_TcpReopen(void)
{
    close(TCP_SN);

    if (socket(TCP_SN, Sn_MR_TCP, NET_TCP_CMD_PORT, 0u) != (int8_t)TCP_SN)
    {
        W5500_ReportSockFail();
        return -1;
    }

    if (listen(TCP_SN) != SOCK_OK)
    {
        W5500_ReportSockFail();
        return -2;
    }

    W5500_ReportSockOk();

    /* ★ 打上保活，异常断开的 socket 才收得回来 */
    {
        uint8_t ka = (uint8_t)TCP_KEEPALIVE;
        setSn_KPALVTR(TCP_SN, ka);
    }

    s_authed        = 0u;
    s_line_len      = 0u;
    g_tcp_connected = 0u;

    return 0;
}

int8_t Net_TcpInit(void)
{
    Net_WaitLink();

    return Net_TcpReopen();
}

/*==============================================================================
 *  ★ UDP 5002 发现应答（2026-11-30 加）
 *
 *  ★ 做什么
 *    socket 5 以 UDP 监听 5002，只认一行 "GW? 1\r\n"；收到就单播回
 *    "GW! <model> <fw> <ip> <mac> <tcp_port>\r\n"。长度、前缀、版本
 *    任一不对就丢弃，不回复也不打印。
 *
 *  ★ 为什么单独占一个 socket
 *    W5500 只有 8 个 socket，发现协议要求 UDP 5002，只能从 HTTP 的 5 个里
 *    腾一个；HTTP 保留 2~4 三个，socket 6 留空，分配表在 web_srv.c。
 *
 *  ★ 影响什么
 *    静态 RAM 约 180 字节；主循环每次最多读一个数据报，200 ms 内最多回一次。
 *    回包用 recvfrom 拿到的源 IP/源端口，绝不广播，也不主动发任何包。
 *
 *  ★ 怎么验证
 *    PC 侧 discover() 返回 1 台且字段齐全；发 "GW? 2"、"GW?"、200 字节垃圾
 *    都不应答；DISC 命令的 bad 涨而 ok 不涨。
 *============================================================================*/

#define DISC_SN            5u
#define DISC_PORT          5002u
#define DISC_RX_MAX        64u      /* 收包缓冲上限，协议查询行只有 7 字节 */
#define DISC_TX_MAX        64u      /* 一条应答上限，按当前字段计算 51 字节 */
#define DISC_MIN_GAP_MS    200u     /* 两次应答的最小间隔，防止被刷屏 */
#define DISC_REOPEN_MS     1000u    /* 重开 socket 的最小间隔 */
#define DISC_POLL_MS       2u       /* 主循环轮询间隔 */

static uint8_t  s_disc_rx[DISC_RX_MAX];
static uint8_t  s_disc_tx[DISC_TX_MAX];

static uint32_t s_disc_req;          /* 合法查询数 */
static uint32_t s_disc_ok;           /* 应答发送成功数 */
static uint32_t s_disc_bad;          /* 长度/前缀/版本不对的包数 */
static uint32_t s_disc_drop;         /* 限速丢掉的应答数与发送失败数 */
static uint32_t s_disc_reopen_ok;    /* socket 重开成功数 */
static uint32_t s_disc_reopen_fail;  /* socket 重开失败数 */
static uint32_t s_disc_last_reply;   /* 最近一次应答的 tick */
static uint32_t s_disc_poll_tick;    /* 上次轮询的 tick */
static uint32_t s_disc_reopen_tick;  /* 上次重开的 tick */
static uint8_t  s_disc_replied;      /* 0 = 还没回过，第一次不受 200 ms 限 */

/* ★ 只认 "GW? 1" 这一行，\r\n 或 \n 结尾
 * 为什么不用 strcmp：收包缓冲不是以 NUL 结尾，长度必须显式比较。
 * 为什么版本写死 '1'：协议冻结，版本不认识就不应答，交给上位机重试。 */
static uint8_t Disc_IsQuery(const uint8_t *b, uint16_t n)
{
    if (n == 7u)
    {
        return ((b[0] == 'G') && (b[1] == 'W') && (b[2] == '?') &&
                (b[3] == ' ') && (b[4] == '1') && (b[5] == '\r') &&
                (b[6] == '\n')) ? 1u : 0u;
    }

    if (n == 6u)
    {
        return ((b[0] == 'G') && (b[1] == 'W') && (b[2] == '?') &&
                (b[3] == ' ') && (b[4] == '1') &&
                (b[5] == '\n')) ? 1u : 0u;
    }

    return 0u;
}

/* ★ 打开 UDP socket 5
 *
 * 做什么
 *   close 清掉上一次的脏状态，再 socket(5, Sn_MR_UDP, 5002, 0) 打开，
 *   最后确认芯片真的进了 SOCK_UDP 状态。
 *
 * 为什么先 close
 *   W5500 复位后 socket 可能是 CLOSED，也可能残留上次的 UDP 状态；
 *   close 一次保证 OPEN 从干净状态开始，和 Net_TcpReopen 的做法一致。
 *
 * 影响什么
 *   只动 socket 5；失败时上报 W5500 健康计数，由自愈逻辑决定是否整片复位。
 *
 * 怎么验证
 *   DISC 回包 sr=34（0x22 = SOCK_UDP）；拔网线再插回，WDRST S 里 s5=0。
 */
int8_t Net_DiscoveryReopen(void)
{
    close(DISC_SN);

    if (socket(DISC_SN, Sn_MR_UDP, DISC_PORT, 0u) != (int8_t)DISC_SN)
    {
        s_disc_reopen_fail++;
        W5500_ReportSockFail();
        return -1;
    }

    if (getSn_SR(DISC_SN) != SOCK_UDP)
    {
        s_disc_reopen_fail++;
        W5500_ReportSockFail();
        return -2;
    }

    /* ★ 设成非阻塞：SPI 单次假读让 RX_RSR 返回 0 时，recvfrom 会立刻返回
     * BUSY 而不是在驱动里死等；W5500 的假读在本工程有记录，这里必须防。
     * 失败不致命：socket 已打开，只是退回阻塞模式。 */
    {
        uint8_t mode = (uint8_t)SOCK_IO_NONBLOCK;

        (void)ctlsocket(DISC_SN, CS_SET_IOMODE, &mode);
    }

    s_disc_reopen_ok++;
    s_disc_replied = 0u;
    W5500_ReportSockOk();
    return 0;
}

/* ★ 上电初始化：只开 socket，不等待任何链路
 * 为什么不在里面等 PHY：Net_TcpInit 已经等过；这里再等会把启动时间翻倍。
 * 影响什么：失败只打印一行，Net_DiscoveryPoll 每秒自己重试。
 * 怎么验证：上电串口出现 [DISC] udp port 5002 on socket 5。 */
int8_t Net_DiscoveryInit(void)
{
    if (Net_DiscoveryReopen() != 0)
    {
        printf("[DISC] init FAIL\r\n");
        return -1;
    }

    printf("[DISC] udp port %u on socket %u\r\n", (unsigned)DISC_PORT,
           (unsigned)DISC_SN);
    return 0;
}

/* ★ 非阻塞轮询：一次最多取一个数据报
 *
 * 做什么
 *   查 socket 状态，不在 UDP 状态就限速重开；有数据就 recvfrom 一次，
 *   校验通过后按 200 ms 限速单播回一行；坏包只计数。
 *
 * 为什么一次只取一个
 *   主循环一圈约 3 ms，一次取一个不会让 SPI 连续占用几十毫秒；
 *   积压的数据报下一圈继续取，UDP 丢了也不影响功能。
 *
 * 影响什么
 *   没有 HAL_Delay。sendto 内部会等 SENDOK：对端刚发过包，ARP 表项是新鲜的，
 *   正常路径在毫秒级；只有对端在收发之间消失才会走到 W5500 的 ARP 重试上限
 *   （RTR=200 ms、RCR=8，约 1.8 s），仍小于 IWDG 的 4 s。
 *
 * 怎么验证
 *   DISC 的 req/ok 同步涨；发坏包时 bad 涨而 ok 不涨；Q 的 lmax 不劣化。
 */
void Net_DiscoveryPoll(void)
{
    uint32_t now;
    uint8_t  sr;
    int32_t  n;
    uint8_t  peer[4];
    uint16_t peer_port = 0u;
    uint8_t  ip[4];
    uint8_t  mac[6];
    int      m;

    now = HAL_GetTick();

    if ((now - s_disc_poll_tick) < DISC_POLL_MS)
    {
        return;
    }
    s_disc_poll_tick = now;

    sr = getSn_SR(DISC_SN);

    if (sr != SOCK_UDP)
    {
        /* 掉出 UDP 状态就重开，限速 1 s，避免每圈都发 OPEN 命令 */
        if ((now - s_disc_reopen_tick) >= DISC_REOPEN_MS)
        {
            s_disc_reopen_tick = now;
            (void)Net_DiscoveryReopen();
        }
        return;
    }

    if (getSn_RX_RSR(DISC_SN) == 0u)
    {
        return;
    }

    /* 超长包的剩余字节下一圈继续读，校验不过就丢，不会越界 */
    n = recvfrom(DISC_SN, s_disc_rx, (uint16_t)DISC_RX_MAX, peer, &peer_port);

    if (n <= 0)
    {
        return;
    }

    if (Disc_IsQuery(s_disc_rx, (uint16_t)n) == 0u)
    {
        s_disc_bad++;
        return;
    }

    s_disc_req++;

    if ((s_disc_replied != 0u) &&
        ((now - s_disc_last_reply) < DISC_MIN_GAP_MS))
    {
        s_disc_drop++;
        return;
    }

    /* MAC 读 W5500 的 SHAR，IP 读 SIPR；不在固件里另存一份，免得和芯片走差 */
    getSHAR(mac);
    getSIPR(ip);

    m = snprintf((char *)s_disc_tx, (size_t)DISC_TX_MAX,
                 "GW! %s %s %u.%u.%u.%u %02x%02x%02x%02x%02x%02x %u\r\n",
                 GW_MODEL_ID, GW_FW_VERSION,
                 (unsigned)ip[0], (unsigned)ip[1],
                 (unsigned)ip[2], (unsigned)ip[3],
                 (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2],
                 (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5],
                 (unsigned)NET_TCP_CMD_PORT);

    /* 截断的应答宁可不发：上位机按 6 段解析，半行只会被丢掉 */
    if ((m <= 0) || (m >= (int)DISC_TX_MAX))
    {
        s_disc_bad++;
        return;
    }

    /* 单播回 recvfrom 拿到的源地址和源端口，绝不广播 */
    if (sendto(DISC_SN, s_disc_tx, (uint16_t)m, peer, peer_port) == (int32_t)m)
    {
        s_disc_ok++;
        s_disc_last_reply = HAL_GetTick();
        s_disc_replied = 1u;
    }
    else
    {
        s_disc_drop++;
    }
}

/*==============================================================================
 *  ★ 读 socket 状态，三次采样取多数
 *
 *  ★ 为什么不能只读一次：
 *    SPI 跑在 42 MHz 时，单次读 Sn_SR 偶尔会返回 SOCK_CLOSED，
 *    哪怕 socket 其实是 LISTEN 或 ESTABLISHED。
 *    这让状态机跳过 ESTABLISHED 分支，连上的客户端收不到任何回包。
 *============================================================================*/
static uint8_t Net_ReadSr(void)
{
    uint8_t a = getSn_SR(TCP_SN);
    uint8_t b = getSn_SR(TCP_SN);
    uint8_t c = getSn_SR(TCP_SN);

    if (a == b) { return a; }
    if (a == c) { return a; }
    if (b == c) { return b; }

    /* 三次全不一样（很少见）：优先返回任何非 CLOSED 的值 */
    if (a != SOCK_CLOSED) { return a; }
    if (b != SOCK_CLOSED) { return b; }
    return c;
}

/* ★ 采样 Sn_IR：累计位图，并数 TIMEOUT 上升沿
 *
 * 做什么：读一次 Sn_IR，把 CON/DISCON/RECV/SENDOK/TIMEOUT 按位或进 s_tcpd_ird；
 *   只有 TIMEOUT 位从 0 变 1 时给 s_tcpd_rsn 加一。
 *
 * 为什么用上升沿：Sn_IR 的位是粘住的，读它不会清，只有 close() 或 setSn_IR 才清；
 *   每个轮询都数的话，一次真超时会变成每秒几百次，数字就没意义了。
 *
 * 影响什么：只多一次 SPI 读；不写任何寄存器，不改变 socket 状态。
 *
 * 怎么验证：正常连接期间 ird 的 CON 位为 1；rsn 只在保活真超时后涨一次。
 */
static uint8_t Tcpd_SampleIr(uint8_t sr)
{
    uint8_t ir   = getSn_IR(TCP_SN);
    uint8_t rise = (uint8_t)(ir & (uint8_t)(~s_tcpd_ir_prev));

    s_tcpd_ird |= (uint32_t)(ir & (Sn_IR_CON | Sn_IR_DISCON | Sn_IR_RECV |
                                   Sn_IR_SENDOK | Sn_IR_TIMEOUT));

    if (((ir & Sn_IR_TIMEOUT) != 0u) && ((s_tcpd_ir_prev & Sn_IR_TIMEOUT) == 0u))
    {
        s_tcpd_rsn++;
    }

    /* DISCON / TIMEOUT 的上升沿就是协议栈层面的断开现场，分开记事件码 */
    if ((rise & Sn_IR_DISCON) != 0u)
    {
        Tcpd_Trace(sr, ir, 2u);
    }
    if ((rise & Sn_IR_TIMEOUT) != 0u)
    {
        Tcpd_Trace(sr, ir, 3u);
    }

    s_tcpd_ir_prev = ir;

    return ir;
}

/* ★ 给自愈模块写一条 TRACE（2026-11-30 加）
 * 做什么：用 socket 0 当前的 SR/IR 记一条事件，ev 由调用方给（5 = 恢复动作）。
 * 为什么放在这里：黑匣子是本文件的静态环形缓冲，外部只能通过函数写。
 * 影响什么：只写 RAM；最多两次 SPI 读。
 * 怎么验证：WDRST 之后 TRACE 里应出现 e5 记录。
 */
void Net_TraceMark(uint8_t ev)
{
    Tcpd_Trace((uint8_t)getSn_SR(TCP_SN), (uint8_t)getSn_IR(TCP_SN), ev);
}

/*==============================================================================
 *  ★ 十六进制字符转数值，非法返回 -1
 *============================================================================*/
static int8_t Fwd_HexVal(char c)
{
    if ((c >= '0') && (c <= '9')) { return (int8_t)(c - '0'); }
    if ((c >= 'A') && (c <= 'F')) { return (int8_t)(c - 'A' + 10); }
    if ((c >= 'a') && (c <= 'f')) { return (int8_t)(c - 'a' + 10); }
    return -1;
}

/*==============================================================================
 *  ★ 十进制无符号数解析，成功返回 1
 *
 *  ★ 做什么
 *    从 pos 开始跳掉前导空格，连续读十进制数字，结果写进 out，pos 前移到数字之后。
 *
 *  ★ 为什么不能复用 Fwd_HexVal
 *    时间戳是 10 位十进制，1764300000。按十六进制解析会得到另一个数，
 *    而且 0x 前缀之外的字符照样能通过，错误会被静默吞掉。
 *
 *  ★ 影响什么
 *    超过 32 位上限时返回 0，不让它回绕成一个看起来合法的小数字。
 *============================================================================*/
static uint8_t Fwd_DecVal(const char *s, uint16_t n, uint16_t *pos, uint32_t *out)
{
    uint32_t v = 0u;
    uint32_t dgt;
    uint16_t i = *pos;
    uint8_t  digits = 0u;

    while ((i < n) && (s[i] == ' '))
    {
        i++;
    }

    while ((i < n) && (s[i] >= '0') && (s[i] <= '9'))
    {
        dgt = (uint32_t)(s[i] - '0');

        if (v > ((4294967295u - dgt) / 10u))
        {
            return 0u;                     /* 溢出，不接受 */
        }

        v = (v * 10u) + dgt;
        i++;
        digits = (uint8_t)(digits + 1u);
    }

    if (digits == 0u)
    {
        return 0u;
    }

    *pos = i;
    *out = v;
    return 1u;
}

/*==============================================================================
 *  ★ 2026-11-28 加：往回包缓冲后面追加一段（QT 命令专用）
 *
 *  ★ 做什么
 *    把 vsnprintf 的结果接到 out[used] 之后，返回新的已用长度。
 *    空间不够就停在 FWD_TX_MAX - 1，绝不越界。
 *
 *  ★ 为什么不用一次 snprintf 写完整行
 *    QT 有 30 多个计数，参数顺序错一个编译不报错、读数全错，
 *    排查这种错比量时间本身还费时间。
 *
 *  ★ 影响什么
 *    只被 QT 调用，其它命令的路径一个字节都没变。
 *
 *  ★ 怎么验证
 *    QT 回包长度应在 300 字符上下且以 \r\n 结尾，没有乱码或截断。
 *============================================================================*/
static uint16_t Fwd_Add(uint8_t *out, uint16_t used, const char *fmt, ...)
{
    va_list ap;
    int     r;

    if (used >= (FWD_TX_MAX - 2u))
    {
        return used;
    }

    va_start(ap, fmt);
    r = vsnprintf((char *)out + used, (size_t)(FWD_TX_MAX - used), fmt, ap);
    va_end(ap);

    if (r <= 0)
    {
        return used;
    }

    if ((uint32_t)r >= (uint32_t)(FWD_TX_MAX - used))
    {
        return (uint16_t)(FWD_TX_MAX - 2u);         /* 被截断，别再往后写 */
    }

    return (uint16_t)(used + (uint16_t)r);
}



/*==============================================================================
 *  ★ 2026-11-28 加：等三个发送邮箱都空出来（最多 1 ms）
 *
 *  ★ 做了什么
 *    查 CAN1 的空邮箱数，等于 3 才返回 1；等到上界返回 0 也放行。
 *
 *  ★ 为什么必须等"全空"而不是"至少空一个"
 *    实测（2026-11-28，PCAN 抓总线）：一次突发发 20 条同 ID 的帧，
 *    总线上的顺序是 1,2,4,5,...,20,3 —— 第 3 帧被饿到最后才发。
 *    原因是 bxCAN 同 ID 时先发低编号邮箱，而 HAL_CAN_AddTxMessage
 *    又只往最低的空邮箱里装：刚空出来的 0 号邮箱立刻被新帧占住，
 *    2 号邮箱里那帧永远排不上。ISO-TP 的连续帧必须按序，
 *    记录仪一看到序号跳号就整包作废（iso_tp.c 的 why=7），后面全是孤儿帧。
 *
 *  ★ 影响什么
 *    每装一帧要等上一帧在总线上发完（500 kbps 一帧约 250 us）。
 *    最坏阻塞仍是 1 ms，和原来 HAL_Delay(1u) 的上界一样；
 *    换来的是转发路径严格按序，这是 ISO-TP 的硬要求。
 *
 *  ★ 怎么验证
 *    同样 20 条突发，总线上的顺序应是 1..20 严格递增；
 *    QT 里 mbms（等总线时间）从 5684 ms 降到 1000 ms 以内。
 *============================================================================*/
static uint8_t Fwd_WaitBusIdle(void)
{
    uint32_t t0  = PROF_NOW();
    uint32_t lim = ((g_pf_mhz != 0u) ? g_pf_mhz : 168u) * 1000u;   /* 1 ms 的周期数 */

    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 3u)
    {
        if ((PROF_NOW() - t0) >= lim)
        {
            return 0u;
        }
    }

    return 1u;
}
/*==============================================================================
 *  ★ 执行一条命令
 *
 *  ★ 返回 回包长度，0 表示这条命令不需要回包
 *
 *  ★ 为什么 CAN 命令成功时不回包：
 *    一次 256 字节的 ISO-TP 报文要发 37 帧。如果每帧都等一个回包，
 *    37 次往返就把传输时间从 10 ms 拖到 100 ms 以上，测不出真实吞吐。
 *    所以成功时不回话，出错靠 Q 命令里的 drop 计数看。
 *
 *  ★ 命令表（一行一条，\n 结尾，\r 会被忽略）
 *    PING               回 PONG
 *    Q                  回一行计数
 *    TCPD               命令通道诊断计数（只读，不写任何状态）
 *    TRACE [page]       最近 32 条状态/IR 事件黑匣子，每页 8 条（只读）
 *    BKP                备份域健康（备份域断没断过电、时间和信任位在不在），只读
 *    CAN <ID> <DATA>    ID 是 3 位十六进制，DATA 是每字节 2 位十六进制
 *============================================================================*/
static uint16_t Fwd_Exec(const char *s, uint16_t n, uint8_t *out)
{
    uint16_t i;
    uint16_t k;

    /* 去掉行尾的 \r 和空格 */
    while ((n > 0u) && ((s[n - 1u] == '\r') || (s[n - 1u] == ' ')))
    {
        n--;
    }
    if (n == 0u)
    {
        return 0u;
    }

    g_fwd_cmd_cnt++;
    g_pf_cmd_n++;               /* 2026-11-28 加：探针，统计一轮里处理了几条命令 */

    /* ---- PING：socket 层通不通的冒烟测试 ---- */
    if ((n == 4u) && (s[0] == 'P') && (s[1] == 'I') && (s[2] == 'N') && (s[3] == 'G'))
    {
        out[0] = 'P'; out[1] = 'O'; out[2] = 'N'; out[3] = 'G';
        out[4] = '\r'; out[5] = '\n';
        return 6u;
    }
    /* ---- AUTH <token>：解锁写操作 ---- */
    if ((n > 5u) && (s[0] == 'A') && (s[1] == 'U') && (s[2] == 'T')
        && (s[3] == 'H') && (s[4] == ' '))
    {
        static const char tok[] = NET_TCP_TOKEN;
        uint8_t ok = 1u;
        int     mm;

        k = 5u;
        while ((k < n) && (s[k] == ' '))
        {
            k++;
        }

        for (i = 0u; tok[i] != '\0'; i++)
        {
            if ((k >= n) || (s[k] != tok[i]))
            {
                ok = 0u;
                break;
            }
            k++;
        }

        /* 后面多给了字符也算错，免得 "CHANGE-ME-TOKENXYZ" 被当成通过 */
        if ((ok != 0u) && (k != n))
        {
            ok = 0u;
        }

        if (ok != 0u)
        {
            s_authed = 1u;
            mm = snprintf((char *)out, (size_t)FWD_TX_MAX, "AUTH OK\r\n");
        }
        else
        {
            s_authed = 0u;
            g_fwd_auth_fail++;
            mm = snprintf((char *)out, (size_t)FWD_TX_MAX, "AUTH FAIL\r\n");
        }

        return (mm > 0) ? (uint16_t)mm : 0u;
    }

    /* ---- Q：一行状态，脚本靠它判断有没有发太快 ---- */
    if ((n == 1u) && (s[0] == 'Q'))
    {
        /* ★ 2026-11-23 加 ff/cf/fc/to 四项：没有这四个数就没法证明流控在工作
         *   · ff 是首帧数，cf 是连续帧数，两者之比就是平均每包几帧
         *   · fc 是等到的流控帧数，to 是等待失败数 —— 健康时 to 恒为 0 */
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "Q rf=%lu tx=%lu ok=%lu drop=%lu bad=%lu ack=%lu "
                         "ff=%lu cf=%lu fc=%lu to=%lu wms=%lu wmax=%lu "
                         "cfd=%lu c2=%lu c2rx=%lu c2tx=%lu c2rt=%lu txd=%lu\r\n",
                         (unsigned long)g_can_rx_frames,
                         (unsigned long)g_can_tx_frames,
                         (unsigned long)g_fwd_can_ok,
                         (unsigned long)g_fwd_can_drop,
                         (unsigned long)g_fwd_bad_cmd,
                         (unsigned long)g_can_ack_err,
                         (unsigned long)g_fwd_isotp_ff,
                         (unsigned long)g_fwd_isotp_cf,
                         (unsigned long)g_fwd_isotp_fc,
                         (unsigned long)g_fwd_isotp_fc_to,
                         (unsigned long)g_fwd_isotp_wait_ms,
                         (unsigned long)g_fwd_isotp_wait_max,
                         (unsigned long)g_fwd_isotp_cf_dropped,
                         (unsigned long)g_can2_self_test,
                         (unsigned long)g_can2_rx_frames,
                         (unsigned long)g_can2_tx_frames,
                         (unsigned long)g_gw_route_hit,
                         (unsigned long)g_gw_txq_drop);
        if (m <= 0)
        {
            return 0u;
        }
        return (uint16_t)m;
    }

    /* ---- TOF：ToF 激光测距模块状态（2026-11-30 改成读缓存）
     *
     * ★ 做什么
     *   TOF  回一行：最近一次采样的距离/可信度/有效标志/版本，加上
     *        "上一次成功采样距今多久（age）"、请求/成功/CRC/超时/连击失败计数。
     *
     * ★ 为什么不再现场发帧
     *   模块由 tof.c 的状态机每 40 ms 在后台轮询；命令里再发一帧会阻塞最多
     *   100 ms，把 CAN 转发和 TCP 一起拖住（2026-11-30 之前的版本就是这样）。
     *   现在只读 Tof_Result() 与 Tof_GetStats()，都不阻塞。
     *
     * ★ 影响什么
     *   只读，不设 AUTH，不改任何状态。回包约 150 字符，FWD_TX_MAX 是 400。
     *
     * ★ 怎么验证
     *   dist 应在 50~4000；age 小于 300 说明刚采到；拿手挡住探头 dist 变小。
     */
    /* ---- UI：屏幕首页的镜像（2026-11-30 加，只读，不需要 AUTH）
     *
     * 做什么
     *   把首页当前显示的内容原样回一行，用来验收"屏幕 = 回包"。
     * 为什么需要
     *   板子没有串口到 PC，屏幕上显示什么只能靠人看；有了这条，
     *   回包和屏幕读的是同一份 g_ui_home 镜像，可以逐字对照。
     * 影响什么
     *   只读，不改任何状态；回包最长约 200 字符，FWD_TX_MAX 是 400。
     * 怎么验证
     *   TCP 发 UI，回包每个字段应与首页逐项一致。
     */
    if ((n == 2u) && (s[0] == 'U') && (s[1] == 'I'))
    {
        return Ui_ReportHome((char *)out, (uint16_t)FWD_TX_MAX);
    }
    /* ---- TOFP <ms>：改 ToF 轮询周期（2026-11-30 加，诊断用）
     *
     * ★ 做什么
     *   TOFP <20~5000>  改状态机的轮询周期，回 "TOFP <实际生效值>"。
     *
     * ★ 为什么留这个口
     *   模块能吃多快的节奏是实测出来的，不是文档说了算。有了它，
     *   找临界节奏不用每次改常量重烧（每次重烧都要复位板子）。
     *
     * ★ 影响什么
     *   需要 AUTH；只改周期，不改波特率/地址/寄存器内容。
     *
     * ★ 怎么验证
     *   AUTH 后发 TOFP 200，TOF 回包里 p 应变成 200；退避中不改 p。
     */
    if ((n >= 6u) && (s[0] == 'T') && (s[1] == 'O') && (s[2] == 'F') &&
        (s[3] == 'P') && (s[4] == ' '))
    {
        uint16_t pos = 5u;
        uint32_t v = 0u;
        int      m;

        if (s_authed == 0u)
        {
            g_fwd_auth_fail++;
            m = snprintf((char *)out, (size_t)FWD_TX_MAX, "AUTH REQUIRED\r\n");
            return (m > 0) ? (uint16_t)m : 0u;
        }

        if ((Fwd_DecVal(s, n, &pos, &v) == 0u) || (v < 20u) || (v > 5000u))
        {
            g_fwd_bad_cmd++;
            m = snprintf((char *)out, (size_t)FWD_TX_MAX, "TOFP BAD\r\n");
            return (m > 0) ? (uint16_t)m : 0u;
        }

        m = snprintf((char *)out, (size_t)FWD_TX_MAX, "TOFP %u\r\n",
                     (unsigned)Tof_SetPeriod((uint16_t)v));
        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- MB：当前 Modbus 主站从站描述（2026-11-30 加，只读） */
    if ((n == 2u) && (s[0] == 'M') && (s[1] == 'B'))
    {
        return Tof_ReportSlave((char *)out, (uint16_t)FWD_TX_MAX);
    }

    if ((n == 3u) && (s[0] == 'T') && (s[1] == 'O') && (s[2] == 'F'))
    {
        const Tof_Probe_t *tr = Tof_Result();
        const Tof_Stats_t *ts = Tof_GetStats();
        char     hex[TOF_FRAME_MAX * 3u + 1u];
        char     agebuf[12];
        uint32_t now = HAL_GetTick();
        uint16_t k;
        uint16_t p = 0u;
        int      m;

        if (tr->last_ok_tick == 0u)
        {
            (void)snprintf(agebuf, sizeof(agebuf), "never");
        }
        else
        {
            (void)snprintf(agebuf, sizeof(agebuf), "%lu",
                           (unsigned long)(now - tr->last_ok_tick));
        }

        for (k = 0u; (k < tr->n) && (k < (uint16_t)TOF_FRAME_MAX); k++)
        {
            int w = snprintf(&hex[p], sizeof(hex) - p, "%02X ", (unsigned)tr->raw[k]);

            if (w <= 0)
            {
                break;
            }
            p = (uint16_t)(p + (uint16_t)w);
        }
        if (p > 0u)
        {
            hex[p - 1u] = '\0';         /* 去掉末尾空格 */
        }
        else
        {
            hex[0] = '\0';
        }

        m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                     "TOF n=%u dist=%u conf=%u valid=%u ver=%u "
                     "req=%lu ok=%lu crc=%lu to=%lu bl=%lu cf=%u drop=%lu ore=%lu "
                     "isr=%lu txq=%lu txd=%lu "
                     "age=%s p=%lu cr1=%08lX sr=%08lX io=%04lX,%08lX hex=%s\r\n",
                     (unsigned)tr->n, (unsigned)tr->dist_mm, (unsigned)tr->conf,
                     (unsigned)tr->valid, (unsigned)tr->ver,
                     (unsigned long)ts->req, (unsigned long)ts->ok,
                     (unsigned long)ts->crc_err, (unsigned long)ts->timeout,
                     (unsigned long)ts->bad_len, (unsigned)ts->consec_fail,
                     (unsigned long)ts->drop, (unsigned long)ts->ore,
                     (unsigned long)ts->isr, (unsigned long)ts->txq,
                     (unsigned long)ts->txd,
                     agebuf, (unsigned long)ts->period_ms,
                     (unsigned long)ts->hw_cr1, (unsigned long)ts->hw_sr,
                     (unsigned long)(ts->hw_moder & 0xFFFFu),
                     (unsigned long)ts->hw_afr1, hex);

        return (m > 0) ? (uint16_t)m : 0u;
    }
    /* ---- WDRST：主动跑一次 W5500 自愈（2026-11-30 加）
     *
     * 做什么
     *   WDRST    把恢复请求排进主循环，立刻回 "WDRST start cnt=<序号>"；需要 AUTH
     *   WDRST S  回最近一次恢复的分步结果（只读，不需要 AUTH）
     *
     * 为什么不在命令里直接恢复
     *   恢复会把正在回这条命令的 socket 0 一起复位；send() 出去的数据还在芯片
     *   TX 缓冲里，RST 一来就没了。所以先回包、下一圈主循环再执行恢复，
     *   结果留给重连后的 WDRST S 读。
     *
     * 影响什么
     *   执行时四个服务全部重建、所有连接断开；TCPD 的 rc/rf/rl/lnk/sfc 可对账。
     *
     * 怎么验证
     *   发 WDRST 应回 start；重连后 WDRST S 的 step 指出停在哪一步，
     *   s0/s1/s2/s7 正常，TCPD 的 rc 加一。
     */
    if ((n == 5u) && (s[0] == 'W') && (s[1] == 'D') && (s[2] == 'R') &&
        (s[3] == 'S') && (s[4] == 'T'))
    {
        int m;

        if (s_authed == 0u)
        {
            g_fwd_auth_fail++;
            m = snprintf((char *)out, (size_t)FWD_TX_MAX, "AUTH REQUIRED\r\n");
            return (m > 0) ? (uint16_t)m : 0u;
        }

        s_wdrst_wait = 5u;          /* 等 5 圈主循环，确保 start 的回包已经发出去 */
        m = snprintf((char *)out, (size_t)FWD_TX_MAX, "WDRST start cnt=%lu\r\n",
                     (unsigned long)(g_w5500_recover_cnt + 1u));
        return (m > 0) ? (uint16_t)m : 0u;
    }

    if ((n == 7u) && (s[0] == 'W') && (s[1] == 'D') && (s[2] == 'R') &&
        (s[3] == 'S') && (s[4] == 'T') && (s[5] == ' ') && (s[6] == 'S'))
    {
        return W5500_FormatLastRecover((char *)out, (uint16_t)FWD_TX_MAX);
    }

    /* ---- TRACE：命令通道黑匣子（2026-11-30 加）
     *
     * 做什么
     *   TRACE      回最新 6 条记录（page 0，先老后新）
     *   TRACE 1..5 翻更早的页；每条记录是 tick ev sr ir fsr rsr wr rd
     *
     * 为什么这么设计
     *   32 条完整记录约 1800 字符，塞不下 FWD_TX_MAX = 400；
     *   每页 6 条约 370 字符，一次连接读一页，不用长时间占着 socket。
     *
     * 影响什么
     *   只读 RAM 和计数器，不写 W5500 寄存器、不关 socket、不设 AUTH。
     *
     * 怎么验证
     *   正常连一次再断一次：page0 应看到 0x16(SYNRECV) -> 0x17 -> 0x1C -> 0x00，
     *   断开那条 ir 的 bit1(DISCON)=1；ovf 只在超过 32 条后涨。
     */
    if (((n == 5u) && (s[0] == 'T') && (s[1] == 'R') && (s[2] == 'A') &&
         (s[3] == 'C') && (s[4] == 'E')) ||
        ((n == 7u) && (s[0] == 'T') && (s[1] == 'R') && (s[2] == 'A') &&
         (s[3] == 'C') && (s[4] == 'E') && (s[5] == ' ') &&
         (s[6] >= '0') && (s[6] <= '5')))
    {
        uint32_t page  = (n == 7u) ? (uint32_t)(s[6] - '0') : 0u;
        uint32_t avail = (s_tr_n < (uint32_t)TRACE_DEPTH) ? s_tr_n : (uint32_t)TRACE_DEPTH;
        uint32_t start = page * (uint32_t)TRACE_PAGE;
        uint32_t k;
        uint16_t pos;
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "TRACE page=%lu n=%lu ovf=%lu avail=%lu\r\n",
                         (unsigned long)page, (unsigned long)s_tr_n,
                         (unsigned long)s_tr_ovf, (unsigned long)avail);

        if (m <= 0)
        {
            return 0u;
        }
        pos = (uint16_t)m;

        for (k = start + (uint32_t)TRACE_PAGE; k > start; k--)
        {
            uint32_t kk = k - 1u;
            uint32_t idx;
            const TcpdTrace_t *e;
            int w;

            if (kk >= avail)
            {
                continue;
            }
            idx = (uint32_t)((s_tr_w + (uint8_t)TRACE_DEPTH - 1u - (uint8_t)kk) %
                             (uint8_t)TRACE_DEPTH);
            e = &s_tr[idx];
            w = snprintf((char *)&out[pos], (size_t)(FWD_TX_MAX - pos),
                         "T%lu e%u s=%02X i=%02X f=%u r=%u w=%u d=%u\r\n",
                         (unsigned long)e->tick,
                         (unsigned)e->ev,
                         (unsigned)e->sr,
                         (unsigned)e->ir,
                         (unsigned)e->txfsr,
                         (unsigned)e->rxrsr,
                         (unsigned)e->txwr,
                         (unsigned)e->txrd);
            if (w <= 0)
            {
                break;
            }
            pos = (uint16_t)(pos + (uint16_t)w);
            if ((uint32_t)pos >= (uint32_t)FWD_TX_MAX)
            {
                break;
            }
        }
        return pos;
    }

    /* ---- TCPD：命令通道诊断计数（2026-11-30 加）
     *
     * 做什么
     *   TCPD  回一行只读计数：状态读到次数、close/重开次数、send 成功/失败次数、
     *         Sn_IR 位图与 RX 最大值，外加当前 Sn_SR 和 Sn_KPALVTR。
     *
     * 为什么另开命令
     *   10054 偶发且会停；只能靠固件自己记账，崩过之后连一次把账读走。
     *   不塞进 Q：Q 有脚本按字段解析，而且 Q 已经 150 字符。
     *
     * 影响什么
     *   只读计数器和三个寄存器（Sn_SR / Sn_IR / Sn_KPALVTR），不写、不关 socket、不设 AUTH。
     *   回包约 215 字符，远小于 FWD_TX_MAX = 400。
     *
     * 怎么验证
     *   空闲时 sfl 恒 0；客户端主动断开时 cw/ocl 各涨一次；
     *   崩溃那轮之后看 sfl 与 cw/ocl 谁涨，即可区分两个候选机理。
     */
    if ((n == 4u) && (s[0] == 'T') && (s[1] == 'C') && (s[2] == 'P') && (s[3] == 'D'))
    {
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "TCPD es=%lu cw=%lu cl=%lu in=%lu ls=%lu ot=%lu last=0x%02lX "
                         "ocl=%lu rop=%lu sok=%lu sfl=%lu sp=%lu "
                         "ird=%lu rsm=%lu rsn=%lu ka=%lu sr=%lu "
                         "rc=%lu rf=%lu rl=%lu lnk=%lu sfc=%lu cnd=%lu\r\n",
                         (unsigned long)s_tcpd_es,
                         (unsigned long)s_tcpd_cw,
                         (unsigned long)s_tcpd_cl,
                         (unsigned long)s_tcpd_in,
                         (unsigned long)s_tcpd_ls,
                         (unsigned long)s_tcpd_ot,
                         (unsigned long)s_tcpd_last_other,
                         (unsigned long)s_tcpd_ocl,
                         (unsigned long)s_tcpd_rop,
                         (unsigned long)s_tcpd_sok,
                         (unsigned long)s_tcpd_sfl,
                         (unsigned long)s_tcpd_spart,
                         (unsigned long)s_tcpd_ird,
                         (unsigned long)s_tcpd_rsm,
                         (unsigned long)s_tcpd_rsn,
                         (unsigned long)getSn_KPALVTR(TCP_SN),
                         (unsigned long)getSn_SR(TCP_SN),
                         (unsigned long)g_w5500_recover_cnt,
                         (unsigned long)g_w5500_recover_fail,
                         (unsigned long)g_w5500_recover_last_ms,
                         (unsigned long)W5500_LinkUp(),
                         (unsigned long)g_w5500_sock_fail_streak,
                         (unsigned long)g_w5500_health.cond_last);

        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- RTOS：任务栈水位与内核堆余量（2026-11-28 加）
     *
     * ★ 做什么
     *   RTOS  回一行：当前任务和空闲任务的栈水位、堆剩余、任务数、rawq 溢出数
     *
     * ★ 为什么另开命令
     *   Q 已经 150 字符，FWD_TX_MAX 只有 400；栈水位是迁移期临时观测点，
     *   塞进 Q 会改现有脚本的解析，单独一条读写都方便，验收完可以留着。
     *
     * ★ 影响什么
     *   只读，不改状态，不设 AUTH 门槛。回包约 90 字符，不碰寄存器语义。
     *
     * ★ 怎么验证
     *   gw 是当前任务（主循环）的剩余栈，单位字节，应大于 1024；
     *   idle 是空闲任务，hmin 为 0 说明没有分配失败过；
     *   enoise 是编码器噪声闸门关闭的次数，正常恒为 0；
     *   emax 是见过最大的原始计数增量，正常是个位到十位数。
     */
    if ((n == 4u) && (s[0] == 'R') && (s[1] == 'T') && (s[2] == 'O') && (s[3] == 'S'))
    {
        TaskHandle_t idle = xTaskGetIdleTaskHandle();
        TaskHandle_t sd   = xTaskGetHandle("gw_sd");
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "RTOS gw=%lu sd=%lu idle=%lu hfree=%lu hmin=%lu nt=%lu rawq=%lu "
                         "rows=%lu rbad=%lu rovf=%lu ferr=%lu self=%lu "
                         "loops=%lu pmax=%lu busy=%lu uic=%lu upc=%lu "
                         "enoise=%lu emax=%lu\r\n",
                         (unsigned long)(uxTaskGetStackHighWaterMark(NULL) * 4u),
                         (unsigned long)((sd != NULL) ? (uxTaskGetStackHighWaterMark(sd) * 4u) : 0u),
                         (unsigned long)(uxTaskGetStackHighWaterMark(idle) * 4u),
                         (unsigned long)xPortGetFreeHeapSize(),
                         (unsigned long)xPortGetMinimumEverFreeHeapSize(),
                         (unsigned long)uxTaskGetNumberOfTasks(),
                         (unsigned long)g_gw_rawq_ovf,
                         (unsigned long)g_sdlog.row_ok,
                         (unsigned long)g_sdlog.row_bad,
                         (unsigned long)g_sdlog.row_overrun,
                         (unsigned long)g_sdlog.flush_err,
                         (unsigned long)g_sdlog.selfcheck_err,
                         (unsigned long)g_sd_loops,
                         (unsigned long)g_sd_poll_us_max,
                         (unsigned long)g_fs_busy,
                         (unsigned long)g_ui_max_cyc,
                         (unsigned long)g_up_max_cyc,
                         (unsigned long)g_enc_noise,
                         (unsigned long)g_enc_peak);

        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- SDS：写卡耗时的分项读数（2026-11-28 加）
     *
     * ★ 做什么
     *   SDS 回一行微秒数。一次落盘拆成两段：f_write 与 f_sync；
     *   f_write 内部再拆成等 DMA、等 TXACT 清、等卡内部编程三段。
     *
     * ★ 为什么加
     *   要判断那 50~100 ms 到底是"在等 SD 卡"还是"在算"。
     *   等待占大头就只能减少落盘次数；计算占大头才值得改代码。
     *
     * ★ 影响什么
     *   只读，不改任何状态。回包约 150 字符，FWD_TX_MAX 装得下。
     *
     * ★ 怎么验证
     *   跑一分钟，fl 应涨约 60。若 cw 的累计值接近 fw 的累计值，
     *   说明时间花在等卡上，软件改不动它。
     */
    if ((n == 3u) && (s[0] == 'S') && (s[1] == 'D') && (s[2] == 'S'))
    {
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "SDS fl=%lu fw=%lu/%lu fs=%lu/%lu dn=%lu dw=%lu/%lu dg=%lu/%lu cw=%lu/%lu to=%lu er=%lu sk=%lu/%lu\r\n",
                         (unsigned long)g_sdlog.flush_cnt_crit,
                         (unsigned long)g_sdlog.sum_write_ms,
                         (unsigned long)g_sdlog.max_write_ms,
                         (unsigned long)g_sdlog.sum_sync_ms,
                         (unsigned long)g_sdlog.max_sync_ms,
                         (unsigned long)g_sd_dma_calls,
                         (unsigned long)g_sd_dma_wait_sum_us,
                         (unsigned long)g_sd_dma_wait_us,
                         (unsigned long)g_sd_dma_gap_sum_us,
                         (unsigned long)g_sd_dma_gap_us,
                         (unsigned long)g_sd_card_wait_sum_us,
                         (unsigned long)g_sd_card_wait_us,
                         (unsigned long)g_sd_dma_timeout,
                         (unsigned long)g_sd_dma_err,
                         (unsigned long)g_sd_seek_sum_us,
                         (unsigned long)g_sd_seek_max_us);

        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- BKP：备份域健康（2026-11-28 加）
     *
     * ★ 做什么
     *   BKP  回一行：备份域断没断过电、LSE 还是 LSI、trust 魔数在不在、
     *   上次复位是什么类型、启动见证数到几。
     *
     * ★ 为什么另开一条命令
     *   TIME 有脚本在解析，格式不能动。而备份域状态是排障用的：
     *   电池真的耗尽时，现场只有这一条能回答"时间为什么回零了"。
     *
     * ★ 影响什么
     *   只读备份域与 RCC 状态寄存器，不改任何计数器，不设 AUTH 门槛。
     *   回包约 170 字符，远小于 FWD_TX_MAX = 400。
     *
     * ★ 怎么验证
     *   正常上电回 state=OK dom=held src0=LSE magic=1，boot 每次加一；
     *   备份域被复位后回 state=LOST dom=lost，u0=946684800、bkp0=0。
     */
    if ((n == 3u) && (s[0] == 'B') && (s[1] == 'K') && (s[2] == 'P'))
    {
        return Bkp_FormatReport((char *)out, (uint16_t)FWD_TX_MAX);
    }

    /* ---- LNK：F407 与 ESP32 双 UART 链路的测试与状态（2026-11-29 加）
     *
     * ★ 做了什么
     *   LNK            回一行累计统计：速率、收发帧数、往返耗时、错误名
     *   LNK N <帧数>   起一轮数据面自测，回计划帧数与当前速率
     *   LNK B <波特率> 先等对端确认，再把数据面切到新速率
     *   LNK P          控制面发一次 PING，回返回码的名字
     *   LNK D          控制面接收诊断（crx/cre/cline/PING 结果），只读
     *
     * ★ 为什么另开一条命令
     *   ESP32 链路在板子内部，PC 侧看不见；没有这条命令只能拔线或看串口。
     *   不塞进 Q 与 RTOS：那两行有脚本在按字段解析，加字段会破坏别人的脚本。
     *
     * ★ 影响什么
     *   LNK N 只置标志，收发由主循环的 Link_Poll 推进；LNK B 与 LNK P
     *   分别阻塞约 100 ms 与 20 ms，其它命令不受影响。最长回包 375 字符
     *   （2026-11-30 加业务帧字段后按每个计数 10 位、波特率 7 位逐字段相加），
     *   仍小于 FWD_TX_MAX = 400。
     *
     * ★ 怎么验证
     *   telnet 192.168.1.100 5000，LNK 回 baud=115200 run=0 err=OK；
     *   LNK N 200 之后 run=1，sent 每圈加一，跑满回 run=0；
     *   LNK B 921600 回 ret=OK 后，LNK 里的 baud 变成 921600。
     */
    if ((n == 3u) && (s[0] == 'L') && (s[1] == 'N') && (s[2] == 'K'))
    {
        const Link_Stats_t *st = Link_GetStats();
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "LNK baud=%lu sent=%lu ok=%lu bad=%lu lost=%lu rx=%lu tx=%lu "
                         "rmax=%lu rlast=%lu ctrl=%lu cbad=%lu clost=%lu "
                         "run=%u err=%s ore=%lu drop=%lu idle=%lu irq=%lu "
                         "bsent=%lu bok=%lu blost=%lu bbad=%lu bbusy=%lu btxe=%lu bpend=%u\r\n",
                         (unsigned long)st->baud,
                         (unsigned long)st->frames_sent,
                         (unsigned long)st->frames_ok,
                         (unsigned long)st->frames_bad,
                         (unsigned long)st->frames_lost,
                         (unsigned long)st->bytes_recv,
                         (unsigned long)st->bytes_sent,
                         (unsigned long)st->round_us_max,
                         (unsigned long)st->round_us_last,
                         (unsigned long)st->ctrl_ok,
                         (unsigned long)st->ctrl_bad,
                         (unsigned long)st->ctrl_lost,
                         (unsigned)st->running,
                         Link_ErrName(st->last_err),
                         (unsigned long)Link_DiagOre(),
                         (unsigned long)Link_DiagDrop(),
                         (unsigned long)Link_DiagIdle(),
                         (unsigned long)Link_DiagIrq(),
                         (unsigned long)st->biz_sent,
                         (unsigned long)st->biz_ok,
                         (unsigned long)st->biz_lost,
                         (unsigned long)st->biz_ack_bad,
                         (unsigned long)st->biz_busy,
                         (unsigned long)st->biz_tx_err,
                         (unsigned)st->biz_pending);

        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- LNK D：控制面接收链路的诊断读数（2026-11-30 加）
     * 做什么：回 crx（从 USART2 环读出的字节数）、cre（环满/溢出次数）、
     *   cline（拼完的整行数）、ctrl/cbad/clost（PING 结果）、bpend（是否有帧等 ACK）
     * 为什么加：ACK 收不到时要分清"对端没发"和"本机收丢了"，
     *   只看 biz_ok 分不出来，这三个计数能一刀切开
     * 影响什么：只读，不改任何状态；回包约 100 字符
     * 怎么验证：对端每秒回 ACK 时 crx 涨约 12；对端静默时 crx 不涨
     */
    if ((n == 5u) && (s[0] == 'L') && (s[1] == 'N') && (s[2] == 'K') &&
        (s[3] == ' ') && (s[4] == 'D'))
    {
        const Link_Stats_t *st = Link_GetStats();
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "LNK diag crx=%lu cre=%lu cline=%lu ctrl=%lu cbad=%lu clost=%lu bpend=%u\r\n",
                         (unsigned long)st->ctrl_rx,
                         (unsigned long)st->ctrl_ore,
                         (unsigned long)st->ctrl_line,
                         (unsigned long)st->ctrl_ok,
                         (unsigned long)st->ctrl_bad,
                         (unsigned long)st->ctrl_lost,
                         (unsigned)st->biz_pending);

        return (m > 0) ? (uint16_t)m : 0u;
    }

    if ((n == 5u) && (s[0] == 'L') && (s[1] == 'N') && (s[2] == 'K') &&
        (s[3] == ' ') && (s[4] == 'P'))
    {
        Link_Ret_t ret = Link_PingCtrl();
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "LNK ping ret=%s\r\n", Link_ErrName((uint8_t)ret));

        return (m > 0) ? (uint16_t)m : 0u;
    }

    if ((n > 6u) && (s[0] == 'L') && (s[1] == 'N') && (s[2] == 'K') &&
        (s[3] == ' ') && (s[4] == 'B') && (s[5] == ' '))
    {
        char       num[12];
        uint16_t   pos = 0u;
        uint32_t   baud;
        Link_Ret_t ret;
        int m;

        while ((pos < 11u) && ((uint16_t)(6u + pos) < n))
        {
            num[pos] = s[6u + pos];
            pos++;
        }
        num[pos] = '\0';

        baud = (uint32_t)strtoul(num, NULL, 10);
        ret  = Link_SetBaud(baud);

        m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                     "LNK baud set=%lu ret=%s\r\n",
                     (unsigned long)baud, Link_ErrName((uint8_t)ret));

        return (m > 0) ? (uint16_t)m : 0u;
    }

    if ((n > 6u) && (s[0] == 'L') && (s[1] == 'N') && (s[2] == 'K') &&
        (s[3] == ' ') && (s[4] == 'N') && (s[5] == ' '))
    {
        char       num[12];
        uint16_t   pos = 0u;
        uint32_t   frames32;
        uint16_t   frames;
        Link_Ret_t ret;
        const Link_Stats_t *st;
        int m;

        while ((pos < 11u) && ((uint16_t)(6u + pos) < n))
        {
            num[pos] = s[6u + pos];
            pos++;
        }
        num[pos] = '\0';

        frames32 = (uint32_t)strtoul(num, NULL, 10);

        /* 上界不截断：70000 截成 4464 会跑一半就报跑完，比直接报错更难查 */
        if ((frames32 == 0u) || (frames32 > 65535u))
        {
            m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "LNK start ERR=%s\r\n",
                         Link_ErrName((uint8_t)LINK_ERR_PARAM));
            return (m > 0) ? (uint16_t)m : 0u;
        }

        frames = (uint16_t)frames32;
        ret    = Link_StartSelfTest(frames);

        if (ret == LINK_OK)
        {
            st = Link_GetStats();
            m  = snprintf((char *)out, (size_t)FWD_TX_MAX,
                          "LNK start n=%lu baud=%lu\r\n",
                          (unsigned long)st->frames_planned,
                          (unsigned long)st->baud);
        }
        else
        {
            m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "LNK start ERR=%s\r\n", Link_ErrName((uint8_t)ret));
        }

        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- QTR / QT：耗时探针清零与读数（2026-11-28 加）
     *
     * ★ 做什么
     *   QTR  把探针计数全部清零，回 "QTR OK"
     *   QT   回一行毫秒数，字段含义见 docs/06-故障案例.md
     *
     * ★ 为什么另开一条命令而不是塞进 Q
     *   Q 那行已经约 150 字符，FWD_TX_MAX 只有 160，装不下三十多个新字段。
     *   截断的计数比没有计数更糟：看着有数，其实是半句话。
     *
     * ★ 影响什么
     *   只读并格式化，不做任何动作。回包最长约 340 字符，
     *   需要 W5500 的 2 KB 发送缓冲，正常配置下够用。
     *
     * ★ 怎么验证
     *   QTR 之后发 QT，所有字段应接近 0；跑一次 OTA 再发 QT，各段都有数。
     */
    if ((n == 3u) && (s[0] == 'Q') && (s[1] == 'T') && (s[2] == 'R'))
    {
        Prof_Reset();
        out[0] = 'Q'; out[1] = 'T'; out[2] = 'R'; out[3] = ' ';
        out[4] = 'O'; out[5] = 'K'; out[6] = '\r'; out[7] = '\n';
        return 8u;
    }

    if ((n == 2u) && (s[0] == 'Q') && (s[1] == 'T'))
    {
        /* 毫秒 = 周期 / (MHz * 1000)。用 64 位除法，30 秒累加也不会溢出 */
        uint32_t div = ((g_pf_mhz != 0u) ? g_pf_mhz : 168u) * 1000u;
        uint16_t k2  = 0u;

        k2 = Fwd_Add(out, k2, "QT mhz=%lu", (unsigned long)g_pf_mhz);

        k2 = Fwd_Add(out, k2, " loop=%lu lmax=%lu slp=%lu smax=%lu lcnt=%lu",
                     (unsigned long)(g_pf_loop_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_loop_max),
                     (unsigned long)(g_pf_sleep_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_sleep_max),
                     (unsigned long)g_pf_loop_n);

        k2 = Fwd_Add(out, k2, " tcp=%lu tmax=%lu tn=%lu rx=%lu rxmax=%lu cmd=%lu cmax=%lu",
                     (unsigned long)(g_pf_tcp_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_tcp_max),
                     (unsigned long)g_pf_tcp_n,
                     (unsigned long)g_pf_tcp_rx,
                     (unsigned long)g_pf_tcp_rx_max,
                     (unsigned long)g_pf_cmd_n,
                     (unsigned long)g_pf_poll_cmd_max);

        k2 = Fwd_Add(out, k2, " fwd=%lu fmax=%lu fn=%lu fcw=%lu fcmax=%lu fcn=%lu",
                     (unsigned long)(g_pf_fwd_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_fwd_max),
                     (unsigned long)g_pf_fwd_n,
                     (unsigned long)(g_pf_fcw_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_fcw_max),
                     (unsigned long)g_pf_fcw_n);

        k2 = Fwd_Add(out, k2, " ss=%lu smax=%lu sn=%lu sf=%lu",
                     (unsigned long)(g_pf_ss_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_ss_max),
                     (unsigned long)g_pf_ss_n,
                     (unsigned long)g_pf_ss_fail);

        k2 = Fwd_Add(out, k2, " send=%lu sendmax=%lu mb=%lu mbms=%lu",
                     (unsigned long)(g_pf_send_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_send_max),
                     (unsigned long)g_pf_mb_retry,
                     (unsigned long)(g_pf_mb_cyc / div));

        k2 = Fwd_Add(out, k2, " rec=%lu recmax=%lu recn=%lu",
                     (unsigned long)(g_pf_rec_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_rec_max),
                     (unsigned long)g_pf_rec_n);

        k2 = Fwd_Add(out, k2, " gap=%lu gapmax=%lu gapn=%lu",
                     (unsigned long)(g_pf_gap_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_gap_max),
                     (unsigned long)g_pf_gap_n);

        k2 = Fwd_Add(out, k2, " blk=%lu blkmax=%lu blkn=%lu\r\n",
                     (unsigned long)(g_pf_blk_cyc / div),
                     (unsigned long)Prof_CycToUs(g_pf_blk_max),
                     (unsigned long)g_pf_blk_n);

        return k2;
    }
    /* ---- QTS <页>：主循环分段计时（2026-11-30 加）
     *
     * ★ 做什么
     *   QTS     第 0 页：槽 0~5
     *   QTS 1   第 1 页：槽 6~11
     *   QTS 2   第 2 页：槽 12~13，外加 loop / slp / 圈数汇总
     *   每个槽写成 名字=总毫秒/最大微秒/次数
     *
     * ★ 为什么分页
     *   FWD_TX_MAX 只有 400，14 个槽一行装不下。截断的计数比没有更糟：
     *   看着有数，其实是半句话。三页各自都在 200 字符以内。
     *
     * ★ 影响什么
     *   只读，不改任何状态，所以不设 AUTH 门槛。
     *   读之前关中断拷一份快照：64 位累加被主循环写到一半时会读出乱数。
     *
     * ★ 怎么验证
     *   QTR 清零后空转 30 秒，三页的"总毫秒/圈数"加起来应接近 QT 的 loop 均值；
     *   单看某一页时，次数明显小于圈数的槽（如 up）说明它只是偶尔跑。
     */
    if ((n >= 3u) && (s[0] == 'Q') && (s[1] == 'T') && (s[2] == 'S'))
    {
        uint32_t div = ((g_pf_mhz != 0u) ? g_pf_mhz : 168u) * 1000u;
        uint16_t k2  = 0u;
        uint8_t  page = 0u;
        uint8_t  first;
        uint8_t  last;
        uint8_t  i;
        /* ★ 快照放静态区不放栈上：14 个槽 224 字节，主循环任务栈本来就紧
         * · 命令通道是单线程处理的，不存在重入
         */
        static uint64_t cyc[PF_S_NUM];
        static uint32_t mx[PF_S_NUM];
        static uint32_t cnt[PF_S_NUM];
        uint64_t loop_cyc;
        uint64_t slp_cyc;
        uint32_t loop_n;
        uint32_t fs_busy;

        if (n >= 5u)
        {
            page = (uint8_t)(s[4] - '0');
        }
        if (page > 2u)
        {
            page = 2u;
        }

        __disable_irq();
        for (i = 0u; i < (uint8_t)PF_S_NUM; i++)
        {
            cyc[i] = g_pf_seg_cyc[i];
            mx[i]  = g_pf_seg_max[i];
            cnt[i] = g_pf_seg_n[i];
        }
        loop_cyc = g_pf_loop_cyc;
        slp_cyc  = g_pf_sleep_cyc;
        loop_n   = g_pf_loop_n;
        fs_busy  = g_fs_busy;
        __enable_irq();

        first = (uint8_t)(page * 6u);
        last  = (uint8_t)(((uint16_t)first + 6u > (uint16_t)PF_S_NUM)
                          ? (uint8_t)PF_S_NUM : (uint8_t)(first + 6u));

        k2 = Fwd_Add(out, k2, "QTS p=%u", (unsigned)page);

        for (i = first; i < last; i++)
        {
            k2 = Fwd_Add(out, k2, " %s=%lu/%lu/%lu",
                         g_pf_seg_name[i],
                         (unsigned long)(cyc[i] / div),
                         (unsigned long)Prof_CycToUs(mx[i]),
                         (unsigned long)cnt[i]);
        }

        if (page == 2u)
        {
            k2 = Fwd_Add(out, k2, " loop=%lu lmax=%lu slp=%lu lcnt=%lu fsb=%lu",
                         (unsigned long)(loop_cyc / div),
                         (unsigned long)Prof_CycToUs(g_pf_loop_max),
                         (unsigned long)(slp_cyc / div),
                         (unsigned long)loop_n,
                         (unsigned long)fs_busy);
        }

        k2 = Fwd_Add(out, k2, "\r\n");

        return k2;
    }    /* ---- CAPN：抓到了几帧 ---- */
    if ((n == 4u) && (s[0] == 'C') && (s[1] == 'A') && (s[2] == 'P') && (s[3] == 'N'))
    {
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX, "N %lu\r\n",
                         (unsigned long)g_can_cap_cnt);

        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- CANST：双通道发送健康（2026-11-30 加，只读）
     *
     * ★ 做什么
     *   CANST     回一行：每路的 UP/DOWN、装邮箱成功/失败、连续失败、
     *             因 DOWN 跳过的帧数、探活次数和距上次探活的秒数；
     *             末尾是后备队列占用与两路的 TEC（发送错误计数器）。
     *   CANST R   调试用：把 DOWN 的通道强制标回 UP 并立刻探活一次。
     *
     * ★ 为什么另开一条命令
     *   Q 的格式有上位机在解析，而且 Q 已经约 150 字符；CAN2 空总线这件事
     *   需要"跳过多少帧"和"探活过几次"两组数，塞不进 Q。
     *
     * ★ 影响什么
     *   CANST 只读；CANST R 会改内存里的健康状态，需要 AUTH，不改硬件配置。
     *   回包约 170 字符，远小于 FWD_TX_MAX = 400。
     *
     * ★ 怎么验证
     *   CAN2 空总线时 CANST 应回 c2=DOWN，dd 每秒涨约 70；
     *   CANST R 之后 c2 先变 UP，几十毫秒内又回 DOWN。
     */
    if ((n == 5u) && (s[0] == 'C') && (s[1] == 'A') && (s[2] == 'N') &&
        (s[3] == 'S') && (s[4] == 'T'))
    {
        return CanGw_FormatStatus((char *)out, (uint16_t)FWD_TX_MAX);
    }

    if ((n == 7u) && (s[0] == 'C') && (s[1] == 'A') && (s[2] == 'N') &&
        (s[3] == 'S') && (s[4] == 'T') && (s[5] == ' ') && (s[6] == 'R'))
    {
        uint8_t r1;
        uint8_t r2;
        int     m;

        if (s_authed == 0u)
        {
            g_fwd_auth_fail++;
            m = snprintf((char *)out, (size_t)FWD_TX_MAX, "AUTH REQUIRED\r\n");
            return (m > 0) ? (uint16_t)m : 0u;
        }

        r1 = CanGw_DebugForceUp(0u);
        r2 = CanGw_DebugForceUp(1u);

        m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                     "CANST RESET c1=UP probe=%s c2=UP probe=%s\r\n",
                     (r1 == 1u) ? "OK" : ((r1 == 0xFFu) ? "BAD" : ((r1 == 2u) ? "SKIP" : "FAIL")),
                     (r2 == 1u) ? "OK" : ((r2 == 0xFFu) ? "BAD" : ((r2 == 2u) ? "SKIP" : "FAIL")));
        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- DISC：UDP 5002 发现应答状态（2026-11-30 加，只读）
     *
     * ★ 做什么
     *   回一行：socket 号/状态/端口、合法查询数、应答数、坏包数、
     *   限速丢弃数、socket 重开成功/失败数。
     *
     * ★ 为什么另开一条命令
     *   Q 的格式有上位机在解析，不能加字段；发现应答的计数要能单独观察。
     *
     * ★ 影响什么
     *   只读静态计数器和 Sn_SR，不改任何状态，不需要 AUTH。
     *
     * ★ 怎么验证
     *   正常时 sr=34，req/ok 同步涨；发 GW? 2 后 bad 涨而 ok 不涨。
     */
    if ((n == 4u) && (s[0] == 'D') && (s[1] == 'I') && (s[2] == 'S') &&
        (s[3] == 'C'))
    {
        int m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "DISC sn=%u sr=%u port=%u req=%lu ok=%lu bad=%lu "
                         "drop=%lu rc=%lu rf=%lu\r\n",
                         (unsigned)DISC_SN, (unsigned)getSn_SR(DISC_SN),
                         (unsigned)DISC_PORT,
                         (unsigned long)s_disc_req, (unsigned long)s_disc_ok,
                         (unsigned long)s_disc_bad, (unsigned long)s_disc_drop,
                         (unsigned long)s_disc_reopen_ok,
                         (unsigned long)s_disc_reopen_fail);

        return (m > 0) ? (uint16_t)m : 0u;
    }
    /* ---- DEV：设备表（2026-11-28 加）
     *
     * ★ 做什么
     *   DEV         回 "DEVN <槽位总数> <已占数>"
     *   DEV <n>     回一行某槽的详情，n 从 0 起，越界回 "DEV BAD"
     *
     * ★ 为什么需要
     *   设备表 g_gwdev 只在 RAM 里，原先只有 ST-Link 能读。
     *   网关上位机要显示"接入了什么设备"，没有这条命令就是瞎的。
     *
     * ★ 影响什么
     *   只读，不改任何状态，所以不设 AUTH 门槛。回包最坏约 75 字符。
     *
     * ★ 怎么验证
     *   telnet 到 5000 敲 DEV 应回 DEVN 4 2，再敲 DEV 0 看到 RECORDER。
     *
     * 2026-11-30 加末尾 mm= 字段：第三方设备（ToF）的最新读数，CAN 设备恒为 0。
     *   ToF 那一行的 id_lo/id_hi 会打印成 32767，那是 GW_DEV_NO_CAN_ID，
     *   表示这台设备不在 CAN 总线上，别当成真实 ID。 */
    if ((n >= 3u) && (s[0] == 'D') && (s[1] == 'E') && (s[2] == 'V')
        && ((n == 3u) || (s[3] == ' ')))
    {
        int m;

        if (n == 3u)
        {
            m = snprintf((char *)out, (size_t)FWD_TX_MAX, "DEVN %u %u\r\n",
                         (unsigned)GW_DEV_MAX, (unsigned)GwDev_Count());
            return (m > 0) ? (uint16_t)m : 0u;
        }

        {
            uint16_t pos = 3u;
            uint32_t v   = 0u;

            if ((Fwd_DecVal(s, n, &pos, &v) == 0u) || (v >= (uint32_t)GW_DEV_MAX))
            {
                g_fwd_bad_cmd++;
                m = snprintf((char *)out, (size_t)FWD_TX_MAX, "DEV BAD\r\n");
                return (m > 0) ? (uint16_t)m : 0u;
            }

            {
                const GwDev_t *d = &g_gwdev[v];
                char    name[13];
                uint8_t j;

                if (d->used == 0u)
                {
                    m = snprintf((char *)out, (size_t)FWD_TX_MAX, "DEV %u EMPTY\r\n",
                                 (unsigned)v);
                    return (m > 0) ? (uint16_t)m : 0u;
                }

                /* 名字里的空格换成下划线，上位机按空格切字段 */
                for (j = 0u; (j < 12u) && (d->name[j] != '\0'); j++)
                {
                    name[j] = (d->name[j] == ' ') ? '_' : d->name[j];
                }
                name[j] = '\0';

                m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                             "DEV %u %s %s %u %u %u %u %lu %lu %lu %u %02X mm=%u\r\n",
                             (unsigned)v, name,
                             (d->state == GW_DEV_ONLINE) ? "ONL" : "LST",
                             (unsigned)d->type, (unsigned)d->dev_class,
                             (unsigned)d->id_lo, (unsigned)d->id_hi,
                             (unsigned long)d->frame_cnt,
                             (unsigned long)d->unit_cnt,
                             (unsigned long)d->rate_x10,
                             (unsigned)d->has_info,
                             (unsigned)d->caps_bits,
                             (unsigned)d->value);
                return (m > 0) ? (uint16_t)m : 0u;
            }
        }
    }

    /* ---- CAPQ：读回抓帧槽 ---- */
    if ((n == 4u) && (s[0] == 'C') && (s[1] == 'A') && (s[2] == 'P') && (s[3] == 'Q'))
    {
        int m;

        if (g_can_cap_hit == 0u)
        {
            out[0] = 'N'; out[1] = 'O'; out[2] = 'N'; out[3] = 'E';
            out[4] = '\r'; out[5] = '\n';
            return 6u;
        }

        m = snprintf((char *)out, (size_t)FWD_TX_MAX, "RX %03X ", (unsigned)g_can_cap_id);
        if (m <= 0)
        {
            return 0u;
        }

        for (k = 0u; (k < (uint16_t)g_can_cap_dlc) && (k < 8u) && ((m + 3) < (int)FWD_TX_MAX);
             k++)
        {
            m += snprintf((char *)out + m, (size_t)(FWD_TX_MAX - (uint16_t)m),
                          "%02X ", (unsigned)g_can_cap_data[k]);
        }

        out[m] = '\r';
        out[m + 1] = '\n';

        return (uint16_t)(m + 2);
    }

    /* ---- CAP <ID>：布置抓帧 ---- */
    if ((n > 4u) && (s[0] == 'C') && (s[1] == 'A') && (s[2] == 'P') && (s[3] == ' '))
    {
        uint16_t cid = 0u;
        int      m;

        i = 4u;
        while ((i < n) && (s[i] == ' '))
        {
            i++;
        }

        for (k = 0u; k < 3u; k++)
        {
            int8_t v = (i < n) ? Fwd_HexVal(s[i]) : (int8_t)-1;

            if (v < 0)
            {
                g_fwd_bad_cmd++;
                return 0u;
            }
            cid = (uint16_t)((cid << 4) | (uint16_t)v);
            i++;
        }

        /* ★ 先清 hit 再改 ID：反过来会有一个瞬间"新 ID + 旧 hit"被别人读到
         *
         * ★ 2026-11-28 修：这三行光有顺序还不够，必须关中断
         *   接收中断里 CanGw_Decode 也在读写这几个量。若在这三行之间来一帧，
         *   中断会拿【旧 ID】比对并在新槽里置 hit，于是 CAPQ 报出来的是
         *   "新 ID + 旧帧数据"。网关上位机实测见过一次：切到 0x1A1 之后
         *   首帧像 0x101 的数据，且没有节点心跳字节 4E 32。
         *   关中断只有几条指令，比丢一帧便宜得多。 */
        __disable_irq();
        g_can_cap_hit = 0u;
        g_can_cap_cnt = 0u;
        g_can_cap_id  = cid;
        __enable_irq();

        m = snprintf((char *)out, (size_t)FWD_TX_MAX, "CAP %03X\r\n", (unsigned)cid);

        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- CAN <ID> <DATA> ---- */
    if ((n > 6u) && (s[0] == 'C') && (s[1] == 'A') && (s[2] == 'N') && (s[3] == ' '))
    {
        uint16_t id = 0u;
        uint8_t  d[8];
        uint8_t  dl = 0u;
        int8_t   hi;
        int8_t   lo;
        int      mm;

        /* ★ 2026-11-24 加：发帧是写操作，必须先认证
         * · 读命令（PING / Q / CAP / CAPQ / CAPN）不设门槛，方便只做监控的客户端
         * · 拒绝时回一行而不是静默丢弃：让 PC 立刻分清"没认证"和"设备没响应" */
        if (s_authed == 0u)
        {
            g_fwd_auth_fail++;
            mm = snprintf((char *)out, (size_t)FWD_TX_MAX, "AUTH REQUIRED\r\n");
            return (mm > 0) ? (uint16_t)mm : 0u;
        }

        i = 4u;
        while ((i < n) && (s[i] == ' '))
        {
            i++;
        }

        /* ID 固定 3 位十六进制，正好覆盖 11 位标准帧的全部取值 */
        for (k = 0u; k < 3u; k++)
        {
            int8_t v = (i < n) ? Fwd_HexVal(s[i]) : (int8_t)-1;

            if (v < 0)
            {
                g_fwd_bad_cmd++;
                return 0u;
            }
            id = (uint16_t)((id << 4) | (uint16_t)v);
            i++;
        }

        while ((i < n) && (s[i] == ' '))
        {
            i++;
        }

        /* 数据每两个字符一个字节，最多 8 字节；不够偶数就按解析失败算 */
        while ((i + 1u < n) && (dl < 8u))
        {
            hi = Fwd_HexVal(s[i]);
            lo = Fwd_HexVal(s[i + 1u]);
            if ((hi < 0) || (lo < 0))
            {
                break;
            }
            d[dl] = (uint8_t)(((uint8_t)hi << 4) | (uint8_t)lo);
            dl++;
            i += 2u;
        }

        if (dl == 0u)
        {
            g_fwd_bad_cmd++;
            return 0u;
        }

        /* ★ 2026-11-23：改走 CanGw_FwdIsoTp，多帧报文内部会等对端流控帧
         *   · 首帧和连续帧不再一口气推下去，F103 的 3 级接收 FIFO 才不会被冲爆
         *   · 单帧没有流控，行为和原来完全一样
         *
         * ★ 邮箱满就等一下再试，最多 3 次
         *   · F407 只有 3 个发送邮箱，而总线上一帧要约 250 us 才发完
         *   · 电脑一次 TCP 段塞来 4 条命令时，第 4 条会撞上"邮箱还没排空"
         *   · 每等 1 ms 足够排空一个邮箱，3 次之后还算失败就是真堵了
         *   · 代价：最坏阻塞主循环 3 ms，只影响这个测试通道，不影响周期任务 */
        {
            uint8_t  try_n;
            uint32_t t_can = PROF_NOW();

            for (try_n = 0u; try_n < 3u; try_n++)
            {
                uint32_t tb = PROF_NOW();

                /* 2026-11-28：装邮箱之前先等三个邮箱都空，保证同 ID 帧按序上总线
                 * 为什么要等全空：见 Fwd_WaitBusIdle 的注释，不等会出现 1,2,4,...,3
                 * 影响什么：每帧付 250 us 的总线时间，上界 1 ms，比原来的 HAL_Delay(1u) 还小
                 * 怎么验证：PCAN 抓 20 条突发，序号应严格递增；记录仪不再 why=7 */
                (void)Fwd_WaitBusIdle();

                tb = PROF_NOW() - tb;
                g_pf_mb_cyc += (uint64_t)tb;
                if (tb > g_pf_mb_max)
                {
                    g_pf_mb_max = tb;
                }

                if (CanGw_FwdIsoTp(id, d, dl) == HAL_OK)
                {
                    g_fwd_can_ok++;
                    break;
                }

                g_pf_mb_retry++;
            }

            t_can = PROF_NOW() - t_can;
            g_pf_send_cyc += (uint64_t)t_can;
            if (t_can > g_pf_send_max)
            {
                g_pf_send_max = t_can;
            }

            if (try_n >= 3u)
            {
                g_fwd_can_drop++;
            }
        }

        return 0u;
    }

    /* ---- AQ：故障告警状态（2026-11-24 加） ---- */
    if ((n == 2u) && (s[0] == 'A') && (s[1] == 'Q'))
    {
        /* AQ 也快照一份：ch/reason/count 三个字段由中断分开更新，同理 */
        CanGwAlarm_t a;
        CanGwData_t  cd;
        int m;

        __disable_irq();
        a  = *CanGw_GetAlarm();
        cd = *CanGw_GetData();
        __enable_irq();

        m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                     "AQ ch=%u rsn=%u cnt=%u total=%lu lv=%u ok=%u bad=%lu\r\n",
                     (unsigned)a.ch, (unsigned)a.reason,
                     (unsigned)a.count, (unsigned long)a.total,
                     (unsigned)cd.proto_ver, (unsigned)cd.layout_ok,
                     (unsigned long)cd.layout_bad);

        return (m > 0) ? (uint16_t)m : 0u;
    }
    /* ---- CQ：命令通道状态（2026-11-24 加） ---- */
    if ((n == 2u) && (s[0] == 'C') && (s[1] == 'Q'))
    {
        /* ★ 2026-11-24 审计修：先关中断拷一份快照，再格式化
         * · ack_cnt 是 32 位、读它原子；但 ack_code/ack_result 是两个独立 8 位，
         *   中断在几次读之间更新，就会出现"ack_cnt 已是新的、res 还是上一条的"
         * · 脚本靠这个组合判断执行结果，读到错配的 res 会误判成功/失败
         * · 拷一份只有十几个字节、几条指令，代价可忽略 */
        CanGwCmd_t snap;
        int m;

        __disable_irq();
        snap = *CanGw_GetCmd();
        __enable_irq();

        m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                     "CQ cmd=%u ack=%u res=%u n=%lu m=%lu\r\n",
                     (unsigned)snap.last_cmd, (unsigned)snap.ack_code,
                     (unsigned)snap.ack_result,
                     (unsigned long)snap.cmd_cnt,
                     (unsigned long)snap.ack_cnt);

        return (m > 0) ? (uint16_t)m : 0u;
    }

    /* ---- CMD <2位hex>：往 0x201 下发一条命令 ---- */
    if ((n >= 6u) && (s[0] == 'C') && (s[1] == 'M') && (s[2] == 'D') && (s[3] == ' '))
    {
        uint8_t cmd;
        int8_t  vh;
        int8_t  vl;
        int     m;

        /* 下发命令会动到现场设备，和 CAN 命令一样要求先认证 */
        if (s_authed == 0u)
        {
            g_fwd_auth_fail++;
            m = snprintf((char *)out, (size_t)FWD_TX_MAX, "AUTH REQUIRED\r\n");
            return (m > 0) ? (uint16_t)m : 0u;
        }

        vh = Fwd_HexVal(s[4]);
        vl = Fwd_HexVal(s[5]);

        if ((vh < 0) || (vl < 0))
        {
            g_fwd_bad_cmd++;
            return 0u;
        }

        cmd = (uint8_t)(((uint8_t)vh << 4) | (uint8_t)vl);

        if (CanGw_SendCmd(cmd, 0u, 0u) != HAL_OK)
        {
            g_fwd_can_drop++;
            return 0u;
        }

        /* 成功不回包，和 CAN 命令保持一致；要结果就去读 CQ */
        return 0u;
    }

    /* ---- TIME：看或设网关自己的 RTC（2026-11-28 加）
     *
     * ★ 做什么
     *   TIME            回报 Unix 秒、时钟源、校准次数、信任来源
     *   TIME <unix>     把网关的钟拨到这个值，并把来源记成 PC
     *
     * ★ 为什么需要
     *   网关自己有个 LSE 的 RTC，但一直没人给它对过时，只能抄记录仪
     *   那个漂 62 ppm 的钟。有了这条命令，PC 可以越过记录仪直接喂时间，
     *   网关再往下发给记录仪，时间链条变成单向的，不会再互相覆盖。
     *
     * ★ 影响什么
     *   写时间要动备份域，几十微秒，并顺手往 CAN 发一帧 0x0A0。
     *   只读那一种不改任何状态，所以不设 AUTH 门槛；写必须 AUTH。
     *
     * ★ 怎么验证
     *   AUTH 之后发 TIME 1764300000，再发一次 TIME 看 unix 是否对得上；
     *   trust 应变成 1，cnt 加一。 */
    if ((n >= 4u) && (s[0] == 'T') && (s[1] == 'I') && (s[2] == 'M') && (s[3] == 'E')
        && ((n == 4u) || (s[4] == ' ')))
    {
        int m;

        if (n == 4u)
        {
            /* rec= 是记录仪在它自己的 0x102 帧里报上来的 unix 秒。
             * 为什么要带上：一条命令就能同时看到两边的钟，
             * 验证"网关发给记录仪的时间到底落地没有"不用拆机接探针。
             * rec=0 表示还没收到过有效的 0x102。 */
            m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "TIME unix=%lu src=%u cnt=%lu trust=%u rec=%lu\r\n",
                         (unsigned long)Rtc_GetUnix(),
                         (unsigned)g_rtc_src,
                         (unsigned long)g_rtc_set_cnt,
                         (unsigned)g_rtc_trust,
                         (unsigned long)CanGw_GetData()->rtc);
            return (m > 0) ? (uint16_t)m : 0u;
        }

        if (s_authed == 0u)
        {
            g_fwd_auth_fail++;
            m = snprintf((char *)out, (size_t)FWD_TX_MAX, "AUTH REQUIRED\r\n");
            return (m > 0) ? (uint16_t)m : 0u;
        }

        {
            uint16_t pos = 4u;
            uint32_t ts  = 0u;

            /* 1600000000 是 2020-09-13。比它早的一律当成解析出错，
             * 免得把 2026 写成 2026 之后被记成 1970 附近 */
            if ((Fwd_DecVal(s, n, &pos, &ts) == 0u) || (ts < 1600000000u))
            {
                g_fwd_bad_cmd++;
                m = snprintf((char *)out, (size_t)FWD_TX_MAX, "TIME BAD\r\n");
                return (m > 0) ? (uint16_t)m : 0u;
            }

            Rtc_SetUnixFrom(ts, CAN_GW_TS_SRC_PC);   /* 写钟并置信任标志 */
            (void)CanGw_TimeSyncPush();              /* 立刻转发，不等 5 分钟周期 */

            m = snprintf((char *)out, (size_t)FWD_TX_MAX,
                         "TIME OK unix=%lu trust=%u\r\n",
                         (unsigned long)Rtc_GetUnix(),
                         (unsigned)g_rtc_trust);
            return (m > 0) ? (uint16_t)m : 0u;
        }
    }

    g_fwd_bad_cmd++;
    return 0u;
}

/*==============================================================================
 *  ★ 把收到的字节喂进行缓冲，遇到 \n 就执行
 *
 *  ★ 为什么按字节走而不是按行切：
 *    TCP 是字节流，一条命令可能被拆成两次 recv，也可能一次来了好几条。
 *    按字节攒到 \n 才执行，两种情况都对。
 *============================================================================*/
static void Fwd_Feed(const uint8_t *p, int32_t n)
{
    int32_t i;

    for (i = 0; i < n; i++)
    {
        char c = (char)p[i];

        if (c == '\n')
        {
            uint16_t olen = Fwd_Exec(s_line, s_line_len, s_tx);

            s_line_len = 0u;

            if (olen > 0u)
            {
                int32_t sret = send(TCP_SN, s_tx, olen);

                if (sret > 0)
                {
                    g_tcp_tx_bytes += (uint32_t)olen;
                    s_tcpd_sok++;
                    if ((uint32_t)sret < (uint32_t)olen)
                    {
                        s_tcpd_spart++;
                    }
                }
                else
                {
                    s_tcpd_sfl++;
                }
            }
        }
        else if (s_line_len < (FWD_LINE_MAX - 1u))
        {
            s_line[s_line_len] = c;
            s_line_len++;
        }
        else
        {
            /* 太长：丢掉整行，等下一条 \n 重新开始
             * 不清空的话后面所有字节都会被当成这一行的一部分，越错越远 */
            s_line_len = 0u;
            g_fwd_bad_cmd++;
        }
    }
}

void Net_TcpPoll(void)
{
    static uint32_t s_last_poll   = 0u;
    static uint8_t  s_closed_cnt  = 0u;
    static uint32_t s_closed_tick = 0u;
    static uint32_t s_listen_tick = 0u;

    uint8_t  sr;
    uint8_t  ir;
    uint16_t len;
    int32_t  ret;

    uint32_t s_prof_t0;
    uint32_t s_prof_cmd0;

    /* ★ 限速到 2 ms 一次
     *   · 全速轮询时 SPI 事务约 45k 次/秒，芯片命令仲裁被压得很紧
     *   · 收紧之后单次读 Sn_SR 返回 SOCK_CLOSED 的假读明显减少 */
    if ((HAL_GetTick() - s_last_poll) < 2u)
    {
        return;
    }
    s_last_poll = HAL_GetTick();

    /* 探针：从这里开始算一次网络轮询的耗时，命令条数也取个基准 */
    s_prof_t0   = PROF_NOW();
    s_prof_cmd0 = g_pf_cmd_n;

    sr = Net_ReadSr();

    /* 状态变化就记一条黑匣子（0xFF 是上电初值，第一次必定记 LISTEN） */
    if (sr != s_tr_last_sr)
    {
        Tcpd_Trace(sr, getSn_IR(TCP_SN), 1u);
    }

    switch (sr)
    {
    case SOCK_ESTABLISHED:
        s_closed_cnt = 0u;
        s_tcpd_es++;

        ir = Tcpd_SampleIr(sr);
        if ((ir & Sn_IR_CON) != 0u)
        {
            setSn_IR(TCP_SN, Sn_IR_CON);
            g_tcp_conn_cnt++;
            g_tcp_connected = 1u;
            s_authed = 0u;              /* 新连接必须重新认证 */
            s_line_len = 0u;
            printf("[TCP] connect #%lu\r\n", (unsigned long)g_tcp_conn_cnt);
        }

        len = getSn_RX_RSR(TCP_SN);
        if (len > s_tcpd_rsm)
        {
            s_tcpd_rsm = len;
        }
        if (len > 0u)
        {
            if (len > TCP_BUF_SZ)
            {
                len = TCP_BUF_SZ;
            }

            ret = recv(TCP_SN, s_buf, (uint16_t)len);
            if (ret > 0)
            {
                g_tcp_rx_bytes += (uint32_t)ret;

                /* 探针：一轮从 socket 读出多少字节，最大值单独留
                 * 一块 256 字节的报文在线上约 962 字节，看看是不是一次读完 */
                g_pf_tcp_rx += (uint32_t)ret;
                if ((uint32_t)ret > g_pf_tcp_rx_max)
                {
                    g_pf_tcp_rx_max = (uint32_t)ret;
                }

                Fwd_Feed(s_buf, ret);
            }
        }
        break;

    case SOCK_CLOSE_WAIT:
        s_closed_cnt = 0u;
        s_tcpd_cw++;
        (void)Tcpd_SampleIr(sr);
        g_tcp_connected = 0u;
        s_line_len = 0u;

        /* ★ 用有界的 close()，不用 disconnect()
         *   · ioLibrary 的 disconnect() 内部是无超时的死等循环
         *   · 客户端异常断开时会全速刷 SPI，把整片 W5500 一起压垮
         *   · 现象是 MCU 还活着但两个 socket 同时不响应，只能复位 */
        s_tcpd_ocl++;
        (void)close(TCP_SN);
        break;

    case SOCK_CLOSED:
        s_tcpd_cl++;
        /* ★ 要求连续 5 次读到 CLOSED 且跨度不少于 20 ms 才重开
         *   · 单次假读会让 socket() 内部的 close() 关掉一条活着的 LISTEN */
        if (s_closed_cnt == 0u)
        {
            s_closed_tick = HAL_GetTick();
        }
        s_closed_cnt++;

        if ((s_closed_cnt >= 5u) && ((HAL_GetTick() - s_closed_tick) >= 20u))
        {
            s_closed_cnt = 0u;
            g_tcp_connected = 0u;
            s_line_len = 0u;

            if (socket(TCP_SN, Sn_MR_TCP, NET_TCP_CMD_PORT, 0u) == (int8_t)TCP_SN)
            {
                if (listen(TCP_SN) == SOCK_OK)
                {
                    s_tcpd_rop++;
                    W5500_ReportSockOk();
                }
                else
                {
                    W5500_ReportSockFail();
                }
                printf("[TCP] reopened SR=0x%02X\r\n", (unsigned)Net_ReadSr());
            }
            else
            {
                W5500_ReportSockFail();
            }
        }
        break;

    case SOCK_INIT:
        s_closed_cnt = 0u;
        s_tcpd_in++;
        /* 已经打开但还没进监听：最多每 100 ms 重试一次 LISTEN */
        if ((HAL_GetTick() - s_listen_tick) >= 100u)
        {
            s_listen_tick = HAL_GetTick();
            (void)listen(TCP_SN);
        }
        break;

    case SOCK_LISTEN:
        s_tcpd_ls++;
        s_closed_cnt = 0u;
        /* LISTEN 是正常空闲态：只计数，不碰命令寄存器
         * 在这里碰命令寄存器正是当初把 LISTEN 搞坏的原因 */
        break;

    default:
        s_tcpd_ot++;
        s_tcpd_last_other = sr;
        s_closed_cnt = 0u;
        /* 其它过渡态（TIME_WAIT / LAST_ACK / CLOSING / SYNRECV 等）：
         * 只记账，不碰命令寄存器 */
        break;
    }

    /* 探针收尾（2026-11-28 加）
     * · 量这一轮总共花了多少周期，以及一轮里最多处理了几条命令
     * · 一轮处理多条命令是好事，说明整批转发在一轮里跑完，没有跨轮等待
     */
    {
        uint32_t dt = PROF_NOW() - s_prof_t0;
        uint32_t dc = g_pf_cmd_n - s_prof_cmd0;

        /* QTR 可能刚好落在这一轮里：计数被清零后再减基准会绕回 42 亿，
         * 所以基准变大时就当这一轮没执行命令，免得 QT 里出现假数字 */
        if (g_pf_cmd_n < s_prof_cmd0)
        {
            dc = 0u;
        }

        g_pf_tcp_cyc += (uint64_t)dt;
        if (dt > g_pf_tcp_max)
        {
            g_pf_tcp_max = dt;
        }

        g_pf_tcp_n++;

        if (dc > g_pf_poll_cmd_max)
        {
            g_pf_poll_cmd_max = dc;
        }
    }

    /* 自愈检测放在探针之后：恢复会阻塞 1~2 s，不该算进主循环耗时统计 */
    W5500_HealthPoll();

    /* WDRST：等 start 的回包发出去之后再执行恢复（每圈 2 ms，5 圈约 10 ms） */
    if (s_wdrst_wait > 0u)
    {
        s_wdrst_wait--;
        if (s_wdrst_wait == 0u)
        {
            (void)W5500_Recover();
        }
    }
}

/*==============================================================================
 *  ★ 2026-11-22 的临时自测：手工走一遍 close / socket / listen，逐次打状态
 *  ★ 目的：确认 socket() / listen() 本身有没有问题
 *  ★ 现在没有调用者，保留是为了下次怀疑 socket 层时能直接拿来用
 *============================================================================*/
void Net_TcpSelfTest(void)
{
    int8_t  r;
    uint8_t i;

    printf("[ST] ---- start ----\r\n");

    close(0u);
    HAL_Delay(20u);

    r = socket(0u, Sn_MR_TCP, NET_TCP_CMD_PORT, 0u);
    printf("[ST] socket() = %d\r\n", (int)r);

    for (i = 0u; i < 8u; i++)
    {
        HAL_Delay(10u);
        printf("[ST] SR=0x%02X MR=0x%02X CR=0x%02X\r\n",
               (unsigned)getSn_SR(0u), (unsigned)getSn_MR(0u), (unsigned)getSn_CR(0u));
    }

    r = listen(0u);
    printf("[ST] listen() = %d\r\n", (int)r);

    for (i = 0u; i < 8u; i++)
    {
        HAL_Delay(10u);
        printf("[ST] SR=0x%02X\r\n", (unsigned)getSn_SR(0u));
    }

    printf("[ST] ---- end ----\r\n");
}
