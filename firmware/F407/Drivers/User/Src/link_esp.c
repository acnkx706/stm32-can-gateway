/*==============================================================================
 *  link_esp.c  F407 与 ESP32 之间的双 UART 链路驱动
 *
 *  ★ 做了什么
 *    · Link_Init 开 USART6 / USART2 与 GPIO 时钟，配 PC6/PC7、PA2/PA3 四个复用脚
 *    · Link_Poll 每次只推进一帧：发一帧、收一帧、判帧、记账
 *    · Link_SetBaud 先在控制面拿到对端 OK，再改本地数据面速率
 *
 *  ★ 为什么自己配引脚
 *    HAL_UART_MspInit 在 usart.c 里只有 USART1 一个分支，加分支要动共用文件。
 *    这里自己开时钟配脚，HAL_UART_Init 回调 MspInit 时没有匹配分支就空转，不影响现有功能。
 *
 *  ★ 影响什么
 *    · 占用 PC6、PC7、PA2、PA3 四个脚和 USART6、USART2 两个外设
 *    · 自测跑动时 Link_Poll 单次最多阻塞约 LINK_FRAME_TIMEOUT_MS（20 ms）
 *
 *  ★ 怎么验证
 *    · 编译 0 Error，本文件不产生新警告
 *    · 上电串口应打印 [LINK] init ok, data=115200 ctrl=115200
 *    · 对端就绪后 Link_StartSelfTest(200)，跑完 frames_ok 应等于 frames_planned
 *    · 拔掉 PC7 应看到 frames_lost 上涨、frames_ok 不涨
 *============================================================================*/

/*==============================================================================
 *  ★ 数据面接收实现，三代并存
 *
 *  做什么：用一个编译期宏选接收路径，三套代码都在本文件里，只编译其中一套。
 *    · 0 = 轮询数据寄存器，第一代，2026-11-29 版本，留作对比基线
 *    · 1 = 字节中断 + 256 字节环，第二代（2026-11-30 之前是默认）
 *    · 2 = DMA 循环接收，消费者自己读 NDTR 算进度，第三代
 *      （2026-11-30 修正：容量 512→4096、进度不再依赖 IDLE、drop 改累计字节数）
 *
 *  为什么 2026-11-30 把默认从 1 改成 2：带负载对照（LVGL 刷屏 + SD 落盘 +
 *    CAN 有流量 + ESP32 链路自检同时进行，每档每模式 1000 帧）的结果是：
 *    · MODE=1：115200 / 921600 各 1000/1000；2 M 跑到 3.3 s 时看门狗复位
 *      （BKP 的 rst=PIN+IWDG，boot 118→119，复位后 LNK sent=0）
 *    · MODE=2：四档全部 1000/1000，bad=lost=ore=drop=0，4 M 下 rmax=362 us
 *    判据是先写死的："MODE=1 负载下出问题而 MODE=2 全零就切 2"，所以切了。
 *
 *  影响什么：只影响数据面 USART6 接收，控制面 USART2 三代都仍走轮询。
 *    三代共用 link_rx_arm / link_rx_flush / link_rx_fetch 三个入口，
 *    ore / drop 两个诊断字段也由三代各自维护。
 *
 *  怎么验证：改这一行重新编译，LNK 回包里的 ok / bad / lost / ore / drop
 *    随实现不同而变化；当前默认是 2（依据见上），要回退只改这一行。
 *============================================================================*/

#define LINK_RX_MODE   2

#if (LINK_RX_MODE != 0) && (LINK_RX_MODE != 1) && (LINK_RX_MODE != 2)
#error "LINK_RX_MODE must be 0, 1 or 2"
#endif

/* ★ 接收侧要不要开 IDLE 线中断
 *
 * 做什么：1 = 正常打开（默认）；0 = 关掉，用于证明"收字节的进度不依赖 IDLE"。
 *
 * 为什么留这个开关：2026-11-30 修完缺陷一之后，"进度改成消费者读 NDTR"这件事
 *   需要一次可证伪的实测 —— 把 IDLE 关掉，如果 LNK 自检仍然全过、且
 *   Link_DiagIdle() 一直是 0，就证明进度确实不靠它（旧版在这种情况下一个字节
 *   都收不到）。平时必须是 1。
 *
 * 影响什么：只影响 MODE=2；它只控制 link_rx_arm() 里的那一处
 *   __HAL_UART_ENABLE_IT(UART_IT_IDLE)，初始化 / 改速率 / 错误重挂三条路
 *   都走 link_rx_arm()，所以一处关就全关。
 */
#ifndef LINK_IDLE_EN
#define LINK_IDLE_EN    1
#endif

#include "link_esp.h"

#include <stdio.h>
#include <string.h>

/*==============================================================================
 *  ★ 模块自己的常量
 *
 *  帧头、payload 长度、帧长、命令字全部来自 link_esp.h，这里不重新定义，
 *  免得两份数字走散。本文件只补下面几个头文件没给的数。
 *============================================================================*/

/* ★ 控制面等应答的时间
 * · PING 用头文件规定的 LINK_FRAME_TIMEOUT_MS（20 ms）
 * · BAUD 要等对端先回 OK 再改自己的 UART，单独给 100 ms
 * · 头文件写明 Link_SetBaud 整体最多阻塞 200 ms；本命令最长 14 字节，
 *   115200 下 1 字节 86.8 us（10 bit / 115200 算得），发送不到 1.3 ms
 */
#define LINK_CTRL_ACK_MS       100u

/* ★ 控制面一行缓冲
 * · 本文件只解析 "PONG ..." 和 "OK <n>"，最长不过十几字节
 * · 64 是给后续 STAT 那一行留的余量，头文件示例的 STAT 行约 60 字符
 */
#define LINK_CTRL_LINE_MAX     64u

/* ★ 业务帧等 ACK 的上限
 * · 业务帧一秒一帧，正常 ACK 应在 10 ms 内回来：38 字节发送 3.3 ms
 *   （10 bit / 115200 算得）加对端一行应答与调度余量
 * · 500 ms 只用来判"这一帧没等到"，必须小于 1000 ms 的发送间隔，
 *   否则上一帧还挂着就又发下一帧，账会越记越乱
 */
#define LINK_BIZ_ACK_MS        500u

/* ★ 控制面接收环（2026-11-30 加）
 * · 为什么加环：ACK 是一行 12 字节的突发，115200 下一个字节约 86.8 us
 *   （10 bit / 115200 算得），整行 1.04 ms；主循环约 2.8 ms 才来一轮，
 *   用轮询读 DR 必然 ORE，一行只能捡到头一两个字节
 * · 128 是 2 的幂，取模用掩码；一秒一行 ACK，容量足够
 */
#define LINK_CTRL_RING         128u
#define LINK_CTRL_RING_MASK    (LINK_CTRL_RING - 1u)

/* ★ CRC 覆盖区间跟着头文件走
 * · LINK_CRC_OFF / LINK_CRC_LEN 由 link_esp.h 定义：偏移 0 起共 4 + 32 = 36 字节，
 *   两个帧头 AA 55 也算在内
 * · 本文件不重新定义这两个宏，组帧和判帧都引用头文件那份，收发口径不会走散
 */

/*==============================================================================
 *  ★ 模块静态状态
 *
 *  做了什么：两个 HAL 句柄、统计结构、收发窗口、帧序号全放静态区。
 *  为什么：驱动层不引内存池，malloc 在这个规模上只增加碎片风险。
 *  影响什么：占 RAM 约 170 字节，其中两个 UART 句柄各约 70 字节。
 *  怎么验证：Keil 链接结果的 RW + ZI 增量，加本文件前后对比。
 *============================================================================*/

static UART_HandleTypeDef s_huart6;             /* 数据面：USART6，PC6 TX / PC7 RX */
static UART_HandleTypeDef s_huart2;             /* 控制面：USART2，PA2 TX / PA3 RX */
static Link_Stats_t      s_stats;
static uint8_t           s_inited;              /* 1 表示 Link_Init 已经成功过 */
static uint8_t           s_seq;                 /* 下一帧要用的序号，0..255 循环 */
static uint8_t           s_tx[LINK_FRAME_LEN];
static uint8_t           s_rx[LINK_FRAME_LEN];
static uint16_t          s_rx_len;              /* s_rx 里已经攒了多少字节 */
static uint16_t          s_hclk_mhz;            /* HCLK 兆赫，DWT 周期换微秒用 */
/* ★ 2026-11-30 加：业务帧待确认状态与控制面收行缓存
 * · 业务帧发完不等 ACK，由 Link_Poll 在空闲时把控制面到的那几行收下来
 * · 一次只有一帧在等：一秒一帧、确认窗口 500 ms，不会叠第二帧
 */
static uint8_t  s_biz_pending_seq;      /* 正在等 ACK 的那一帧的序号 */
static uint32_t s_biz_pending_ms;       /* 那一帧发完的时刻，判超时用 */
static char     s_ack_line[LINK_CTRL_LINE_MAX];
static uint16_t s_ack_line_n;
static uint8_t  s_ack_line_over;        /* 1 = 这一行太长，整行作废 */

/* ★ 2026-11-30 加：控制面接收环，USART2 中断写、主循环读 */
static uint8_t           s_ctrl_ring[LINK_CTRL_RING];
static volatile uint16_t s_ctrl_head;   /* 只由 USART2 中断改 */
static volatile uint16_t s_ctrl_tail;   /* 只由主循环改 */

/* ★ 接收实现的状态，按 LINK_RX_MODE 三选一
 *
 * · 第一代不占缓冲，主循环直接读数据寄存器
 * · 第二代用 256 字节软件环，中断写、主循环读
 * · 第三代用 512 字节 DMA 缓冲，写位置在 IDLE 中断里更新
 *
 * 分成三段写：三代并发模型不同，混在一起会被误以为共用一块缓冲。
 */
#if (LINK_RX_MODE == 0)
/* 第一代没有缓冲 */
#elif (LINK_RX_MODE == 1)
#define LINK_RX_RING        256u
static uint8_t           s_ring[LINK_RX_RING];
static volatile uint16_t s_ring_head;           /* 只由 USART6 中断改 */
static volatile uint16_t s_ring_tail;           /* 只由主循环改 */
static uint8_t           s_rx_one;              /* 中断接收的单字节落脚点 */
#else
/* 4096 字节约装 107 帧（38 字节一帧，见 link_esp.h 的 LINK_FRAME_LEN）
 * 为什么从 512 扩到 4096：4 Mbaud 下 512 字节只有 1.28 ms 余量，
 * LVGL 刷屏一次就可能超过它；4096 给到 10.2 ms（2026-11-30 修） */
#define LINK_RX_DMA_LEN     4096u
static uint8_t           s_dma_buf[LINK_RX_DMA_LEN];
static DMA_HandleTypeDef s_hdma_usart6_rx;
static volatile uint32_t s_dma_wraps;           /* DMA 走完整圈次数，只由 TC 中断加一 */
static uint32_t          s_dma_rd_total;        /* 累计读出字节数，只由主循环改 */
static volatile uint32_t s_dma_gen;             /* 重挂代数：每 link_rx_arm 一次 +1 */
#endif

static volatile uint32_t s_ore_cnt;             /* 数据面溢出错误次数，诊断用 */
static volatile uint32_t s_ring_drop;           /* 缓冲满或被覆盖丢掉的字节数，诊断用 */
static volatile uint32_t s_idle_n;              /* IDLE 中断次数，验证"进度不依赖 IDLE"用 */
static volatile uint32_t s_irq_n;               /* USART6 中断进入次数（无条件），正对照用 */

/*==============================================================================
 *  ★ CRC16-CCITT
 *
 *  做了什么：poly 0x1021、初值 0xFFFF、输入输出都不反射、最后不取反。
 *  为什么：头文件规定的是 CCITT，常用名 CRC-16/CCITT-FALSE。
 *          自己写位运算而不引库，收发两侧才能逐位一致。
 *  影响什么：纯计算，无全局状态，可重入。
 *  怎么验证：ASCII 数字串 1~9 应得 0x29B1，这是该算法的公开校验值。
 *============================================================================*/

static uint16_t link_crc16(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t  bit;

    for (i = 0u; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)p[i] << 8u);
        for (bit = 0u; bit < 8u; bit++)
        {
            if ((crc & 0x8000u) != 0u)
            {
                crc = (uint16_t)((crc << 1u) ^ 0x1021u);
            }
            else
            {
                crc = (uint16_t)(crc << 1u);
            }
        }
    }

    return crc;
}

/*==============================================================================
 *  ★ 帧内的 payload 字节
 *
 *  做了什么：payload[i] = (uint8_t)(seq * 7 + i + 0x5A)，收发两侧现算。
 *  为什么现算：不存发送缓存，收到任意一帧都能独立验证，失步之后不用等下一轮。
 *  影响什么：只是算术，没有状态。
 *  怎么验证：seq = 0 时 payload 首字节是 0x5A，seq = 1 时是 0x61（0x5A + 7）。
 *============================================================================*/

static uint8_t link_payload_byte(uint8_t seq, uint8_t i)
{
    return (uint8_t)((uint16_t)seq * 7u + (uint16_t)i + 0x5Au);
}

/*==============================================================================
 *  ★ 组一帧
 *
 *  做了什么：偏移 0/1 放帧头，2 放序号，3 放长度，4 到 35 放 payload，
 *            36/37 放 CRC 高字节在前，CRC 覆盖 LINK_CRC_OFF 起的 LINK_CRC_LEN 字节。
 *  为什么长度字段写 LINK_PAYLOAD_LEN：本版长度固定，写常量比写变量少一条出错路径。
 *  影响什么：只写调用方给的缓冲区，不碰静态状态。
 *  怎么验证：seq = 0 时帧应为 AA 55 00 20 …，可用串口助手直接对照。
 *============================================================================*/

static void link_frame_fill(uint8_t *f, uint8_t seq, const uint8_t *payload)
{
    uint16_t crc;
    uint8_t  i;

    f[0] = (uint8_t)LINK_FRAME_HEAD;
    f[1] = (uint8_t)LINK_FRAME_HEAD2;
    f[2] = seq;
    f[3] = (uint8_t)LINK_PAYLOAD_LEN;

    for (i = 0u; i < (uint8_t)LINK_PAYLOAD_LEN; i++)
    {
        /* payload 为 NULL 时走自测花样；业务帧把 32 字节原样抄进去 */
        f[4u + i] = (payload != NULL) ? payload[i] : link_payload_byte(seq, i);
    }

    crc = link_crc16(&f[LINK_CRC_OFF], (uint16_t)LINK_CRC_LEN);
    f[LINK_FRAME_LEN - 2u] = (uint8_t)(crc >> 8u);
    f[LINK_FRAME_LEN - 1u] = (uint8_t)(crc & 0x00FFu);
}

/* 自测帧：payload 是 seq 决定的固定花样，业务帧走 link_frame_fill 的非 NULL 分支 */
static void link_frame_build(uint8_t *f, uint8_t seq)
{
    link_frame_fill(f, seq, NULL);
}

/*==============================================================================
 *  ★ 判一帧
 *
 *  做了什么：依次校验长度、payload 内容、CRC、序号，四关全过才算收到。
 *  为什么按这个顺序：长度和 payload 不用算 CRC 就能否掉绝大多数误同步，
 *          放在前面，坏字节流不会每次都白算 36 字节 CRC。
 *  影响什么：只读缓冲区，不改窗口、不改统计，原因写进 *why。
 *  怎么验证：把对端停掉再收，应返回 0 且 *why 为 LINK_ERR_NOACK。
 *============================================================================*/

static uint8_t link_frame_check(const uint8_t *f, uint8_t expect_seq, Link_Ret_t *why)
{
    uint16_t crc_rx;
    uint16_t crc_calc;
    uint8_t  i;

    if (f[3] != (uint8_t)LINK_PAYLOAD_LEN)
    {
        *why = LINK_ERR_NOACK;
        return 0u;
    }

    for (i = 0u; i < (uint8_t)LINK_PAYLOAD_LEN; i++)
    {
        if (f[4u + i] != link_payload_byte(f[2], i))
        {
            *why = LINK_ERR_NOACK;
            return 0u;
        }
    }

    crc_calc = link_crc16(&f[LINK_CRC_OFF], (uint16_t)LINK_CRC_LEN);
    crc_rx   = (uint16_t)(((uint16_t)f[LINK_FRAME_LEN - 2u] << 8u) |
                          (uint16_t)f[LINK_FRAME_LEN - 1u]);
    if (crc_rx != crc_calc)
    {
        *why = LINK_ERR_NOACK;
        return 0u;
    }

    if (f[2] != expect_seq)
    {
        *why = LINK_ERR_NOACK;
        return 0u;
    }

    *why = LINK_OK;
    return 1u;
}

/*==============================================================================
 *  ★ 打开一路串口
 *
 *  做了什么：填 Init 字段并调 HAL_UART_Init，GPIO 和时钟由调用方先配好。
 *  为什么抽出来：两路只差 Instance 和速率，抄两遍迟早出现一份改了另一份没改。
 *  影响什么：HAL_UART_Init 会先关该外设再重配，只在初始化和改速率时调，
 *            运行期不调用，所以不会打断正在收的字节（调用方负责这个前提）。
 *  怎么验证：返回 HAL_OK；BRR 可用 84e6 / (8 * USARTDIV) 反算，见 Link_Init 的注释。
 *============================================================================*/

static HAL_StatusTypeDef link_uart_open(UART_HandleTypeDef *h, USART_TypeDef *inst,
                                        uint32_t baud)
{
    h->Instance          = inst;
    h->Init.BaudRate     = baud;
    h->Init.WordLength   = UART_WORDLENGTH_8B;
    h->Init.StopBits     = UART_STOPBITS_1;
    h->Init.Parity       = UART_PARITY_NONE;
    h->Init.Mode         = UART_MODE_TX_RX;
    h->Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    h->Init.OverSampling = UART_OVERSAMPLING_8;  /* 两路都必须 OVER8，推导见 link_esp.h */

    return HAL_UART_Init(h);
}

/*==============================================================================
 *  ★ 把一路串口里没人读的字节丢掉
 *
 *  做了什么：USART2 把环的 tail 追到 head；USART6 读到 RXNE 为空，两边都清 ORE。
 *  为什么：上一条命令的应答或悬空脚上的噪声会留在接收里，
 *          不丢的话下一条命令会把它当成自己的应答。
 *  影响什么：丢弃的字节不进统计，因为它们本来就不是完整的一帧。
 *  怎么验证：连续两次 Link_PingCtrl，第二次不会拿到第一次的残答。
 *============================================================================*/

static void link_drain(UART_HandleTypeDef *h)
{
    uint16_t guard = (uint16_t)(LINK_FRAME_LEN * 4u);   /* 上限，防噪声把这里变成死循环 */

    /* 2026-11-30 改：USART2 的字节由中断搬进环，DTO 不再从 DR 里读。
     * 只把 tail 追到 head 就算清空；中断只改 head，不会打断这里的赋值。 */
    if (h == &s_huart2)
    {
        s_ctrl_tail = s_ctrl_head;
        __HAL_UART_CLEAR_OREFLAG(h);
        return;
    }

    while (guard > 0u)
    {
        guard--;
        if (__HAL_UART_GET_FLAG(h, UART_FLAG_RXNE) == RESET)
        {
            break;
        }
        (void)h->Instance->DR;      /* 读 DR 清 RXNE，值本身不要 */
    }

    __HAL_UART_CLEAR_OREFLAG(h);
}

/*==============================================================================
 *  ★ 数据面接收：三代实现共用同一组入口
 *
 *  做什么：三代只差"字节从哪里来"，对外只留三个函数：
 *    link_rx_arm 重新挂接收，link_rx_flush 丢掉已到字节，
 *    link_rx_fetch 把已到字节搬进拼帧窗口；拼帧逻辑只写一份。
 *
 *  为什么：切换实现不改 Link_Poll 和 link_recv_frame，三代才能在同一份
 *    固件里只靠宏切换，测试口径也不会因为实现不同而漂移。
 *
 *  影响什么：只影响 USART6 接收；控制面 USART2 走自己的中断环（128 字节），不受本宏影响。
 *
 *  怎么验证：LINK_RX_MODE 取 0 / 1 / 2 各编译一次，LNK N 200 的
 *    ok / bad / lost 都应来自同一套统计代码。
 *============================================================================*/

#if (LINK_RX_MODE == 0)

/* ★ 第一代：轮询数据寄存器
 *
 *  做什么：每轮把 RXNE 里已经到的字节读走，最多取 want 个。
 *  为什么保留：它是 2026-11-29 首次跑通的版本，留作丢帧与耗时的基线。
 *  影响什么：没有缓冲，CPU 来晚了硬件就 ORE 丢掉，计进 ore。
 *  怎么验证：115200 下 LNK N 200 应全过；4 Mbaud 下 ore 会开始涨。
 */

static void link_rx_arm(void)
{
    __HAL_UART_CLEAR_OREFLAG(&s_huart6);
}

static void link_rx_flush(void)
{
    uint16_t guard = (uint16_t)(LINK_FRAME_LEN * 4u);

    while (guard > 0u)
    {
        guard--;
        if (__HAL_UART_GET_FLAG(&s_huart6, UART_FLAG_RXNE) == RESET)
        {
            break;
        }
        if (__HAL_UART_GET_FLAG(&s_huart6, UART_FLAG_ORE) != RESET)
        {
            s_ore_cnt++;
        }
        (void)s_huart6.Instance->DR;
    }
}

static uint16_t link_rx_fetch(uint8_t *dst, uint16_t want)
{
    uint16_t got = 0u;

    while (got < want)
    {
        if (__HAL_UART_GET_FLAG(&s_huart6, UART_FLAG_RXNE) == RESET)
        {
            break;
        }
        if (__HAL_UART_GET_FLAG(&s_huart6, UART_FLAG_ORE) != RESET)
        {
            s_ore_cnt++;
        }
        dst[got] = (uint8_t)(s_huart6.Instance->DR & 0x00FFu);
        got++;
    }

    return got;
}

#elif (LINK_RX_MODE == 1)

/* ★ 第二代：字节中断 + 256 字节环
 *
 *  做什么：USART6 每收一个字节进一次中断，推进环形缓冲；主循环从环里取。
 *  为什么：115200 下一个字节 86.8 us（10 bit / 115200 算得），主任务被打断
 *    超过它就会触发 ORE；2026-11-30 实测 200 帧丢 3 帧即由此而来。
 *  影响什么：4 Mbaud 下一个字节 2.5 us（10 bit / 4e6 算得），中断频率很高，
 *    这是第三代要解决的余量问题。
 *  怎么验证：LNK N 200 的 ore / drop 应为 0，rx 应等于 7600。
 */

static void link_rx_arm(void)
{
    s_ring_head = 0u;
    s_ring_tail = 0u;
    (void)HAL_UART_Receive_IT(&s_huart6, &s_rx_one, 1u);
}

static void link_rx_flush(void)
{
    s_ring_tail = s_ring_head;
}

static uint16_t link_rx_fetch(uint8_t *dst, uint16_t want)
{
    uint16_t got = 0u;

    while ((got < want) && (s_ring_tail != s_ring_head))
    {
        dst[got] = s_ring[s_ring_tail];
        s_ring_tail = (uint16_t)((s_ring_tail + 1u) & (LINK_RX_RING - 1u));
        got++;
    }

    return got;
}

/* ★ HAL 接收完成回调：一个字节一次
 * 做什么：把收到的字节推进环，然后马上重新挂上接收中断。
 * 为什么用单字节中断：实现最简单，字节的堆积交给环，主循环可以随便被打断。
 * 影响什么：只认 USART6；控制面 USART2 没用中断接收，不会走到这里。
 * 怎么验证：LNK N 200 期间 drop 应保持 0，rx 应等于 7600。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint16_t next;

    if (huart->Instance != USART6)
    {
        return;
    }

    next = (uint16_t)((s_ring_head + 1u) & (LINK_RX_RING - 1u));
    if (next != s_ring_tail)
    {
        s_ring[s_ring_head] = s_rx_one;
        s_ring_head = next;
    }
    else
    {
        s_ring_drop++;
    }

    (void)HAL_UART_Receive_IT(&s_huart6, &s_rx_one, 1u);
}

/* ★ HAL 串口错误回调：出错之后重新挂接收
 * 做什么：只把硬件溢出（ORE）记进 ore；噪声、帧错不算，再把接收挂回去。
 * 为什么：ORE 之后 HAL 已经把接收停掉，不重挂就再也收不到字节；
 *   而空闲线上的偶发毛刺（NE、FE）不代表丢数据，混进 ore 会误判接收路径。
 * 影响什么：环里已有的字节不受影响；失败的那一帧由帧内 CRC 兜底。
 * 怎么验证：LNK N 200 前后 ore 应为 0；把 PC7 悬空应看到它开始涨。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART6)
    {
        return;
    }

    if ((huart->ErrorCode & HAL_UART_ERROR_ORE) != 0u)
    {
        s_ore_cnt++;
    }

    (void)HAL_UART_Receive_IT(&s_huart6, &s_rx_one, 1u);
}

/* ★ USART6 中断入口
 * 做什么：交给 HAL 分发，接收完成和错误分别进上面两个回调。
 * 为什么写在驱动文件里：s_huart6 是 static，放到 stm32f4xx_it.c 还得额外开口子。
 * 影响什么：占用 USART6 一个中断向量；本工程以前没有定义过这个入口。
 * 怎么验证：LNK N 200 的 rx 计数应等于 7600。
 */
void USART6_IRQHandler(void)
{
    HAL_UART_IRQHandler(&s_huart6);
    s_irq_n++;
}

#else /* LINK_RX_MODE == 2 */

/* ★ 第三代：DMA 循环接收 + 消费者自读 NDTR
 *
 *  做什么：USART6 的 RX 由 DMA2 Stream 1 Channel 5 循环搬进 4096 字节缓冲；
 *    主循环每次取字节时自己读 NDTR 算出"写到哪了"，不靠任何中断推进进度。
 *
 *  为什么改成消费者自己读 NDTR（2026-11-30 修，缺陷一）：
 *    旧版把写位置 s_dma_wr 的推进绑在 IDLE 中断上，而 IDLE 只在总线空闲时来。
 *    连续流（帧跟帧之间没有空隙）时 IDLE 不触发，写位置永远不动，一个字节都
 *    取不到，拼帧循环只能空转到 20 ms 超时。ESP32 卸载方案就是要连续推数据。
 *
 *  为什么容量从 512 扩到 4096（同一天修，缺陷二）：
 *    4 Mbaud 下一个字节只占 2.5 us（10 bit / 4e6 算得），512 字节只有 1.28 ms
 *    余量；LVGL 刷屏或 SD 写块超过 1.3 ms 就会被 DMA 覆盖。4096 给到 10.2 ms。
 *
 *  为什么 drop 改成累计字节数相减（同一天修，缺陷三）：
 *    旧版用 (pos - wr) & (LEN-1) 估算两次同步之间的新字节。如果这段时间刚好
 *    写满一整圈，模差会把整圈吞掉，判定"没溢出"，其实已经覆盖了 —— drop=0
 *    于是在最该报警的场景里沉默。现在用 uint32 累计写入减累计读出，跨圈也对。
 *
 *  影响什么：多占 4 KB RAM 和一个 DMA 流。中断只在 DMA 走完整圈、以及 IDLE 时来。
 *    SDIO 用 DMA2 Stream3 / Stream6，本流是 Stream1，不冲突。
 *
 *  怎么验证：LNK N 1000 在四档波特率下 ok=1000 bad=0 lost=0 ore=0 drop=0；
 *    再把主循环人为停住 15 ms（超过 4 M 下的 10.2 ms 余量），drop 必须涨。
 */

/* ★ 从 DMA 剩余计数换算圈内写位置
 * 做什么：NDTR 从 4096 递减到 0 后自动回卷，写位置 = 容量 - NDTR。
 * 为什么不能直接用 NDTR：消费者要的是"写到了哪个下标"，不是"还剩多少"。
 * 影响什么：只读寄存器，不改任何状态；主循环与中断都能调。
 * 怎么验证：收 38 字节后 NDTR 应为 4058（4096 - 38）。
 */
static uint16_t link_dma_pos(void)
{
    uint32_t left = __HAL_DMA_GET_COUNTER(&s_hdma_usart6_rx);
    uint16_t pos;

    left &= (uint32_t)(LINK_RX_DMA_LEN - 1u);
    pos   = (uint16_t)((uint16_t)LINK_RX_DMA_LEN - (uint16_t)left);

    if (pos == (uint16_t)LINK_RX_DMA_LEN)
    {
        pos = 0u;
    }

    return pos;
}

/* ★ 累计写入字节数（跨任意多圈都准）
 *
 * 做什么：DMA 每走完整一圈，TC 中断把 s_dma_wraps 加一；这里用
 *    "圈数 × 容量 + 圈内位置"得到累计写入。读圈数和读位置之间可能刚好回卷，
 *    所以前后各读一次圈数，不一致就重来（间隔只有几十条指令，最多重试一两次）。
 *
 * 为什么必须带圈数：只用模差看不见跨圈，那正是旧 drop 漏计的来源。
 * 为什么不在 IDLE 里攒：连续流时没有 IDLE，攒不出来。
 *
 * 影响什么：只读 DMA 计数器和一个 volatile 计数，不关中断、不改状态。
 *
 * 怎么验证：连续收 100 KB（远大于 4 KB 容量）时返回值单调上涨；
 *    主循环停 15 ms 之后，drop 应等于被覆盖的字节数。
 */
static uint32_t link_dma_wr_total_now(void)
{
    uint32_t w1;
    uint32_t w2;
    uint16_t pos;

    for (;;)
    {
        w1  = s_dma_wraps;
        pos = link_dma_pos();
        w2  = s_dma_wraps;

        if (w1 == w2)
        {
            return (w1 * (uint32_t)LINK_RX_DMA_LEN) + (uint32_t)pos;
        }
    }
}

/* ★ DMA 走完整一圈的回调
 * 做什么：一圈 4096 字节搬完时 HAL 调这里，把圈数加一。
 * 为什么不再在这里同步写位置：写位置改成按需读 NDTR，没有"中断内副本"了。
 * 影响什么：只加一个 volatile 计数，不调任何 FreeRTOS API。
 * 怎么验证：LNK 的 rx 应等于圈数 × 4096 + 圈内位置，跨圈时也一致。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART6)
    {
        return;
    }

    s_dma_wraps++;
}

/* ★ 重新挂接收：初始化、改速率、DMA 出错后都走这里
 *
 *  做什么：停掉旧 DMA，重新初始化 DMA2 Stream 1，循环收 4096 字节，
 *    累计计数清零，再打开 IDLE 中断。
 *
 *  为什么每次都要重挂：HAL_UART_Init 会把 CR3 的 DMAR 清掉（Link_SetBaud 调它），
 *    不重挂 DMA 就只发不收；DMA 出错后 HAL 也会把接收整条停掉。
 *
 *  影响什么：只动 USART6 的接收；调用点都在帧与帧之间，不会有半帧在收。
 *    累计计数在这里归零、同时把 s_dma_gen 加一：消费者发现代数变了就把手上
 *    那一轮作废（见 link_rx_fetch 的尾部），不会把两套基数混着算。
 *
 *  怎么验证：LNK B 921600 之后 LNK N 200 应仍全过，而不是全 lost。
 */
static void link_rx_arm(void)
{
    (void)HAL_UART_DMAStop(&s_huart6);

    __HAL_RCC_DMA2_CLK_ENABLE();

    s_hdma_usart6_rx.Instance                 = DMA2_Stream1;
    s_hdma_usart6_rx.Init.Channel             = DMA_CHANNEL_5;
    s_hdma_usart6_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    s_hdma_usart6_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_hdma_usart6_rx.Init.MemInc              = DMA_MINC_ENABLE;
    s_hdma_usart6_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_hdma_usart6_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    s_hdma_usart6_rx.Init.Mode                = DMA_CIRCULAR;
    s_hdma_usart6_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    s_hdma_usart6_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    s_hdma_usart6_rx.Init.FIFOThreshold       = DMA_FIFO_THRESHOLD_HALFFULL;
    s_hdma_usart6_rx.Init.MemBurst            = DMA_MBURST_SINGLE;
    s_hdma_usart6_rx.Init.PeriphBurst         = DMA_PBURST_SINGLE;

    (void)HAL_DMA_Init(&s_hdma_usart6_rx);

    __HAL_LINKDMA(&s_huart6, hdmarx, s_hdma_usart6_rx);

    s_dma_gen++;
    s_dma_wraps    = 0u;
    s_dma_rd_total = 0u;

    (void)HAL_UART_Receive_DMA(&s_huart6, s_dma_buf, (uint16_t)LINK_RX_DMA_LEN);

    __HAL_UART_CLEAR_IDLEFLAG(&s_huart6);
#if (LINK_IDLE_EN != 0u)
    __HAL_UART_ENABLE_IT(&s_huart6, UART_IT_IDLE);
#endif
}

/* ★ 丢弃已经到手的字节
 * 做什么：把累计读位置推到累计写位置，等于"到目前为止的都不要了"。
 * 为什么不用关中断：现在只有主循环推进读位置，读写是一对 uint32 累计量，
 *    这里读一次写位置即可；读到之后 DMA 再写进来的字节留给下一帧。
 * 影响什么：不碰 DMA 寄存器，不影响收发。
 * 怎么验证：连续两轮 LNK，第二轮不应把第一轮的尾巴当成自己的回包。
 */
static void link_rx_flush(void)
{
    uint32_t gen = s_dma_gen;
    uint32_t wr  = link_dma_wr_total_now();

    if (gen == s_dma_gen)
    {
        s_dma_rd_total = wr;
    }
}

/* ★ 主循环取字节（顺带做溢出对账）
 *
 * 做什么：从累计读位置取到累计写位置，最多 want 个字节；两者相差超过容量，
 *    说明最旧的字节已经被 DMA 覆盖，把超出部分计进 drop，并把读位置推到
 *    "写位置 - 容量"。
 *
 * 为什么对账放在这里：只有主循环推进读位置，账在这里算既不关中断，也不会和
 *    中断打架；中断只负责累加圈数。
 *
 * 影响什么：推进 s_dma_rd_total；溢出时改 s_ring_drop。
 *
 * 怎么验证：LNK N 1000 的 rx 应等于 38000 且 drop=0；
 *    主循环停 15 ms 之后 drop 必须涨。
 */
static uint16_t link_rx_fetch(uint8_t *dst, uint16_t want)
{
    uint16_t got = 0u;
    uint32_t gen = s_dma_gen;
    uint32_t wr  = link_dma_wr_total_now();
    uint32_t rd;
    uint32_t avail;

    /* 读到一半被 link_rx_arm 重挂过（ORE 恢复时会从错误回调里重挂）：
     * 这一轮的位置不可信，直接放弃，下一轮重来。 */
    if (gen != s_dma_gen)
    {
        return 0u;
    }

    rd = s_dma_rd_total;

    /* TC 中断可能还没把"走完一圈"记上：DMA 已经回卷、回调还没跑的那一瞬，
     * 算出来的 wr 会比 rd 小最多一整圈。此时直接说"这轮没数据"，
     * 下一轮（微秒级之后）回调已经登记，wr 就正常了。
     *
     * 不加这个判断的后果（2026-11-30 在 4 M 档实测到）：
     * wr - rd 无符号下溢成 2^32-4108，被当成"溢出 4 GB"，
     * drop 变成负数、还多读了 4096 字节旧数据 —— 假的大数恰好污染最想信的诊断量。
     */
    if (wr < rd)
    {
        return 0u;
    }

    /* 累计量是 uint32，4 Mbaud 下约 10700 秒（3 小时）回绕一次；无符号相减
     * 跨回绕本来就对。上面那个 wr < rd 是防 TC 回调延迟，不是判重挂 ——
     * 重挂由开头的代数判断，两者不要混。 */
    if ((wr - rd) > (uint32_t)LINK_RX_DMA_LEN)
    {
        uint32_t lost = (wr - rd) - (uint32_t)LINK_RX_DMA_LEN;

        s_ring_drop += lost;
        rd = wr - (uint32_t)LINK_RX_DMA_LEN;
    }

    /* 用"还剩多少"做循环条件，不用 rd < wr：两个累计量跨 uint32 回绕时
     * 大小关系会反过来，差值才是对的 */
    avail = wr - rd;

    while ((got < want) && (avail > 0u))
    {
        dst[got] = s_dma_buf[(uint16_t)(rd & (uint32_t)(LINK_RX_DMA_LEN - 1u))];
        got++;
        rd++;
        avail--;
    }

    /* 写回读位置之前再确认一次代数，并把这一步放进临界区。
     *
     * 为什么：ORE 中断里 link_rx_arm() 会把 s_dma_wraps / s_dma_rd_total 清零
     * 并让 s_dma_gen 加一。如果它正好插在"检查代数"和"写回 rd"之间，就会把
     * 上一套基数写回去，下一轮 wr - rd 会下溢成一个天文数字 —— 恰好污染
     * 我们最想信的 drop（ORE 一发生就报一个假的大数）。
     *
     * 代价：关中断只有一条存储，十几条指令，可以忽略。
     */
    {
        uint32_t primask = __get_PRIMASK();

        __disable_irq();
        if (gen == s_dma_gen)
        {
            s_dma_rd_total = rd;
        }
        else
        {
            got = 0u;               /* 中途被重挂：这一轮作废，旧基数不写回 */
        }
        __set_PRIMASK(primask);
    }

    return got;
}

/* ★ 串口 / DMA 错误回调：记 ORE 并重挂接收
 * 做什么：硬件溢出计进 ore；接收已经被 HAL 停掉时重新挂上 DMA 和 IDLE。
 * 为什么：DMA 模式下一旦出错，HAL 会走 UART_EndRxTransfer 把接收整条停掉，
 *   不重挂后面每一帧都会超时，看起来像对端死了。
 * 影响什么：重挂会丢掉出错瞬间的半帧，由帧内 CRC 兜底。
 * 怎么验证：LNK N 1000 的 ore 应为 0；制造过载时应看到 ore 涨而后续帧恢复。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART6)
    {
        return;
    }

    if ((huart->ErrorCode & HAL_UART_ERROR_ORE) != 0u)
    {
        s_ore_cnt++;
    }

    if (huart->RxState != HAL_UART_STATE_BUSY_RX)
    {
        link_rx_arm();
    }
}

/* ★ USART6 中断入口：只负责清 IDLE 标志
 * 做什么：IDLE 标志不清会一直进中断把 CPU 拖死，所以必须清；
 *   但**不再用它推进写位置** —— 连续流时它根本不触发，旧版就是死在这里。
 * 为什么还留着 IDLE：每帧最多一次中断，成本可忽略，留给以后做帧边界对账用；
 *   收字节的进度已经完全由消费者读 NDTR 决定。
 * 影响什么：只清标志，不改任何计数。
 * 怎么验证：对端连续不停地发时 Link 仍能逐帧收到，不再整轮超时。
 */
void USART6_IRQHandler(void)
{
    s_irq_n++;                  /* 无条件计数：正对照要用它证明"这个入口确实会被进" */

    if (__HAL_UART_GET_FLAG(&s_huart6, UART_FLAG_IDLE) != RESET)
    {
        __HAL_UART_CLEAR_IDLEFLAG(&s_huart6);
        s_idle_n++;             /* 变体验证用：LINK_IDLE_EN=0 时这里应永远是 0 */
    }

    HAL_UART_IRQHandler(&s_huart6);
}

/* ★ DMA2 Stream 1 中断入口
 * 做什么：交给 HAL 处理传输完成、半完成和错误；走完整一圈时进这里。
 * 为什么写在驱动文件里：s_hdma_usart6_rx 是 static，放到 stm32f4xx_it.c 要开口子。
 * 影响什么：占用 DMA2_Stream1 一个向量；SDIO 用 Stream3 / Stream6，不冲突。
 * 怎么验证：LNK N 1000 字节数对上，同时 SD 卡落盘不受影响。
 */
void DMA2_Stream1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&s_hdma_usart6_rx);
}

#endif /* LINK_RX_MODE */

/* ★ 诊断计数出口：给 LNK 回包的 ore / drop 两个字段
 * · 为什么单独开函数：计数在中断里改，外部只读一份快照就够了
 * · 影响什么：只返回两个 uint32，不改任何状态
 * · 怎么验证：LNK N 200 前后 ore 与 drop 都应保持 0
 */
uint32_t Link_DiagOre(void)
{
    return s_ore_cnt;
}

uint32_t Link_DiagDrop(void)
{
    return s_ring_drop;
}

/* ★ IDLE 中断次数（2026-11-30 加，验证"进度不依赖 IDLE"用）
 * · 为什么单独开函数：计数在中断里改，外部只读一份快照
 * · 影响什么：只返回一个 uint32，不改状态；MODE=0/1 里永远是 0
 * · 怎么验证：LINK_IDLE_EN=0 编译时，LNK 自检前后这个值都必须保持 0
 */
uint32_t Link_DiagIdle(void)
{
    return s_idle_n;
}

/* ★ USART6 中断进入次数（2026-11-30 加，正对照用）
 * · 为什么要有它：只报 idle=0 分不清"IDLE 没来"和"计数器/分支坏了"；
 *   这个计数无条件加一，正常版里它必须 > 0，才能证明仪器本身是好的
 * · 影响什么：只返回一个 uint32；MODE=0 走轮询、没有这个入口，恒为 0
 * · 怎么验证：LINK_IDLE_EN=1 跑 LNK N 1000，irq 与 idle 都应 > 0
 */
uint32_t Link_DiagIrq(void)
{
    return s_irq_n;
}

/*==============================================================================
 *  ★ 数据面发一帧
 *
 *  做了什么：把 s_tx 整帧发出去，超时用剩余时间，不会超过本轮 deadline。
 *  为什么用剩余时间：发送本身也要花时间，115200 下 38 字节约 3.3 ms；
 *          如果固定给 20 ms，最坏情况这一轮会变成 43 ms。
 *  影响什么：阻塞到发完或超时；失败时帧已经发出去一部分，对端会按失步处理。
 *  怎么验证：正常返回 HAL_OK；把 PC6 与 PC7 短接自己收自己，能收到同样内容。
 *============================================================================*/

static HAL_StatusTypeDef link_frame_send(uint32_t deadline)
{
    uint32_t now = HAL_GetTick();
    uint32_t rem;

    if (now >= deadline)
    {
        return HAL_TIMEOUT;
    }

    rem = deadline - now;
    if (rem == 0u)
    {
        rem = 1u;
    }

    return HAL_UART_Transmit(&s_huart6, s_tx, (uint16_t)LINK_FRAME_LEN, rem);
}

/*==============================================================================
 *  ★ 数据面收一帧
 *
 *  做了什么：从接收缓冲里搬字节进窗口；帧头不对、判帧不过就丢一个字节重扫，
 *            直到凑出一帧合格数据或总超时用完。
 *  为什么从缓冲里搬：中断或 DMA 随时把字节收下，这里只负责拼帧；
 *          窗口还不够一帧时忙等下一批，超时由 deadline 兜住。
 *  影响什么：最多阻塞到 deadline；累计 bytes_recv；s_seq 由调用方推进。
 *  怎么验证：拔掉 PC7 应返回 LINK_ERR_TIMEOUT 且 bytes_recv 不涨。
 *============================================================================*/

static Link_Ret_t link_recv_frame(uint8_t expect_seq, uint32_t deadline)
{
    Link_Ret_t why      = LINK_ERR_TIMEOUT;
    uint8_t    seen_bad = 0u;       /* 本轮是否见过"整帧但不合格"，用来区分 bad 和 lost */

    s_rx_len = 0u;                  /* 每轮从空窗口开始：发完一帧后等的是这一帧的回包 */

    for (;;)
    {
        uint32_t now;
        uint16_t want;
        uint16_t got;

        /* 帧头对不上就丢一个字节重扫，直到窗口前两字节是 AA 55 */
        while ((s_rx_len >= 2u) &&
               ((s_rx[0] != (uint8_t)LINK_FRAME_HEAD) ||
                (s_rx[1] != (uint8_t)LINK_FRAME_HEAD2)))
        {
            (void)memmove(&s_rx[0], &s_rx[1], (size_t)(s_rx_len - 1u));
            s_rx_len--;
        }

        /* 窗口攒满一帧就判；不合格丢一个字节继续扫 */
        if (s_rx_len >= (uint16_t)LINK_FRAME_LEN)
        {
            if (link_frame_check(s_rx, expect_seq, &why) != 0u)
            {
                s_rx_len = 0u;
                return LINK_OK;
            }

            seen_bad = 1u;
            (void)memmove(&s_rx[0], &s_rx[1], (size_t)(LINK_FRAME_LEN - 1u));
            s_rx_len = (uint16_t)(LINK_FRAME_LEN - 1u);
            continue;
        }

        /* ★ 先判帧，再查超时
         *
         * 做什么：把"窗口够一帧就判"放在 deadline 检查之前，判完才看超时。
         * 为什么：回包最后几个字节刚好在 deadline 之后到齐时，
         *   原来会连已经收全的帧一起扔掉，白丢一帧。
         * 影响什么：只多收下已经到手的帧，不会再等一毫秒。
         * 怎么验证：LNK N 200 的 lost 应为 0。
         */
        now = HAL_GetTick();
        if (now >= deadline)
        {
            return (seen_bad != 0u) ? LINK_ERR_NOACK : LINK_ERR_TIMEOUT;
        }

        want = (uint16_t)((uint16_t)LINK_FRAME_LEN - s_rx_len);

        /* 把接收缓冲里已经到的字节搬进窗口；一个都没有就回循环顶部再查超时 */
        got = link_rx_fetch(&s_rx[s_rx_len], want);

        if (got == 0u)
        {
            continue;
        }

        s_stats.bytes_recv += (uint32_t)got;
        s_rx_len = (uint16_t)(s_rx_len + got);
    }
}

/*==============================================================================
 *  ★ 跑一帧，发收都做完并记账
 *
 *  做了什么：组帧、发送、接收、判帧，把结果记进 s_stats，再推进序号。
 *  为什么一轮只给一个结论：这样 frames_ok + frames_bad + frames_lost 恒等于
 *          已经跑完的轮数，界面上对账不会出现"差一帧对不上"。
 *  影响什么：阻塞最多约 LINK_FRAME_TIMEOUT_MS；会推进 s_seq 和 s_stats。
 *  怎么验证：自测跑 200 帧后，三个计数之和应正好 200。
 *============================================================================*/

static Link_Ret_t link_round(void)
{
    uint32_t   cyc0;
    uint32_t   deadline;
    uint32_t   us;
    Link_Ret_t ret;

    cyc0 = DWT->CYCCNT;

    /* 丢掉上一轮残留，保证这一轮只认自己的回包 */
    link_rx_flush();

    link_frame_build(s_tx, s_seq);

    /* ★ 发送窗口与应答窗口分开计时
     *
     * 做什么：发送按 20 ms 封顶，发送完成之后再起算等回包的 20 ms。
     *
     * 为什么：38 字节在 115200 下只要 3.3 ms（10 bit / 115200 算得），
     *   但主任务会被优先级更高的 SD 落盘任务抢占，发送可能被拉长；
     *   原来 deadline 在发送之前就算好，这段延迟直接从等回包的时间里扣掉。
     *   2026-11-30 实测 200 帧丢 3 帧，丢的都是回包走到一半就到点。
     *
     * 影响什么：正常一圈仍是约 7.6 ms（同日实测 rlast）；只有发送失败时
     *   一圈最坏从 20 ms 变成 40 ms，仍远小于看门狗 4 s。
     *
     * 怎么验证：LNK N 200 的 lost 应从 3 降到 0，rmax 应低于 20 ms。
     */
    if (link_frame_send(HAL_GetTick() + LINK_FRAME_TIMEOUT_MS) != HAL_OK)
    {
        s_seq++;
        s_stats.frames_lost++;
        s_stats.last_err = (uint8_t)LINK_ERR_TIMEOUT;
        s_stats.last_ms  = HAL_GetTick();
        return LINK_ERR_TIMEOUT;
    }

    s_stats.frames_sent++;
    s_stats.bytes_sent += (uint32_t)LINK_FRAME_LEN;

    /* 应答窗口从发送完成之后起算 */
    deadline = HAL_GetTick() + LINK_FRAME_TIMEOUT_MS;
    ret = link_recv_frame(s_seq, deadline);

    s_seq++;

    /* 往返耗时：DWT 是硬件周期计数，关中断也照走，比 HAL_GetTick 的毫秒刻度细 */
    if (s_hclk_mhz != 0u)
    {
        us = (uint32_t)((DWT->CYCCNT - cyc0) / (uint32_t)s_hclk_mhz);
        s_stats.round_us_last = us;
        if (us > s_stats.round_us_max)
        {
            s_stats.round_us_max = us;
        }
    }

    if (ret == LINK_OK)
    {
        s_stats.frames_ok++;
        s_stats.last_err = (uint8_t)LINK_OK;
    }
    else if (ret == LINK_ERR_TIMEOUT)
    {
        s_stats.frames_lost++;
        s_stats.last_err = (uint8_t)LINK_ERR_TIMEOUT;
    }
    else
    {
        s_stats.frames_bad++;
        s_stats.last_err = (uint8_t)ret;
    }

    s_stats.last_ms = HAL_GetTick();
    return ret;
}

/*==============================================================================
 *  ★ 控制面发一行
 *
 *  做了什么：按 strlen 把整行发出去，超时用 LINK_FRAME_TIMEOUT_MS。
 *  为什么：控制面每行不到 20 字节，115200 下不到 2 ms，20 ms 足够，
 *          失败也不会把主循环拖很久。
 *  影响什么：阻塞最多 20 ms；只发不解析。
 *  怎么验证：PC 侧串口助手接 PA2，能看到完整一行，行尾是 CR LF。
 *============================================================================*/

static HAL_StatusTypeDef link_ctrl_send(const char *line)
{
    return HAL_UART_Transmit(&s_huart2, (const uint8_t *)line,
                             (uint16_t)strlen(line), LINK_FRAME_TIMEOUT_MS);
}

static uint8_t link_ctrl_getc(uint8_t *ch);

/*==============================================================================
 *  ★ 控制面读一行
 *
 *  做了什么：逐字节收到 CR 或 LF 为止，行长超过缓冲区就整行作废。
 *  为什么逐字节：换行位置不定，按整块收还得自己找边界；控制面每字节 86.8 us，
 *          逐字节读的开销远小于这个间隔，不会丢。
 *  影响什么：最多阻塞 timeout_ms；返回 LINK_OK / LINK_ERR_TIMEOUT / LINK_ERR_NOACK。
 *  怎么验证：对端回 "PONG 12\r\n" 时应得到 "PONG 12"。
 *============================================================================*/

static Link_Ret_t link_ctrl_read_line(char *out, uint16_t cap, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint16_t n  = 0u;
    uint8_t  over = 0u;
    uint8_t  ch;

    out[0] = '\0';

    for (;;)
    {
        uint32_t used = HAL_GetTick() - t0;

        if (used >= timeout_ms)
        {
            return LINK_ERR_TIMEOUT;
        }

        if (link_ctrl_getc(&ch) == 0u)
        {
            continue;       /* 环里还没字节，转一圈再看超时 */
        }

        if ((ch == '\r') || (ch == '\n'))
        {
            if (n == 0u)
            {
                continue;       /* 空行：多半是上一条的换行残留，跳过继续等 */
            }
            out[n] = '\0';
            return (over != 0u) ? LINK_ERR_NOACK : LINK_OK;
        }

        if ((uint32_t)(n + 1u) < (uint32_t)cap)
        {
            out[n] = (char)ch;
            n++;
        }
        else
        {
            over = 1u;          /* 超长：继续读到行尾，但这一行不能用 */
        }
    }
}

/*==============================================================================
 *  ★ 控制面非阻塞取一个字节（从中断环里取）
 *
 *  做了什么：环里有字节就取出来返回 1，没有立刻返回 0，顺手记 ctrl_rx。
 *  为什么从环取而不是读 DR：主循环约 2.8 ms 一轮，而一行 ACK 只有 1.04 ms
 *          （12 字节 × 10 bit / 115200 算得），直接读 DR 会 ORE 丢掉大半行。
 *  影响什么：只读 USART2 的环；中断只写 head，这里只动 tail。
 *  怎么验证：对端每秒发一行 ACK 时，LNK D 的 crx 每秒涨约 12。
 *============================================================================*/

static uint8_t link_ctrl_getc(uint8_t *ch)
{
    if (s_ctrl_tail == s_ctrl_head)
    {
        return 0u;
    }

    *ch = s_ctrl_ring[s_ctrl_tail];
    s_ctrl_tail = (uint16_t)((s_ctrl_tail + 1u) & LINK_CTRL_RING_MASK);
    s_stats.ctrl_rx++;

    return 1u;
}

/*==============================================================================
 *  ★ 解析一行控制面文本，只认 ACK <seq> <len>
 *
 *  做了什么：前缀不是 ACK 的行直接忽略（PONG / STAT / OK 共用这条通道）；
 *            是 ACK 就比对正在等的那一帧：序号与长度都对记 biz_ok，否则记 ack_bad。
 *  为什么按前缀匹配：控制面是好几种回包共用，等"正好是 ACK"会把 PONG 判成错行。
 *  影响什么：只改 s_stats 的 biz_ok / biz_ack_bad，不碰自测的 frames_*。
 *  怎么验证：对端回 ACK 7 32 时 biz_ok 加一；回 ACK 9 32 时 biz_ack_bad 加一。
 *============================================================================*/

static void link_biz_on_line(const char *line)
{
    uint32_t seq = 0u;
    uint32_t len = 0u;
    uint8_t  digits = 0u;
    const char *p = line;

    if ((p[0] != 'A') || (p[1] != 'C') || (p[2] != 'K') || (p[3] != ' '))
    {
        return;
    }
    p += 4u;

    while ((*p >= '0') && (*p <= '9'))
    {
        seq = (seq * 10u) + (uint32_t)(*p - '0');
        p++;
        digits++;
    }
    if ((digits == 0u) || (*p != ' '))
    {
        return;
    }
    p++;
    digits = 0u;

    while ((*p >= '0') && (*p <= '9'))
    {
        len = (len * 10u) + (uint32_t)(*p - '0');
        p++;
        digits++;
    }
    if (digits == 0u)
    {
        return;
    }

    if ((s_stats.biz_pending != 0u) &&
        (seq == (uint32_t)s_biz_pending_seq) &&
        (len == (uint32_t)LINK_PAYLOAD_LEN))
    {
        s_stats.biz_pending = 0u;
        s_stats.biz_ok++;
        s_stats.last_err = (uint8_t)LINK_OK;
    }
    else
    {
        /* 没有待确认帧，或序号长度对不上：记一次异常，不改变待确认状态 */
        s_stats.biz_ack_bad++;
    }
}

/*==============================================================================
 *  ★ 把控制面已经到的字节拼成行，逐行交给 ACK 解析
 *
 *  做了什么：非阻塞取空 USART2 的 RXNE，按 CR 或 LF 切行，超长行整行作废。
 *  为什么自己拼行：对端的一行可能分几次到，同时 PONG 之类的行也会插进来，
 *          必须按换行边界切，不能假设"读一次就是一行"。
 *  影响什么：只改 biz_ok / biz_ack_bad；没帧在等时这个函数根本不会被调用。
 *  怎么验证：对端发 PONG 与 ACK 混着来，biz_ok 只对 ACK 计数，PONG 被忽略。
 *============================================================================*/

static void link_biz_drain_ack(void)
{
    uint8_t ch;

    while (link_ctrl_getc(&ch) != 0u)
    {
        if ((ch == '\r') || (ch == '\n'))
        {
            if (s_ack_line_n != 0u)
            {
                s_ack_line[s_ack_line_n] = '\0';
                if (s_ack_line_over == 0u)
                {
                    link_biz_on_line(s_ack_line);
                }
                s_stats.ctrl_line++;
                s_ack_line_n    = 0u;
                s_ack_line_over = 0u;
            }
            continue;
        }

        if (s_ack_line_n < (uint16_t)(LINK_CTRL_LINE_MAX - 1u))
        {
            s_ack_line[s_ack_line_n] = (char)ch;
            s_ack_line_n++;
        }
        else
        {
            s_ack_line_over = 1u;
        }
    }
}

/*==============================================================================
 *  ★ USART2 接收中断：把控制面字节推进环
 *
 *  做了什么：RXNE 或 ORE 任一置位就读一次 DR（先读 SR 再读 DR，两个标志一起清），
 *            正常字节进环，环满只计数不覆盖旧数据。
 *  为什么不在中断里解析：中断只搬字节，拼行和判 ACK 仍放在主循环，
 *            ISR 里不做除法、不碰业务状态，执行时间可预期。
 *  影响什么：环满时丢新字节并记 ctrl_ore；不覆盖尚未读走的数据。
 *  怎么验证：LNK D 的 crx 每秒涨一行 ACK 的字节数，cre 应为 0。
 *============================================================================*/

void USART2_IRQHandler(void)
{
    uint32_t sr = s_huart2.Instance->SR;

    if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u)
    {
        uint8_t  ch   = (uint8_t)(s_huart2.Instance->DR & 0xFFu);
        uint16_t next = (uint16_t)((s_ctrl_head + 1u) & LINK_CTRL_RING_MASK);

        if (next != s_ctrl_tail)
        {
            s_ctrl_ring[s_ctrl_head] = ch;
            s_ctrl_head = next;
        }
        else
        {
            s_stats.ctrl_ore++;
        }

        if ((sr & USART_SR_ORE) != 0u)
        {
            s_stats.ctrl_ore++;
        }
    }
}

/*==============================================================================
 *  ★ 打开 USART2 的接收中断
 *
 *  做了什么：清环、清 ORE、开 RXNEIE、配 NVIC 并使能 USART2 中断。
 *  为什么优先级 6：与 USART6 一致；FreeRTOSConfig.h 的
 *          configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5，6 号更"低"，
 *          而本 ISR 不调用任何 FreeRTOS API，不会被临界区挡住。
 *  影响什么：只影响 USART2；HAL 的阻塞读不再用于控制面（会与中断抢字节）。
 *  怎么验证：LNK P 仍回 OK；LNK D 的 crx 随 ACK 到账增加。
 *============================================================================*/

static void link_ctrl_rx_start(void)
{
    s_ctrl_head = 0u;
    s_ctrl_tail = 0u;

    __HAL_UART_CLEAR_OREFLAG(&s_huart2);
    __HAL_UART_ENABLE_IT(&s_huart2, UART_IT_RXNE);

    HAL_NVIC_SetPriority(USART2_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}
/*==============================================================================
 *  ★ 判 "OK" 应答
 *
 *  做了什么：行首必须是 OK 且后面跟空格或行尾；带数字就把数字取出来。
 *  为什么连数字一起判：契约写的是 "OK <n>"，只认前缀的话，
 *          对端答 "OK 115200" 而本机要切到 921600 也会被当成成功。
 *  影响什么：解析失败只表示"没带数字"，不当错误，避免对端省略数字时判死链路。
 *  怎么验证：对端回 "OK 921600" 通过，"OK 4800" 或不带 OK 的行走 NOACK。
 *============================================================================*/

static uint8_t link_check_ok(const char *line, uint32_t *num, uint8_t *has_num)
{
    const char *p = line;

    *has_num = 0u;

    if ((p[0] != 'O') || (p[1] != 'K'))
    {
        return 0u;
    }
    p += 2u;

    if ((*p != '\0') && (*p != ' '))
    {
        return 0u;              /* "OKx" 不算 OK */
    }
    while (*p == ' ')
    {
        p++;
    }

    if ((*p >= '0') && (*p <= '9'))
    {
        uint32_t v = 0u;
        while ((*p >= '0') && (*p <= '9'))
        {
            v = (v * 10u) + (uint32_t)(*p - '0');
            p++;
        }
        *num = v;
        *has_num = 1u;
    }

    return 1u;
}

/*==============================================================================
 *  ★ 允许的波特率
 *
 *  做了什么：只放行 link_esp.h 里给出的阶梯：115200 / 921600 / 2000000 / 4000000。
 *  为什么只放这四个：头文件按 84 MHz / (8 * USARTDIV) 逐档算过，
 *          921600 偏 +0.16%、2000000 与 4000000 精确，其它值没有算过精度。
 *  影响什么：其它值一律返回 LINK_ERR_PARAM，不碰任何外设。
 *  怎么验证：Link_SetBaud(4800) 返回 LINK_ERR_PARAM，对端不收到任何字节。
 *============================================================================*/

static uint8_t link_baud_valid(uint32_t baud)
{
    if ((baud == 115200u) || (baud == 921600u) ||
        (baud == 2000000u) || (baud == 4000000u))
    {
        return 1u;
    }
    return 0u;
}

/*==============================================================================
 *  ★ 对外接口：初始化
 *
 *  做了什么：开 USART6 与 USART2 的时钟和对应 GPIO 时钟，把 PC6/PC7 配成 AF8、
 *            PA2/PA3 配成 AF7，按 115200 与 OVER8 初始化两路，清统计、开 DWT。
 *  为什么 OVER8：84 MHz / (8 * 2.625) = 4.000 Mbaud，只有 OVER8 才有 1/8 的小数位；
 *          OVER16 的 USARTDIV = 1.3125 只能取 1 或 2，落不到 4 Mbaud。
 *  影响什么：占用四个引脚与两个外设；上电打印一行；不动 usart.c 和其它外设。
 *  怎么验证：BRR 手算，4 Mbaud 时 84e6*25/(2*4e6)=262.5 取 262，
 *          尾数 2、小数 5，BRR = 0x25；串口打印 [LINK] init ok。
 *============================================================================*/

HAL_StatusTypeDef Link_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* 数据面 USART6：PC6 = TX，PC7 = RX，AF8 */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* 控制面 USART2：PA2 = TX，PA3 = RX，AF7 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    if (link_uart_open(&s_huart6, USART6, LINK_BAUD_DEFAULT) != HAL_OK)
    {
        printf("[LINK] init FAIL, usart6\r\n");
        return HAL_ERROR;
    }

    if (link_uart_open(&s_huart2, USART2, LINK_BAUD_CTRL) != HAL_OK)
    {
        printf("[LINK] init FAIL, usart2\r\n");
        return HAL_ERROR;
    }

    link_ctrl_rx_start();       /* 开控制面接收中断：PONG 和 ACK 都靠它 */

    /* ★ 数据面接收按 LINK_RX_MODE 挂中断（2026-11-30 三代并存）
     * · 优先级 6：低于 CAN（5），高于 SDIO（14），ISR 里不调 FreeRTOS API
     * · 对应 FreeRTOSConfig.h 的 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5
     *
     * · 第一代轮询不开数据面中断；第三代多开 DMA2 Stream 1 的向量，USART6 照旧
     * · HAL_UART_Init 会关接收中断和 DMAR，改速率之后要重新挂，见 Link_SetBaud
     */
#if (LINK_RX_MODE != 0)
    HAL_NVIC_SetPriority(USART6_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
#endif
#if (LINK_RX_MODE == 2)
    HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
#endif
    link_rx_arm();

    /* DWT 周期计数：round_us 要靠它才有微秒分辨率。
     * 这里只置使能位，不把 CYCCNT 归零，免得打断 sd_log.c / net_up.c 已有的探针。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;

    s_hclk_mhz = (uint16_t)(HAL_RCC_GetHCLKFreq() / 1000000u);
    if (s_hclk_mhz == 0u)
    {
        s_hclk_mhz = 168u;      /* 兜底：SystemClock_Config 里 HSE 8M /8 *336 /2 = 168 MHz */
    }

    (void)memset(&s_stats, 0, sizeof(s_stats));
    s_stats.baud = LINK_BAUD_DEFAULT;

    s_seq    = 0u;
    s_rx_len = 0u;
    s_inited = 1u;

    printf("[LINK] init ok, data=%lu ctrl=%lu\r\n",
           (unsigned long)LINK_BAUD_DEFAULT, (unsigned long)LINK_BAUD_CTRL);

    return HAL_OK;
}

/*==============================================================================
 *  ★ 对外接口：开始一轮数据面自测
 *
 *  做了什么：清空统计、记下计划帧数、置 running，然后立刻返回。
 *  为什么不在这一句里跑完：主循环一圈最坏 53 ms（2026-11-28 实测 uic = 100.2 ms
 *          是首屏绘制、稳态 lmax 58.7 ms），再卡住会拖慢刷屏和 SD 落盘。
 *  影响什么：会清掉 ctrl_* 那一半计数，契约里写明统计由本函数清零。
 *  怎么验证：连调两次，第二次返回 LINK_ERR_BUSY。
 *============================================================================*/

Link_Ret_t Link_StartSelfTest(uint16_t frames)
{
    if (s_inited == 0u)
    {
        return LINK_ERR_INIT;
    }
    if (frames == 0u)
    {
        return LINK_ERR_PARAM;
    }
    if (s_stats.running != 0u)
    {
        return LINK_ERR_BUSY;
    }

    /* ★ 2026-11-30 加：清统计之前先把业务帧计数存出来
     * · 为什么：业务帧一秒一帧的累计不该被一次自测抹掉，抹掉就看不出它还在发
     * · 代价：7 个局部变量和两次赋值，只在 LNK N 进来时执行一次
     */
    {
        uint32_t biz_sent    = s_stats.biz_sent;
        uint32_t biz_ok      = s_stats.biz_ok;
        uint32_t biz_lost    = s_stats.biz_lost;
        uint32_t biz_ack_bad = s_stats.biz_ack_bad;
        uint32_t biz_busy    = s_stats.biz_busy;
        uint32_t biz_tx_err  = s_stats.biz_tx_err;
        uint8_t  biz_pending = s_stats.biz_pending;

        (void)memset(&s_stats, 0, sizeof(s_stats));

        s_stats.biz_sent    = biz_sent;
        s_stats.biz_ok      = biz_ok;
        s_stats.biz_lost    = biz_lost;
        s_stats.biz_ack_bad = biz_ack_bad;
        s_stats.biz_busy    = biz_busy;
        s_stats.biz_tx_err  = biz_tx_err;
        s_stats.biz_pending = 0u;

        /* 自测占线期间业务帧本来就不发；在等的那一帧算一次丢失，别留悬案 */
        if (biz_pending != 0u)
        {
            s_stats.biz_lost++;
        }

        s_ack_line_n    = 0u;
        s_ack_line_over = 0u;
        s_ctrl_tail     = s_ctrl_head;  /* 清掉自测开始前残留的控制面字节 */
    }

    s_stats.frames_planned = (uint32_t)frames;
    s_stats.baud           = (uint32_t)s_huart6.Init.BaudRate;
    s_stats.last_ms        = HAL_GetTick();
    s_stats.running        = 1u;

    s_seq    = 0u;
    s_rx_len = 0u;
    link_rx_flush();

    return LINK_OK;
}

/*==============================================================================
 *  ★ 对外接口：改数据面速率
 *
 *  做了什么：核对速率是否在允许表里，控制面发 BAUD <n>，等到 OK <n>，
 *            再把 USART6 重开成新速率；控制面始终留在 115200。
 *  为什么必须先等 ACK：两边同时改速率，谁先改谁就听不到对方，
 *          只有"对端确认之后再改本地"这个顺序能保住链路。
 *  影响什么：阻塞最多约 100 ms 加发一行的 1.3 ms，远小于头文件给的 200 ms 上限。
 *  怎么验证：115200 下发 921600 返回 LINK_OK 后，控制面再 PING 仍应通，
 *          且 stats.baud 变成 921600。
 *============================================================================*/

Link_Ret_t Link_SetBaud(uint32_t baud)
{
    char       cmd[20];
    char       line[LINK_CTRL_LINE_MAX];
    uint32_t   echo = 0u;
    uint32_t   t0;
    uint8_t    has_echo = 0u;
    Link_Ret_t ret;

    if (s_inited == 0u)
    {
        return LINK_ERR_INIT;
    }
    if (link_baud_valid(baud) == 0u)
    {
        s_stats.last_err = (uint8_t)LINK_ERR_PARAM;
        return LINK_ERR_PARAM;
    }

    link_drain(&s_huart2);

    (void)snprintf(cmd, sizeof(cmd), "%s %lu\r\n", LINK_CMD_BAUD, (unsigned long)baud);

    if (link_ctrl_send(cmd) != HAL_OK)
    {
        s_stats.last_err = (uint8_t)LINK_ERR_TIMEOUT;
        return LINK_ERR_TIMEOUT;
    }

    /* ★ 2026-11-30 改：按前缀找 OK，允许业务帧的 ACK 行插队
     * 做什么：在 100 ms 窗口里逐行找以 OK 开头的应答，别的行跳过
     * 为什么：ACK 和 OK 共用控制面发送方向，ACK 可能排在 OK 前面
     * 影响什么：超时上限仍是 LINK_CTRL_ACK_MS，只是不会因为一行 ACK 就判死
     * 怎么验证：每秒都有 ACK 时，LNK B 115200 应稳定回 ret=OK
     */
    t0 = HAL_GetTick();
    for (;;)
    {
        uint32_t used = HAL_GetTick() - t0;

        if (used >= LINK_CTRL_ACK_MS)
        {
            s_stats.last_err = (uint8_t)LINK_ERR_TIMEOUT;
            return LINK_ERR_TIMEOUT;
        }

        ret = link_ctrl_read_line(line, (uint16_t)sizeof(line), LINK_CTRL_ACK_MS - used);
        if (ret == LINK_ERR_TIMEOUT)
        {
            s_stats.last_err = (uint8_t)LINK_ERR_TIMEOUT;
            return LINK_ERR_TIMEOUT;
        }
        if (ret != LINK_OK)
        {
            continue;               /* 超长行：整行作废，继续等 */
        }
        if (link_check_ok(line, &echo, &has_echo) == 0u)
        {
            continue;               /* ACK / STAT 等插队行，继续等 OK */
        }

        /* 应答里带了数字就核对：对端说 OK 的速率必须就是我们要切的速率 */
        if ((has_echo != 0u) && (echo != baud))
        {
            s_stats.last_err = (uint8_t)LINK_ERR_NOACK;
            return LINK_ERR_NOACK;
        }
        break;
    }

    if (link_uart_open(&s_huart6, USART6, baud) != HAL_OK)
    {
        s_stats.last_err = (uint8_t)LINK_ERR_INIT;
        return LINK_ERR_INIT;
    }

    link_drain(&s_huart6);
    link_rx_arm();      /* HAL_UART_Init 会关接收中断，重开 UART 之后必须重新挂 */

    s_stats.baud     = baud;
    s_stats.last_err = (uint8_t)LINK_OK;

    return LINK_OK;
}

/*==============================================================================
 *  ★ 对外接口：控制面单次 PING
 *
 *  做了什么：清掉控制面残字节，发一行 PING，等一行以 PONG 开头的应答。
 *  为什么单独留这个入口：数据面挂了要靠它判断是整条链路没了，
 *          还是只有数据面出问题，两种情况处理方式不同。
 *  影响什么：阻塞最多 20 ms；累加 ctrl_ok / ctrl_bad / ctrl_lost。
 *  怎么验证：对端正常时 ctrl_ok 加一；拔掉 PA3 时 ctrl_lost 加一。
 *============================================================================*/

Link_Ret_t Link_PingCtrl(void)
{
    char       line[LINK_CTRL_LINE_MAX];
    uint32_t   t0;
    uint8_t    seen_other = 0u;
    Link_Ret_t ret;

    if (s_inited == 0u)
    {
        return LINK_ERR_INIT;
    }

    link_drain(&s_huart2);

    if (link_ctrl_send(LINK_CMD_PING "\r\n") != HAL_OK)
    {
        s_stats.ctrl_lost++;
        s_stats.last_err = (uint8_t)LINK_ERR_TIMEOUT;
        return LINK_ERR_TIMEOUT;
    }

    /* ★ 2026-11-30 改：按前缀找 PONG，允许业务帧的 ACK 行插队
     * 做什么：把 20 ms 窗口里到的行逐条看，碰到 PONG 才算成功
     * 为什么：控制面同时跑 ACK，ACK 可能正好排在 PONG 前面，只读一行会误判 NOACK
     * 影响什么：超时上限仍是 LINK_FRAME_TIMEOUT_MS；见过的非 PONG 行只记一次 bad
     * 怎么验证：每秒都有 ACK 时连发 LNK P，应稳定回 ret=OK
     */
    t0 = HAL_GetTick();
    for (;;)
    {
        uint32_t used = HAL_GetTick() - t0;

        if (used >= LINK_FRAME_TIMEOUT_MS)
        {
            break;
        }

        ret = link_ctrl_read_line(line, (uint16_t)sizeof(line),
                                  LINK_FRAME_TIMEOUT_MS - used);
        if (ret == LINK_ERR_TIMEOUT)
        {
            break;
        }
        if ((ret == LINK_OK) &&
            (strncmp(line, LINK_REPLY_PONG, strlen(LINK_REPLY_PONG)) == 0))
        {
            s_stats.ctrl_ok++;
            s_stats.last_err = (uint8_t)LINK_OK;
            return LINK_OK;
        }

        seen_other = 1u;        /* ACK / STAT 等插队行，继续等 PONG */
    }

    if (seen_other != 0u)
    {
        s_stats.ctrl_bad++;
        s_stats.last_err = (uint8_t)LINK_ERR_NOACK;
        return LINK_ERR_NOACK;
    }

    s_stats.ctrl_lost++;
    s_stats.last_err = (uint8_t)LINK_ERR_TIMEOUT;
    return LINK_ERR_TIMEOUT;
}

/*==============================================================================
 *  ★ 对外接口：发一帧业务数据
 *
 *  做了什么：用 s_seq 组一帧、把 32 字节 payload 抄进去、算 CRC、整帧发出去；
 *            发完只置"等 ACK"标志，不在这里等对端回话。
 *  为什么不等 ACK：等一行应答最多 20 ms（LINK_FRAME_TIMEOUT_MS），
 *            会把刷屏和 SD 落盘一起拖住；ACK 是异步的，交给 Link_Poll 收。
 *  影响什么：自测在跑时返回 LINK_ERR_BUSY，调用方跳过这一秒；
 *            发送本身阻塞到发完，115200 下 3.3 ms，4 Mbaud 下约 0.1 ms。
 *  怎么验证：每秒调一次，LNK 的 bsent 每秒加一；对端回 ACK 后 bok 每秒加一。
 *============================================================================*/

Link_Ret_t Link_SendPayload(const uint8_t *payload32)
{
    if (s_inited == 0u)
    {
        return LINK_ERR_INIT;
    }
    if (payload32 == NULL)
    {
        return LINK_ERR_PARAM;
    }
    if (s_stats.running != 0u)
    {
        s_stats.biz_busy++;
        return LINK_ERR_BUSY;
    }

    link_frame_fill(s_tx, s_seq, payload32);

    if (HAL_UART_Transmit(&s_huart6, s_tx, (uint16_t)LINK_FRAME_LEN,
                          LINK_FRAME_TIMEOUT_MS) != HAL_OK)
    {
        s_seq++;
        s_stats.biz_tx_err++;
        s_stats.last_err = (uint8_t)LINK_ERR_TIMEOUT;
        return LINK_ERR_TIMEOUT;
    }

    s_stats.bytes_sent += (uint32_t)LINK_FRAME_LEN;
    s_stats.biz_sent++;

    s_biz_pending_seq   = s_seq;
    s_biz_pending_ms    = HAL_GetTick();
    s_stats.biz_pending = 1u;

    s_seq++;
    s_stats.last_err = (uint8_t)LINK_OK;

    return LINK_OK;
}

/*==============================================================================
 *  ★ 对外接口：主循环推进
 *
 *  做了什么：自测在跑时跑一帧；没在跑时顺手把业务帧的 ACK 收掉。
 *  为什么必须每圈调：自测靠它推进，调用间隔就是两帧之间的间隔；
 *          业务帧的 ACK 靠这里的空闲路径异步收，不在发送处等。
 *  影响什么：跑测时一圈最多多花约 20 ms；空闲且没有业务帧等 ACK 时只有一次比较。
 *  怎么验证：自测后 frames_sent 每圈涨一；业务帧发完 10 ms 内 biz_ok 加一。
 *============================================================================*/

void Link_Poll(void)
{
    if (s_stats.running == 0u)
    {
        /* ★ 2026-11-30 加：空闲时收业务帧的 ACK
         * · 只有一帧在等才读控制面，平时仍然只有一次比较
         * · 500 ms 没等到记一次 lost，不重发：下一秒本来就有新帧
         */
        if (s_stats.biz_pending != 0u)
        {
            link_biz_drain_ack();

            if ((s_stats.biz_pending != 0u) &&
                ((HAL_GetTick() - s_biz_pending_ms) >= LINK_BIZ_ACK_MS))
            {
                s_stats.biz_pending = 0u;
                s_stats.biz_lost++;
                s_stats.last_err = (uint8_t)LINK_ERR_TIMEOUT;
            }
        }
        return;
    }

    (void)link_round();

    /* 一轮只产生一个结论，三者之和就是已经跑完的帧数，与发送成功与否无关 */
    if ((s_stats.frames_ok + s_stats.frames_bad + s_stats.frames_lost) >=
        s_stats.frames_planned)
    {
        s_stats.running = 0u;
        s_stats.last_ms = HAL_GetTick();
    }
}

/*==============================================================================
 *  ★ 对外接口：统计与错误名
 *
 *  做了什么：返回内部统计结构的只读指针；把 Link_Ret_t 转成短字符串。
 *  为什么用指针：统计每圈都在变，拷贝一份给调用方只会看到旧值。
 *  影响什么：调用方不得改这块内存；字符串是常量，不需要释放。
 *  怎么验证：TCP 的 LNK 命令打印出来的字段应与串口日志一致。
 *============================================================================*/

const Link_Stats_t *Link_GetStats(void)
{
    return &s_stats;
}

const char *Link_ErrName(uint8_t code)
{
    switch (code)
    {
        case (uint8_t)LINK_OK:          return "OK";
        case (uint8_t)LINK_ERR_PARAM:   return "PARAM";
        case (uint8_t)LINK_ERR_BUSY:    return "BUSY";
        case (uint8_t)LINK_ERR_INIT:    return "INIT";
        case (uint8_t)LINK_ERR_TIMEOUT: return "TIMEOUT";
        case (uint8_t)LINK_ERR_NOACK:   return "NOACK";
        default:                        return "?";
    }
}

/*==============================================================================
 *  ★ 已知限制
 *
 *  · 数据面接收有三代，默认 LINK_RX_MODE = 2（DMA 循环加 IDLE，4096 字节）。
 *    第一代轮询的 4 Mbaud 余量最薄：相邻两字节只有 2.5 us（10 bit / 4e6 算得），
 *    只作对比基线；第二代字节中断在 2 Mbaud 带负载下跑 3.3 s 就触发看门狗复位，
 *    2026-11-30 实测 rst=PIN+IWDG、boot 118 到 119，所以默认切到 2。
 *
 *  · CRC 覆盖区间取头文件的 LINK_CRC_OFF / LINK_CRC_LEN（偏移 0 起 36 字节，含帧头），
 *    本文件不另写一份；改口径只动头文件那两行，收发两侧同步改。
 *
 *  · Link_SetBaud 不改控制面速率，这是契约规定；控制面永远 115200，
 *    数据面速率跑飞了还能靠它救回来。
 *============================================================================*/
