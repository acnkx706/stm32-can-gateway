/*==============================================================================
 *  tof.c  ToF 激光测距模块（Modbus RTU 从站）—— USART3 主站驱动
 *
 *  ★ 做了什么
 *    · 配 USART3：PB10=TX、PB11=RX、AF7、9600 8N1（OVER16）
 *    · 自己接管 USART3 中断：收字节进 64 字节环，发请求靠发送空中断逐字节送
 *    · Tof_Poll() 是非阻塞状态机：空闲 → 发请求 → 等回包 → 校验 → 回空闲
 *    · 开机第一轮读版本（寄存器 0），之后每轮读寄存器 3~7
 *    · 成功采样时刷新 last_ok_tick，并往设备表登记 TOF-1
 *
 *  ★ 为什么不走 HAL 的串口中断接收
 *    本工程 link_esp.c 已经定义了全局的 HAL_UART_RxCpltCallback 与
 *    HAL_UART_ErrorCallback，并且按 Instance 只认 USART6；USART3 若调
 *    HAL_UART_Receive_IT，回调会被那边直接 return 掉，字节进不了我们的环。
 *    所以这里在 USART3_IRQHandler 里直接读 DR，收发都不经过 HAL 的 IT 状态机。
 *
 *  ★ 影响什么
 *    占 PB10 / PB11 和 USART3 一个中断向量（优先级 6，与 USART6 相同）；
 *    USART3_IRQHandler 以前在本工程里没有定义过，不与任何现有入口冲突。
 *    轮询周期 200 ms 时每 200 ms 一次事务，每次占用主循环微秒级。
 *
 *  ★ 怎么验证
 *    · 编译 0 Error / 18 Warning（LVGL 基线）
 *    · TCP 发 TOF：dist 在 50~4000、age 小于 300、req 每 200 ms 加一
 *    · 手指挡探头，dist 变小；移开恢复
 *    · 拔掉模块：100 ms 后 to 开始涨，连续 5 次后 p 变 5000，age 停在 300 以上
 *============================================================================*/

#include "tof.h"
#include "mb_master.h"

#include "main.h"
#include "gw_dev.h"

#include <stdio.h>
#include <string.h>

/*==============================================================================
 *  ★ 模块静态状态（全部静态，不用 malloc）
 *============================================================================*/

static UART_HandleTypeDef s_huart3;
static uint8_t            s_inited;
static uint8_t            s_init_ok;
static Tof_Probe_t        s_res;
static Tof_Stats_t        s_stats;

/* ★ 当前从站描述（2026-11-30 从写死的常量抽出）
 *
 * 做了什么：地址、功能码、寄存器块、周期、两种超时、退避都从这里读。
 * 为什么：下一步要多从站，主站代码不能再写死某台设备。
 * 影响什么：运行期只改 poll_ms（TOFP 命令），其余字段不动。
 * 怎么验证：TCP 发 MB，回包应逐项等于这里的初值。
 */
static Mbm_Slave_t        s_mb =
{
    .addr            = (uint8_t)TOF_ADDR,
    .fc              = MBM_FC_READ_HOLDING,
    .reg             = TOF_DIST_REG,
    .cnt             = TOF_DIST_CNT,
    .poll_ms         = TOF_POLL_MS,
    .tx_timeout_ms   = TOF_TX_TIMEOUT_MS,
    .gap_ms          = TOF_GAP_MS,
    .resp_timeout_ms = TOF_REQ_TIMEOUT_MS,
    .fail_backoff    = TOF_FAIL_BACKOFF,
    .backoff_ms      = TOF_BACKOFF_MS
};

/* 接收环：中断写 head，主循环写 tail */
static volatile uint8_t  s_ring[TOF_RING_LEN];
static volatile uint8_t  s_head;
static volatile uint8_t  s_tail;
static volatile uint32_t s_drop;
static volatile uint32_t s_ore;

/* 发送：状态机填好 s_tx 后打开 TXEIE，中断逐字节送出 */
static uint8_t           s_tx[8];
static uint8_t           s_tx_len;
static uint8_t           s_tx_idx;
static volatile uint8_t  s_tx_done;

/* 收帧窗口 */
static uint8_t           s_frame[TOF_FRAME_MAX];
static uint8_t           s_frame_len;
static uint8_t           s_frame_total;     /* 0 = 还不知道总长 */
static uint8_t           s_expect_bc;       /* 本轮期望的字节数（应答第 3 字节） */

/* 从应答数据区按块内偏移取一个 16 位大端值
 * 数据区从 s_frame[3] 开始，总长已由 s_expect_bc 校验过 */
#define TOF_DAT16(ofs) ((uint16_t)(((uint16_t)s_frame[3u + (ofs)] << 8u) | \
                                   (uint16_t)s_frame[4u + (ofs)]))

/* 状态机 */
static uint8_t           s_state;
static uint8_t           s_step;            /* 0 = 读版本，1 = 读 3~7 */
static uint8_t           s_ver_tries;
static uint32_t          s_t_start;         /* 本轮开始时刻 */
static uint32_t          s_t_mark;          /* 发送完成时刻，绝对超时从这里算 */
static uint32_t          s_t_last;          /* 最近收到一个字节的时刻，帧间隔超时用 */
static uint32_t          s_next;            /* 下一轮允许开始的时刻 */
/* 2026-11-30：轮询周期已移到 s_mb.poll_ms，原 s_want_ms 删除 */
static volatile uint32_t s_txq;             /* 写进 DR 的字节数 */
static volatile uint32_t s_txd;             /* 发送序列走完的次数 */
static volatile uint32_t s_isr;             /* USART3 中断进入次数 */

/*==============================================================================
 *  ★ CRC16/Modbus
 *
 *  做了什么：poly 0xA001（反向表示）、初值 0xFFFF、输入输出都不反射，
 *            返回的 16 位里低字节先上线。
 *  为什么自己写：只有收发两侧共用同一份实现，才不会出现库版本差异。
 *  影响什么：纯计算，无全局状态，可重入。
 *  怎么验证：见 tof.h 末尾的四组自测向量，与协议文档第五节的实测字节一致。
 *============================================================================*/

uint16_t Tof_Crc16(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t  b;

    for (i = 0u; i < len; i++)
    {
        crc ^= (uint16_t)p[i];
        for (b = 0u; b < 8u; b++)
        {
            if ((crc & 0x0001u) != 0u)
            {
                crc = (uint16_t)((crc >> 1u) ^ 0xA001u);
            }
            else
            {
                crc = (uint16_t)(crc >> 1u);
            }
        }
    }

    return crc;
}

/*==============================================================================
 *  ★ 环形缓冲
 *
 *  做什么：中断侧只推 head，主循环侧只推 tail，单生产者单消费者，不需要关中断。
 *  为什么用环：9600 下一字节 1.04 ms，主循环被 LVGL 拖住几十毫秒也不会丢字节。
 *  影响什么：满的时候丢新字节并记 drop，不会覆盖还没处理的数据。
 *  怎么验证：TOF 回包里 drop 与 ore 应为 0。
 *============================================================================*/

static void tof_ring_push(uint8_t v)
{
    uint8_t next = (uint8_t)((s_head + 1u) & (uint8_t)(TOF_RING_LEN - 1u));

    if (next == s_tail)
    {
        s_drop++;
        return;
    }

    s_ring[s_head] = v;
    s_head = next;
}

static uint8_t tof_ring_pop(uint8_t *out)
{
    if (s_tail == s_head)
    {
        return 0u;
    }

    *out   = s_ring[s_tail];
    s_tail = (uint8_t)((s_tail + 1u) & (uint8_t)(TOF_RING_LEN - 1u));
    return 1u;
}

static void tof_ring_flush(void)
{
    s_tail = s_head;
}

/*==============================================================================
 *  ★ USART3 中断入口
 *
 *  做了什么：RXNE 时把 DR 读进环（同时清 ORE）；TXE 且发送中断打开时送下一个字节。
 *  为什么自己写而不交给 HAL：HAL 的接收回调被 link_esp.c 占用了，见文件头说明。
 *  影响什么：占 USART3 中断；每字节一次，9600 下约 1 ms 一次，开销可忽略。
 *  怎么验证：TOF 的 ore / drop 应为 0，n 应等于应答帧长。
 *============================================================================*/

void USART3_IRQHandler(void)
{
    uint32_t sr = USART3->SR;

    s_isr++;

    if ((sr & (uint32_t)(USART_SR_RXNE | USART_SR_ORE)) != 0u)
    {
        /* 读 SR 再读 DR 是清 ORE/NE/FE/PE 的标准序列 */
        uint8_t v = (uint8_t)(USART3->DR & 0x00FFu);

        if ((sr & USART_SR_ORE) != 0u)
        {
            s_ore++;
        }
        if ((sr & USART_SR_RXNE) != 0u)
        {
            tof_ring_push(v);
        }
    }

    if (((sr & USART_SR_TXE) != 0u) && ((USART3->CR1 & USART_CR1_TXEIE) != 0u))
    {
        if (s_tx_idx < s_tx_len)
        {
            USART3->DR = s_tx[s_tx_idx];
            s_tx_idx++;
            s_txq++;
        }
        else
        {
            /* 最后一个字节已经写进 DR，关掉发送中断 */
            USART3->CR1 &= (uint32_t)(~USART_CR1_TXEIE);
            s_tx_done = 1u;
            s_txd++;
        }
    }
}

/*==============================================================================
 *  ★ 配置 USART3 硬件（GPIO + 外设 + 中断）
 *
 *  做了什么：开时钟、配 PB10/PB11 为 AF7、9600 8N1 OVER16、打开 RXNE 中断。
 *  为什么单独抽出来：连续失败时要能重配一次，用来区分"引脚被谁改回去了"
 *    和"模块自己不回"。只初始化时配一次的话，这两种情况在现象上分不开。
 *  影响什么：会重写 CR1，把 RXNEIE 清掉，所以必须在本函数末尾重新打开它。
 *  怎么验证：TOF 的 io=/uart= 快照里 MODER 的 PB10/PB11 应为 10、AFR1 应为 77。
 *============================================================================*/

static HAL_StatusTypeDef tof_hw_config(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &gpio);

    s_huart3.Instance          = USART3;
    s_huart3.Init.BaudRate     = TOF_BAUD;
    s_huart3.Init.WordLength   = UART_WORDLENGTH_8B;
    s_huart3.Init.StopBits     = UART_STOPBITS_1;
    s_huart3.Init.Parity       = UART_PARITY_NONE;
    s_huart3.Init.Mode         = UART_MODE_TX_RX;
    s_huart3.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    s_huart3.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&s_huart3) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* HAL_UART_Init 会重配 CR1 的配置位。这里统一在它之后打开接收中断，
     * 让"首次初始化"和"重配"走同一条路，不依赖 HAL 到底保留了哪几位。 */
    __HAL_UART_ENABLE_IT(&s_huart3, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART3_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    return HAL_OK;
}

void Tof_Init(void)
{
    if (s_inited != 0u)
    {
        return;
    }
    s_inited = 1u;

    if (tof_hw_config() != HAL_OK)
    {
        s_init_ok = 0u;
        s_stats.last_err = TOF_ERR_INIT;
        return;
    }

    s_state        = TOF_ST_IDLE;
    s_stats.state  = TOF_ST_IDLE;
    s_stats.period_ms = s_mb.poll_ms;
    s_stats.want_ms   = s_mb.poll_ms;
    s_stats.req    = 0u;
    s_stats.ok     = 0u;
    s_stats.crc_err = 0u;
    s_stats.timeout = 0u;
    s_stats.bad_len = 0u;
    s_stats.consec_fail = 0u;
    s_stats.last_err = TOF_ERR_NONE;

    s_step      = 0u;                 /* 第一轮先读版本 */
    s_ver_tries = 0u;
    s_next      = HAL_GetTick();      /* 第一轮立刻开始 */

    s_init_ok = 1u;
}

/*==============================================================================
 *  ★ 组请求帧
 *
 *  做什么：01 03 <reg_hi> <reg_lo> <cnt_hi> <cnt_lo> <crc_lo> <crc_hi>。
 *  为什么 CRC 现算而不写死常量：写死只能固定读同一个寄存器组，
 *            现算才能"读版本""读 3~7"共用一个函数。
 *  影响什么：只写 s_tx，不发出去。
 *  怎么验证：tof_build_req(3,5) 应得 01 03 00 03 00 05 75 C9。
 *============================================================================*/

static void tof_build_req(uint16_t reg, uint16_t cnt)
{
    uint16_t crc;

    s_tx[0] = (uint8_t)s_mb.addr;
    s_tx[1] = (uint8_t)s_mb.fc;
    s_tx[2] = (uint8_t)(reg >> 8u);
    s_tx[3] = (uint8_t)(reg & 0x00FFu);
    s_tx[4] = (uint8_t)(cnt >> 8u);
    s_tx[5] = (uint8_t)(cnt & 0x00FFu);

    crc = Tof_Crc16(s_tx, 6u);
    s_tx[6] = (uint8_t)(crc & 0x00FFu);      /* 低字节在前 */
    s_tx[7] = (uint8_t)(crc >> 8u);

    s_tx_len = 8u;
}

/*==============================================================================
 *  ★ 结束一轮并排下一轮
 *
 *  做什么：记错误码、加计数、按连续失败次数决定下一个周期、回空闲。
 *  为什么周期按"开始到开始"算：如果按"收完到下次开始"，一次 24 ms 的
 *            事务 24 ms 再加 200 ms 就变成 224 ms（4.5 Hz），周期就偏了。
 *  影响什么：写 s_state / s_stats；不影响 s_res 里已经公布的采样值。
 *  怎么验证：连续 5 次失败后 TOF 的 p 变成 5000，恢复成功后立刻回 40。
 *============================================================================*/

static void tof_finish(uint32_t now, uint8_t err)
{
    s_res.err        = err;
    s_stats.last_err = err;

    USART3->CR1 &= (uint32_t)(~USART_CR1_TXEIE);

    if (err == TOF_ERR_NONE)
    {
        s_stats.consec_fail = 0u;
        s_stats.period_ms   = s_mb.poll_ms;
    }
    else
    {
        if (err == TOF_ERR_TIMEOUT)      { s_stats.timeout++; }
        else if (err == TOF_ERR_CRC)     { s_stats.crc_err++; }
        else if (err == TOF_ERR_FORMAT)  { s_stats.bad_len++; }

        if (s_stats.consec_fail < 0xFFFFu)
        {
            s_stats.consec_fail++;
        }

        /* 读版本连续失败就不死磕，先去读距离 */
        if (s_step == 0u)
        {
            if (s_ver_tries < 0xFFu)
            {
                s_ver_tries++;
            }
            if (s_ver_tries >= TOF_VER_TRIES)
            {
                s_step = 1u;
            }
        }

        s_stats.period_ms = (s_stats.consec_fail >= s_mb.fail_backoff)
                            ? s_mb.backoff_ms : s_mb.poll_ms;
    }

    s_state       = TOF_ST_IDLE;
    s_stats.state = TOF_ST_IDLE;

    s_next = s_t_start + s_stats.period_ms;
    if ((int32_t)(s_next - now) <= 0)
    {
        s_next = now;
    }
}

/*==============================================================================
 *  ★ 校验一帧
 *
 *  做什么：先算 CRC，再按本轮的请求解数据；成功才刷新 last_ok_tick。
 *  为什么 last_ok_tick 只在这里刷新：它是屏幕判"数据还新鲜"的唯一证据，
 *            失败时刷新就等于把掉线说成"刚采到"。
 *  影响什么：写 s_res / s_stats；读 3~7 成功时还会往设备表登记。
 *  怎么验证：CRC 错的帧不应刷新 last_ok_tick，TOF 的 age 会继续增大。
 *============================================================================*/

static void tof_validate(uint32_t now)
{
    uint16_t crc_calc;
    uint16_t crc_rx;
    uint16_t dist;

    s_res.n = s_frame_len;
    (void)memcpy(s_res.raw, s_frame, sizeof(s_res.raw));

    crc_calc = Tof_Crc16(s_frame, (uint16_t)(s_frame_total - 2u));
    crc_rx   = (uint16_t)((uint16_t)s_frame[s_frame_total - 2u] |
                          ((uint16_t)s_frame[s_frame_total - 1u] << 8u));
    s_res.crc_ok = (uint8_t)((crc_calc == crc_rx) ? 1u : 0u);

    if (s_res.crc_ok == 0u)
    {
        tof_finish(now, TOF_ERR_CRC);
        return;
    }

    if (s_step == 0u)
    {
        /* 寄存器 0：版本号，2 字节数据，例如 00 65 = V1.01 = 101 */
        s_res.ver = (uint16_t)(((uint16_t)s_frame[3] << 8u) |
                               (uint16_t)s_frame[4]);
        s_step = 1u;                    /* 版本只读一次，之后只读 3~7 */
    }
    else
    {
        /* 寄存器 3~7 共 10 字节数据：距离、可信度、设置可信度、阈值、有效标志 */
        /* 数据从 s_frame[3] 开始，偏移相对本次请求的首寄存器 */
        dist = TOF_DAT16(TOF_OFS_DIST);

        s_res.dist_mm = dist;
        s_res.conf    = TOF_DAT16(TOF_OFS_CONF);
        s_res.valid   = (uint8_t)((TOF_DAT16(TOF_OFS_VALID) != 0u) ? 1u : 0u);

        GwDev_OnTof(dist);
    }

    s_res.modbus_ok = 1u;
    s_res.dt_ms     = (uint16_t)(now - s_t_start);
    s_res.last_ok_tick = now;           /* ★ 整份文件里唯一刷新它的地方 */

    s_stats.ok++;

    tof_finish(now, TOF_ERR_NONE);
}

/*==============================================================================
 *  ★ 收包推进
 *
 *  做什么：把环里的字节搬进窗口，帧头不对就丢一个字节重扫，
 *            攒够 3 字节算出总长，收满就校验，超时就结束。
 *  为什么不用"7 字节/15 字节定长"硬等：坏帧的字节数可能不同，
 *            先看应答第 3 字节的 bytecount 再定总长，错帧不会拖到超时。
 *  影响什么：只读环、写窗口；结束条件都走 tof_finish。
 *  怎么验证：故意改一字节数据，TOF 的 crc 计数加一而 n 仍是 15。
 *============================================================================*/

static void tof_service(uint32_t now)
{
    uint8_t b;

    while (tof_ring_pop(&b) != 0u)
    {
        if (s_frame_len >= (uint8_t)TOF_FRAME_MAX)
        {
            break;                      /* 窗口满：剩下的留给超时判错 */
        }
        s_frame[s_frame_len] = b;
        s_frame_len++;
        s_t_last = now;
    }

    /* 帧头重扫：从站地址或功能码不对就丢一个字节 */
    while ((s_frame_len >= 2u) &&
           ((s_frame[0] != (uint8_t)s_mb.addr) || (s_frame[1] != (uint8_t)s_mb.fc)))
    {
        (void)memmove(&s_frame[0], &s_frame[1], (size_t)(s_frame_len - 1u));
        s_frame_len--;
    }

    /* 攒到第 3 个字节才知道这帧多长：3 + bytecount + 2 */
    if ((s_frame_len >= 3u) && (s_frame_total == 0u))
    {
        if (s_frame[2] != s_expect_bc)
        {
            s_res.n = s_frame_len;
            tof_finish(now, TOF_ERR_FORMAT);
            return;
        }
        s_frame_total = (uint8_t)(3u + s_frame[2] + 2u);
    }

    /* 收满一帧就校验 */
    if ((s_frame_total != 0u) && (s_frame_len >= s_frame_total))
    {
        tof_validate(now);
        return;
    }

    /* 帧间隔超时：已经收到过字节，但 20 ms 没新字节，说明这一帧就到这里了 */
    if ((s_frame_len > 0u) && ((now - s_t_last) >= s_mb.gap_ms))
    {
        s_res.n = s_frame_len;
        tof_finish(now, TOF_ERR_TIMEOUT);
        return;
    }

    /* 绝对超时：从发送完成那一刻算，一个字节都没回来时靠它收场 */
    if ((now - s_t_mark) >= s_mb.resp_timeout_ms)
    {
        s_res.n = s_frame_len;
        tof_finish(now, TOF_ERR_TIMEOUT);
    }
}

/*==============================================================================
 *  ★ 发一轮请求
 *
 *  做什么：清窗口、清环、按 s_step 组帧、打开发送中断。
 *  为什么先清环：上一轮超时后可能残留半帧，不清会和新回包拼在一起。
 *  影响什么：写 s_state / s_stats.req；s_res 里已公布的采样值不动。
 *  怎么验证：TOF 的 req 每 200 ms 加一。
 *============================================================================*/

static void tof_start(uint32_t now)
{
    s_frame_len   = 0u;
    s_frame_total = 0u;
    s_tx_idx      = 0u;
    s_tx_done     = 0u;
    s_res.n       = 0u;
    s_res.crc_ok  = 0u;
    s_res.modbus_ok = 0u;
    s_t_start     = now;

    /* 发之前把上一轮的残留清干净：硬件标志 + 软件环都要清。
     * 只清软件环不够 —— RXNE/ORE 标志还在的话，下一轮第一个字节会带着旧状态进来。
     * 这条是照抄开源参考 modbus.c 的做法（2026-11-30 的 v20 参考工程）。 */
    __HAL_UART_CLEAR_FLAG(&s_huart3, UART_FLAG_RXNE | UART_FLAG_ORE);
    tof_ring_flush();
    s_t_last = now;

    if (s_step == 0u)
    {
        tof_build_req(TOF_VER_REG, TOF_VER_CNT);   /* 版本寄存器：ToF 专有 */
        s_expect_bc = (uint8_t)(2u * TOF_VER_CNT);
    }
    else
    {
        tof_build_req(s_mb.reg, s_mb.cnt);         /* 距离块：由 s_mb 描述 */
        s_expect_bc = MBM_DATA_BYTES(&s_mb);
    }

    s_stats.req++;
    s_state       = TOF_ST_TX;
    s_stats.state = TOF_ST_TX;

    USART3->CR1 |= USART_CR1_TXEIE;
}

/*==============================================================================
 *  ★ 主循环推进
 *
 *  做什么：每圈最多推进一步，不等待、不延迟。
 *  为什么非阻塞：9600 下一问一答 24 ms，阻塞会把 CAN 转发和 TCP 命令一起拖住。
 *  影响什么：跑一个事务期间每圈只花几微秒；空闲时只有一次时间比较。
 *  怎么验证：TOF 的 age 应稳定小于 TOF_FRESH_MS，主循环 lmax 不应因它变长。
 *============================================================================*/

void Tof_Poll(void)
{
    uint32_t now;

    if (s_inited == 0u)
    {
        Tof_Init();
    }
    if (s_init_ok == 0u)
    {
        s_stats.last_err = TOF_ERR_INIT;
        return;
    }

    now = HAL_GetTick();

    if (s_state == TOF_ST_IDLE)
    {
        if ((int32_t)(now - s_next) < 0)
        {
            return;
        }
        tof_start(now);
        return;
    }

    if (s_state == TOF_ST_TX)
    {
        if (s_tx_done == 0u)
        {
            /* 8 字节在 9600 下要 8.33 ms，所以这个超时必须大于它（取 30 ms）。
             * 主循环即使被拖到 50 ms，这里看到的也已经是 tx_done = 1，走正常分支。 */
            if ((now - s_t_start) >= s_mb.tx_timeout_ms)
            {
                tof_finish(now, TOF_ERR_TIMEOUT);
            }
            return;
        }

        s_t_mark      = now;
        s_state       = TOF_ST_WAIT;
        s_stats.state = TOF_ST_WAIT;
        return;
    }

    if (s_state == TOF_ST_WAIT)
    {
        tof_service(now);
        return;
    }

    /* 非法状态：自愈回空闲 */
    s_state       = TOF_ST_IDLE;
    s_stats.state = TOF_ST_IDLE;
}

/*==============================================================================
 *  ★ 对外只读接口
 *============================================================================*/

const Tof_Probe_t *Tof_Result(void)
{
    return &s_res;
}

const Tof_Stats_t *Tof_GetStats(void)
{
    s_stats.drop = s_drop;
    s_stats.ore  = s_ore;
    s_stats.txq  = s_txq;
    s_stats.txd  = s_txd;
    s_stats.isr  = s_isr;
    s_stats.want_ms = s_mb.poll_ms;

    /* 2026-11-30 加：寄存器快照，和上面几个计数一起回答"到底卡在哪"
     * 注意这里只读，不改任何配置；读 GPIOB->MODER 不会影响任何引脚 */
    s_stats.hw_moder = GPIOB->MODER;
    s_stats.hw_afr1  = GPIOB->AFR[1];
    s_stats.hw_cr1   = USART3->CR1;
    s_stats.hw_sr    = USART3->SR;

    return &s_stats;
}

uint16_t Tof_SetPeriod(uint16_t ms)
{
    if (ms < 20u)
    {
        ms = 20u;
    }
    if (ms > 5000u)
    {
        ms = 5000u;
    }

    s_mb.poll_ms = ms;
    s_stats.want_ms = ms;

    /* 没在退避时立刻按新周期走；在退避里就等退避结束 */
    if (s_stats.consec_fail < s_mb.fail_backoff)
    {
        s_stats.period_ms = ms;
    }

    return ms;
}

/* ★ 回一行当前从站描述（MB 命令用，只读）
 *
 * 做了什么：把 s_mb 和当前生效周期拼成一行键值。
 * 为什么：TOF 的回包格式已被上位机依赖，不能加字段，所以单独开一条命令。
 * 影响什么：只读、不阻塞、不改任何状态。
 * 怎么验证：TCP 发 MB，回包应含 addr=1 fc=03 reg=3 cnt=5 poll=200。
 */
uint16_t Tof_ReportSlave(char *out, uint16_t max)
{
    int m = snprintf(out, (size_t)max,
                     "MB addr=%u fc=%02X reg=%u cnt=%u bc=%u "
                     "poll=%u p=%lu txo=%u gap=%u rto=%u "
                     "bof=%u bom=%u\r\n",
                     (unsigned)s_mb.addr,
                     (unsigned)s_mb.fc,
                     (unsigned)s_mb.reg,
                     (unsigned)s_mb.cnt,
                     (unsigned)MBM_DATA_BYTES(&s_mb),
                     (unsigned)s_mb.poll_ms,
                     (unsigned long)s_stats.period_ms,
                     (unsigned)s_mb.tx_timeout_ms,
                     (unsigned)s_mb.gap_ms,
                     (unsigned)s_mb.resp_timeout_ms,
                     (unsigned)s_mb.fail_backoff,
                     (unsigned)s_mb.backoff_ms);

    return (m > 0) ? (uint16_t)m : 0u;
}
