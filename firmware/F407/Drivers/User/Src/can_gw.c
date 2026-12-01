/**
  ******************************************************************************
  * @file    can_gw.c
  * @brief   CAN1 收发驱动（F407ZGT6，PB8/PB9 复用，500 kbps）
  ******************************************************************************
  * ★ 位时序怎么算
  * · PCLK1 是 42 MHz，预分频 4 得到 10.5 MHz 的 tq 时钟
  * · 一位 21 个 tq，10.5 MHz 除以 21 就是 500 kbps
  * · 采样点在第 17 个 tq，占比 81%，落在推荐的 75% 到 87.5% 区间内
  *
  * ★ 为什么一位必须是 21 个 tq
  * · bxCAN 规定 BS1 最多 16 tq、BS2 最多 8 tq，一位最多 25 tq
  * · 42 MHz 下要凑出 500 kbps，21 tq 是唯一解：1 同步 + 16 BS1 + 4 BS2
  *
  * ★ 影响什么
  * · 两块板的波特率必须对得上，差一点就会持续出错误帧
  * · PB8 和 PB9 初始化之后不能再当普通 GPIO 用
  *
  * ★ 怎么验证
  * · 回环模式：TX 与 RX 计数同步增长，错误计数恒为 0
  * · 正常模式：拔掉对端后应答错误会快速上涨，插回后停止上涨
  ******************************************************************************
  */

#include "can_gw.h"
#include "main.h"          /* 2026-11-28 加：要用 Rtc_GetUnix / Rtc_SetUnix 校准网关自己的钟 */
#include "sd_log.h"
#include "gw_dev.h"
#include "gw_pt_seed.h"
#include "can_gw_prof.h"    /* 2026-11-28 加：耗时探针，QT 命令读 */
#include <string.h>
#include <stdio.h>          /* 2026-11-30 加：CANST 回包要拼字符串 */

/* ★ 句柄和统计量
 * · hcan1 放文件作用域，因为中断回调和本文件的函数都要访问它
 * · 六个计数在头文件里 extern 出去，主循环直接读，不需要加锁
 */
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;
                     
/* 2026-11-24 加：第二路总线（PB12/PB13），双通道网关的物理出口 */

volatile uint32_t g_can_tx_frames  = 0u;
volatile uint32_t g_can_rx_frames  = 0u;
volatile uint32_t g_can_tx_err     = 0u;
volatile uint32_t g_can_err_cnt    = 0u;
volatile uint32_t g_can_ack_err    = 0u;
volatile uint32_t g_can_busoff_cnt = 0u;

/* ★ 超过这个时间没有新遥测帧，就认为链路断了 */
#define CAN_GW_TIMEOUT_MS   500u

/* ★ 解码后的最新遥测值，接收中断写，主循环读 */
static CanGwData_t s_data;
volatile uint32_t g_can_last_err   = 0u;

CanGwFrame_t g_can_last_rx;

/* ★ 抓帧槽（2026-11-23 加）：让命令通道能读回设备发出的帧
 * · 为什么需要：PC 只能往总线上发，读不到回程。UDS 的 27 服务必须先拿到种子，
 *   没有回程这条路就做不了安全访问，也就验证不了任何肯定响应
 * · 为什么只抓一个 ID：一次只等一条响应，一个槽比一个队列省 RAM 也够用
 * · 0xFFFF 表示不抓 */
volatile uint16_t g_can_cap_id   = 0xFFFFu;
volatile uint8_t  g_can_cap_hit  = 0u;
volatile uint8_t  g_can_cap_dlc  = 0u;
volatile uint8_t  g_can_cap_data[8];

/* ★ 抓到过几帧（2026-11-23 加）
 * · 一个槽只能留住最后一帧，但"到底回了几次"要靠计数
 * · 典型用途：擦除要 10 秒，期间应当多次回 0x78；不数就证明不了这一点 */
volatile uint32_t g_can_cap_cnt  = 0u;
/* ★ ISO-TP 转发流控的计数（2026-11-23 加）
 * · ff/cf 是转发出去的帧型分类，fc 是等到的流控帧，to 是等待失败的次数
 * · wait_ms 是从开始等到拿到流控帧的累计毫秒，用来算每块的平均等待
 * · 为什么要单独计数：F103 那边的 why 环只有 4 格，一次事件就刷满，看不出分布
 */
volatile uint32_t g_fwd_isotp_ff      = 0u;
volatile uint32_t g_fwd_isotp_cf      = 0u;
volatile uint32_t g_fwd_isotp_fc      = 0u;
volatile uint32_t g_fwd_isotp_fc_to   = 0u;
volatile uint32_t g_fwd_isotp_wait_ms  = 0u;
volatile uint32_t g_fwd_isotp_wait_max = 0u;
volatile uint32_t g_fwd_isotp_cf_dropped = 0u;   /* 2026-11-24：被丢弃的连续帧数 */

/*==============================================================================
 *  ★ 2026-11-28 加：耗时探针的实体（声明见 can_gw_prof.h）
 *
 *  ★ 做了什么
 *    用 DWT 周期计数器给四处打点，另加三段间隔，全部累加成全局计数。
 *    打印在 net_tcp.c 的 QT 命令里，清零用 QTR。
 *
 *  ★ 为什么需要
 *    "65 ms/块 花在软件上"是总时间减掉擦除、校验、等流控倒推出来的，
 *    没有一处是直接量到的。不先量清楚就改代码，等于在猜。
 *
 *  ★ 影响什么
 *    只读寄存器加累加，不改任何判断。DWT 由 Prof_Init 打开，
 *    之前 CYCCNT 恒为 0，各段读数会是 0，不影响任何功能。
 *
 *  ★ 怎么验证
 *    上电后 QTR 清零，跑一次 OTA，再发 QT，各段毫秒数之和
 *    应能对上总耗时；对不上就是漏量了某一段。
 *============================================================================*/

volatile uint32_t g_pf_mhz = 0u;

/* ★ 各段累计。用 64 位是因为 168 MHz 下 30 秒就超过 32 位 */
volatile uint64_t g_pf_loop_cyc   = 0u;
volatile uint32_t g_pf_loop_max   = 0u;
volatile uint32_t g_pf_loop_n     = 0u;
volatile uint64_t g_pf_sleep_cyc  = 0u;
volatile uint32_t g_pf_sleep_max  = 0u;

volatile uint64_t g_pf_tcp_cyc    = 0u;
volatile uint32_t g_pf_tcp_max    = 0u;
volatile uint32_t g_pf_tcp_n      = 0u;
volatile uint32_t g_pf_tcp_rx     = 0u;
volatile uint32_t g_pf_tcp_rx_max = 0u;
volatile uint32_t g_pf_cmd_n        = 0u;
volatile uint32_t g_pf_poll_cmd_max = 0u;

volatile uint64_t g_pf_send_cyc   = 0u;
volatile uint32_t g_pf_send_max   = 0u;
volatile uint32_t g_pf_mb_retry   = 0u;
volatile uint64_t g_pf_mb_cyc     = 0u;
volatile uint32_t g_pf_mb_max     = 0u;
volatile uint64_t g_pf_ss_cyc     = 0u;
volatile uint32_t g_pf_ss_max     = 0u;
volatile uint32_t g_pf_ss_n       = 0u;
volatile uint32_t g_pf_ss_fail    = 0u;

volatile uint64_t g_pf_fwd_cyc    = 0u;
volatile uint32_t g_pf_fwd_max    = 0u;
volatile uint32_t g_pf_fwd_n      = 0u;
volatile uint64_t g_pf_fcw_cyc    = 0u;
volatile uint32_t g_pf_fcw_max    = 0u;
volatile uint32_t g_pf_fcw_n      = 0u;

volatile uint64_t g_pf_rec_cyc    = 0u;
volatile uint32_t g_pf_rec_max    = 0u;
volatile uint32_t g_pf_rec_n      = 0u;
volatile uint64_t g_pf_gap_cyc    = 0u;
volatile uint32_t g_pf_gap_max    = 0u;
volatile uint32_t g_pf_gap_n      = 0u;
volatile uint64_t g_pf_blk_cyc    = 0u;
volatile uint32_t g_pf_blk_max    = 0u;
volatile uint32_t g_pf_blk_n      = 0u;

/* ★ 2026-11-30 加：主循环分段计时的实体（声明见 can_gw_prof.h）
 * · 14 个槽，顺序 = 主循环里的调用顺序
 * · 只有主循环写；QTS 读的时候关中断拷一份，避免读到半截的 64 位累加
 */
volatile uint64_t g_pf_seg_cyc[PF_S_NUM];
volatile uint32_t g_pf_seg_max[PF_S_NUM];
volatile uint32_t g_pf_seg_n[PF_S_NUM];

/* ★ QTS 打印用的短名。改名会让历史日志对不上，尽量别动 */
const char *const g_pf_seg_name[PF_S_NUM] =
{
    "link", "tof", "lvgl", "canp1", "appsyn", "mbpush",
    "tcp", "mbtcp", "web", "up", "gwdev", "tmsyn",
    "canp2", "pr1s"
};

/* ★ 打点用的时刻
 * · 首帧和最后连帧在主循环里写，0x76 落在接收中断里写
 * · valid 位单独放，不用"时刻为 0"当哨兵：CYCCNT 本来就会经过 0
 */
static uint32_t s_pf_loop_mark;
static uint8_t  s_pf_loop_valid;
static uint32_t s_pf_lastff;
static uint8_t  s_pf_lastff_valid;
static uint32_t s_pf_lastcf;
static volatile uint8_t s_pf_lastcf_valid;
static volatile uint32_t s_pf_rsp;
static volatile uint8_t  s_pf_rsp_pending;

/* ★ 只更新最大值，省得每处都写三行 */
static void Pf_Max(volatile uint32_t *pmax, uint32_t v)
{
    if (v > *pmax)
    {
        *pmax = v;
    }
}

/* ★ 周期数换算成微秒。168 MHz 时一个微秒正好 168 个周期 */
uint32_t Prof_CycToUs(uint32_t cyc)
{
    uint32_t mhz = g_pf_mhz;

    if (mhz == 0u)
    {
        mhz = 168u;
    }

    return cyc / mhz;
}

void Prof_Init(void)
{
    uint32_t f;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    f = (uint32_t)(HAL_RCC_GetHCLKFreq() / 1000000u);
    g_pf_mhz = (f == 0u) ? 168u : f;

    Prof_Reset();
}

void Prof_Reset(void)
{
    g_pf_loop_cyc = 0u;  g_pf_loop_max = 0u;  g_pf_loop_n = 0u;
    g_pf_sleep_cyc = 0u; g_pf_sleep_max = 0u;
    g_pf_tcp_cyc = 0u;   g_pf_tcp_max = 0u;   g_pf_tcp_n = 0u;
    g_pf_tcp_rx = 0u;    g_pf_tcp_rx_max = 0u;
    g_pf_cmd_n = 0u;     g_pf_poll_cmd_max = 0u;
    g_pf_send_cyc = 0u;  g_pf_send_max = 0u;
    g_pf_mb_retry = 0u;  g_pf_mb_cyc = 0u;    g_pf_mb_max = 0u;
    g_pf_ss_cyc = 0u;    g_pf_ss_max = 0u;    g_pf_ss_n = 0u;   g_pf_ss_fail = 0u;
    g_pf_fwd_cyc = 0u;   g_pf_fwd_max = 0u;   g_pf_fwd_n = 0u;
    g_pf_fcw_cyc = 0u;   g_pf_fcw_max = 0u;   g_pf_fcw_n = 0u;
    g_pf_rec_cyc = 0u;   g_pf_rec_max = 0u;   g_pf_rec_n = 0u;
    g_pf_gap_cyc = 0u;   g_pf_gap_max = 0u;   g_pf_gap_n = 0u;
    g_pf_blk_cyc = 0u;   g_pf_blk_max = 0u;   g_pf_blk_n = 0u;

    s_pf_loop_valid   = 0u;
    s_pf_lastff_valid = 0u;
    s_pf_lastcf_valid = 0u;
    s_pf_rsp_pending  = 0u;

    /* 2026-11-30 加：分段计时也一起清零，QTR 一条命令管全部 */
    {
        uint8_t i;

        for (i = 0u; i < (uint8_t)PF_S_NUM; i++)
        {
            g_pf_seg_cyc[i] = 0u;
            g_pf_seg_max[i] = 0u;
            g_pf_seg_n[i]   = 0u;
        }
    }}

/* ★ 主循环打个点。放主循环第一句，两次之差就是一圈墙钟 */
void Prof_LoopEnter(void)
{
    uint32_t now = PROF_NOW();

    if (s_pf_loop_valid != 0u)
    {
        uint32_t d = now - s_pf_loop_mark;

        g_pf_loop_cyc += (uint64_t)d;
        Pf_Max(&g_pf_loop_max, d);
        g_pf_loop_n++;
    }

    s_pf_loop_mark  = now;
    s_pf_loop_valid = 1u;
}

/* ★ 把 HAL_Delay(1u) 真正睡掉的时间交进来，验证"每圈至少 1 ms"这个猜测 */
void Prof_LoopSleep(uint32_t cyc)
{
    g_pf_sleep_cyc += (uint64_t)cyc;
    Pf_Max(&g_pf_sleep_max, cyc);
}
volatile uint8_t g_can_init_step = 0u;
/* 2026-11-24 加：CAN2 回环自检结果，0xFF = 还没跑过，0 = 通过，其余为出错步骤号
 * · 放进 TCP 的 Q 里输出，因为 F407 的串口接哪个口不确定，网络通道是确定通的 */
volatile uint8_t g_can2_self_test = 0xFFu;

/* ★ 时钟、引脚、中断优先级
 * · HAL_CAN_Init 内部会调用这个弱函数，在这里配 GPIOB 和 NVIC
 * · 放在本文件而不是 stm32f4xx_hal_msp.c，是为了让 CAN 的代码集中在一处
 * · PB8 是 CAN1_RX、PB9 是 CAN1_TX，两个都是 AF9 复用
 */
void HAL_CAN_MspInit(CAN_HandleTypeDef *hcan)
{
    GPIO_InitTypeDef gpio = {0};

    /* 2026-11-24 加：CAN2 的时钟、引脚、中断
     * 做了什么：PB12 = CAN2_RX、PB13 = CAN2_TX，AF9 复用；开三个中断入口
     * 为什么先开 CAN1 的时钟：CAN2 没有自己的滤波器寄存器，
     *   同一套 28 组滤波器挂在 CAN1 上，CAN1 不供电 CAN2 的滤波器配不了
     * 为什么不用 PB5/PB6：那两个脚被 W5500 的 SPI 占着
     * 怎么验证：回环自检 CanGw_SelfTest2() 返回 0
     */
    if (hcan->Instance == CAN2)
    {
	__HAL_RCC_CAN1_CLK_ENABLE();
	__HAL_RCC_CAN2_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	gpio.Pin       = GPIO_PIN_12 | GPIO_PIN_13;
	gpio.Mode      = GPIO_MODE_AF_PP;
	gpio.Pull      = GPIO_PULLUP;
	gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
	gpio.Alternate = GPIO_AF9_CAN2;
	HAL_GPIO_Init(GPIOB, &gpio);
	HAL_NVIC_SetPriority(CAN2_TX_IRQn,  5u, 0u);
	HAL_NVIC_EnableIRQ  (CAN2_TX_IRQn);
	HAL_NVIC_SetPriority(CAN2_RX0_IRQn, 5u, 0u);
	HAL_NVIC_EnableIRQ  (CAN2_RX0_IRQn);
	HAL_NVIC_SetPriority(CAN2_SCE_IRQn, 5u, 0u);
	HAL_NVIC_EnableIRQ  (CAN2_SCE_IRQn);
	return;
    }

    if (hcan->Instance != CAN1)
    {
        return;
    }

    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;   /* CAN_RX 悬空时读到低电平会让 bxCAN 退不出初始化 */
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* ★ 三个中断入口都要开
     * · CAN1_RX0 收报文，CAN1_TX 发完一帧，CAN1_SCE 报错误状态变化
     * · 注意错误中断挂在 SCE 上，不是 RX0，这是 bxCAN 的固定映射
     * · 优先级 5 高于 SysTick 的 15，保证收帧不被刷屏拖住
     */
    HAL_NVIC_SetPriority(CAN1_TX_IRQn,   5u, 0u);
    HAL_NVIC_EnableIRQ  (CAN1_TX_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn,  5u, 0u);
    HAL_NVIC_EnableIRQ  (CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_SCE_IRQn,  5u, 0u);
    HAL_NVIC_EnableIRQ  (CAN1_SCE_IRQn);
}

/* ★ 初始化
 * · loopback 为 1 是内部回环，不接总线也能收到自己发的帧
 * · 为 0 是正常总线模式，必须有第二个节点应答才算发送成功
 * · AutoBusOff 打开，总线被干扰进 bus-off 后硬件能自动恢复
 */
HAL_StatusTypeDef CanGw_Init(uint8_t loopback)
{
    CAN_FilterTypeDef filter = {0};

    hcan1.Instance                  = CAN1;
    hcan1.Init.Prescaler            = 4u;
    hcan1.Init.Mode                 = (loopback != 0u) ? CAN_MODE_LOOPBACK : CAN_MODE_NORMAL;
    hcan1.Init.SyncJumpWidth        = CAN_SJW_1TQ;
    hcan1.Init.TimeSeg1             = CAN_BS1_16TQ;
    hcan1.Init.TimeSeg2             = CAN_BS2_4TQ;
    hcan1.Init.TimeTriggeredMode    = DISABLE;
    hcan1.Init.AutoBusOff           = ENABLE;
    hcan1.Init.AutoWakeUp           = DISABLE;
    hcan1.Init.AutoRetransmission   = ENABLE;
    hcan1.Init.ReceiveFifoLocked    = DISABLE;
    hcan1.Init.TransmitFifoPriority = DISABLE;

    g_can_init_step = 1u;
    if (HAL_CAN_Init(&hcan1) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* ★ 过滤器全通过
     * · 调试阶段不筛 ID，先确认链路通，正式版再按 ID 收窄
     * · 32 位掩码模式，ID 和掩码全填 0 就是"什么都收"
     */
    filter.FilterBank           = 0u;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0x0000u;
    filter.FilterIdLow          = 0x0000u;
    filter.FilterMaskIdHigh     = 0x0000u;
    filter.FilterMaskIdLow      = 0x0000u;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14u;

    g_can_init_step = 2u;
    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }

    g_can_init_step = 3u;
    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        return HAL_ERROR;
    }

    g_can_init_step = 4u;
    if (HAL_CAN_ActivateNotification(&hcan1,
                                     CAN_IT_RX_FIFO0_MSG_PENDING
                                   | CAN_IT_ERROR
                                   | CAN_IT_ERROR_WARNING
                                   | CAN_IT_ERROR_PASSIVE
                                   | CAN_IT_BUSOFF
                                   | CAN_IT_LAST_ERROR_CODE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/* ★ CAN2 初始化（2026-11-24 加，第二路总线）
 * 做了什么：按和 CAN1 一样的时序把 CAN2 配成 500 kbps，用滤波器组 14 收全部 ID
 * 为什么时序一模一样：两路都在 APB1 = 42 MHz，预分频 4 得 10.5 MHz，
 *   1 + 16 + 4 = 21 tq，42 MHz / 4 / 21 = 500 kbps
 * 为什么组号从 14 起：CAN1 占 0~13，CAN2 占 14~27，这是 bxCAN 的硬规定
 * 怎么验证：CanGw_Init2(1) 之后调 CanGw_SelfTest2()，返回 0 为通过
 */
HAL_StatusTypeDef CanGw_Init2(uint8_t loopback)
{
	CAN_FilterTypeDef filter = {0};

	hcan2.Instance                  = CAN2;
	hcan2.Init.Prescaler            = 4u;
	hcan2.Init.Mode                 = (loopback != 0u) ? CAN_MODE_LOOPBACK : CAN_MODE_NORMAL;
	hcan2.Init.SyncJumpWidth        = CAN_SJW_1TQ;
	hcan2.Init.TimeSeg1             = CAN_BS1_16TQ;
	hcan2.Init.TimeSeg2             = CAN_BS2_4TQ;
	hcan2.Init.TimeTriggeredMode    = DISABLE;
	hcan2.Init.AutoBusOff           = ENABLE;
	hcan2.Init.AutoWakeUp           = DISABLE;
	hcan2.Init.AutoRetransmission   = ENABLE;
	hcan2.Init.ReceiveFifoLocked    = DISABLE;
	hcan2.Init.TransmitFifoPriority = DISABLE;

	if (HAL_CAN_Init(&hcan2) != HAL_OK)
	{
		return HAL_ERROR;
	}

	/* 组 14 起是 CAN2 的地盘；掩码全 0 表示什么 ID 都收 */
	filter.FilterBank           = 14u;
	filter.FilterMode           = CAN_FILTERMODE_IDMASK;
	filter.FilterScale          = CAN_FILTERSCALE_32BIT;
	filter.FilterIdHigh         = 0x0000u;
	filter.FilterIdLow          = 0x0000u;
	filter.FilterMaskIdHigh     = 0x0000u;
	filter.FilterMaskIdLow      = 0x0000u;
	filter.FilterFIFOAssignment = CAN_RX_FIFO0;
	filter.FilterActivation     = ENABLE;
	filter.SlaveStartFilterBank = 14u;

	if (HAL_CAN_ConfigFilter(&hcan2, &filter) != HAL_OK)
	{
		return HAL_ERROR;
	}

	if (HAL_CAN_Start(&hcan2) != HAL_OK)
	{
		return HAL_ERROR;
	}

	/* 回环模式下不挂接收中断：自检自己轮询收帧，
	 * 挂了中断会被回调抢走，自检永远等不到 */
	if (loopback != 0u)
	{
		return HAL_OK;
	}

	if (HAL_CAN_ActivateNotification(&hcan2,
				CAN_IT_RX_FIFO0_MSG_PENDING
				| CAN_IT_ERROR
				| CAN_IT_ERROR_PASSIVE
				| CAN_IT_BUSOFF
				| CAN_IT_LAST_ERROR_CODE) != HAL_OK)
	{
		return HAL_ERROR;
	}

	return HAL_OK;
}

/* ★ CAN2 回环自检（2026-11-24 加）
 * 做了什么：发一帧 0x2E0 再从 FIFO0 收回来，比对 ID
 * 为什么需要它：收发器到货前、总线还断着的时候，先用它证明
 *   CAN2 外设和 PB12/PB13 是好的，把"硬件没到"和"代码写错"分开
 * 内部回环模式控制器自己应答自己，不依赖任何外部硬件
 * 怎么验证：返回 0 就是通过；1 装邮箱失败 / 2 取帧失败 / 3 ID 不符 / 4 超时
 */
uint8_t CanGw_SelfTest2(void)
{
	CAN_TxHeaderTypeDef tx = {0};
	CAN_RxHeaderTypeDef rx = {0};
	uint8_t  data[8] = {0xA5u, 0x5Au, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u};
	uint8_t  got[8]  = {0};
	uint32_t mailbox = 0u;
	uint32_t t;

	tx.StdId              = 0x2E0u;
	tx.ExtId              = 0u;
	tx.IDE                = CAN_ID_STD;
	tx.RTR                = CAN_RTR_DATA;
	tx.DLC                = 8u;
	tx.TransmitGlobalTime = DISABLE;

	if (HAL_CAN_AddTxMessage(&hcan2, &tx, data, &mailbox) != HAL_OK)
	{
		return 1u;
	}

	for (t = 0u; t < 200000u; t++)
	{
		if (HAL_CAN_GetRxFifoFillLevel(&hcan2, CAN_RX_FIFO0) > 0u)
		{
			if (HAL_CAN_GetRxMessage(&hcan2, CAN_RX_FIFO0, &rx, got) != HAL_OK)
			{
				return 2u;
			}
			return (rx.StdId == 0x2E0u) ? 0u : 3u;
		}
	}

	return 4u;
}

/* ★ 发一帧标准数据帧
 * · 返回 HAL_OK 只表示成功装进发送邮箱，不代表总线上已经发完
 * · 到底有没有人收到，看接收计数和应答错误计数的变化
 * · data 允许传 NULL 表示只发包头，但要保证 len 为 0
 */
static HAL_StatusTypeDef CanGw_SendStd_Inner(uint16_t std_id, const uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox = 0u;
    uint8_t  buf[8]  = {0};

    if (len > 8u)
    {
        return HAL_ERROR;
    }
    if ((data == NULL) && (len > 0u))
    {
        return HAL_ERROR;
    }
    if (len > 0u)
    {
        memcpy(buf, data, (size_t)len);
    }

    header.StdId              = (uint32_t)std_id & 0x7FFu;
    header.ExtId              = 0u;
    header.IDE                = CAN_ID_STD;
    header.RTR                = CAN_RTR_DATA;
    header.DLC                = len;
    header.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(&hcan1, &header, buf, &mailbox) != HAL_OK)
    {
        g_can_tx_err++;
        return HAL_ERROR;
    }

    g_can_tx_frames++;
    return HAL_OK;
}

/* ★ 2026-11-28 加：带计时的装邮箱入口
 * · 只包一层，主体仍在 CanGw_SendStd_Inner 里，行为逐字不变
 * · 失败一次就说明三个发送邮箱都满了，另记一个数
 */
HAL_StatusTypeDef CanGw_SendStd(uint16_t std_id, const uint8_t *data, uint8_t len)
{
    uint32_t          t0 = PROF_NOW();
    HAL_StatusTypeDef st;
    uint32_t          d;

    st = CanGw_SendStd_Inner(std_id, data, len);
    d  = PROF_NOW() - t0;

    g_pf_ss_cyc += (uint64_t)d;
    Pf_Max(&g_pf_ss_max, d);
    g_pf_ss_n++;
    if (st != HAL_OK)
    {
        g_pf_ss_fail++;
    }

    return st;
}

/*==============================================================================
 *  ★ ISO-TP 发送侧流控（2026-11-23 加）
 *
 *  ★ 做什么
 *    转发 0x2E0 的报文时按 ISO 15765-2 发送侧的规矩走：发完首帧等对端流控帧，
 *    拿到 CTS 才发连续帧，每发满一个块再等下一个流控帧。
 *
 *  ★ 为什么必须这么做
 *    F103 的 CAN 接收 FIFO 硬件深度只有 3 级（STM32F1 参考手册 CAN 章节）。
 *    原来无脑推 8 帧，第 4 帧就溢出；丢帧后序号对不上，整包作废，
 *    对端把剩下的连续帧判成孤儿帧，串口日志里就是连着几个 why=6。
 *
 *  ★ 影响什么
 *    一条多帧报文会让主循环阻塞到拿到流控帧，最长 CAN_GW_ISOTP_FC_TIMEOUT。
 *    等超时就降级为继续发（不把整包卡死），并计入 g_fwd_isotp_fc_to。
 *
 *  ★ 怎么验证
 *    命令通道 Q 里 fc 在涨、to 为 0；同时 F103 串口不再出现连续的 why=6。
 *============================================================================*/

/* ★ 流控状态：active/sent/bs_left 由发送侧维护，fc_ 那四个由接收中断写 */
static struct
{
    uint8_t  active;        /* 1 = 正在转发一个多帧报文 */
    uint16_t total;         /* 首帧声明的总长度 */
    uint16_t sent;          /* 已经发出去的字节数 */
    uint8_t  bs;            /* 对端给的块大小，0 表示不再要流控帧 */
    uint8_t  bs_left;       /* 本块还能发几帧，0xFF 表示不限 */
    uint8_t  stmin;         /* 对端要求的最小帧间隔，单位毫秒 */
    uint8_t  need_fc;       /* 1 = 下一帧之前必须等到流控帧 */
    uint8_t  dropping;      /* 1 = 上一包被对端拒收，后续连续帧静默丢弃 */
    uint32_t drop_tick;     /* dropping 置位的时刻，用于 1 秒兜底复位 */

    volatile uint8_t fc_ready;  /* 中断置 1，发送侧取走时清 0 */
    volatile uint8_t fc_fs;     /* 0 = CTS, 1 = WAIT, 2 = OVFLW */
    volatile uint8_t fc_bs;
    volatile uint8_t fc_stmin;
} s_isotp_fwd;

/* ★ 等一个流控帧
 * · HAL_OK 拿到 CTS，HAL_TIMEOUT 等太久，HAL_ERROR 对端回 OVFLW 拒收
 * · 为什么在发送侧等而不是中断里等：中断里不许阻塞，等待只能在任务上下文做
 * · WAIT 帧会把超时重新计时，标准里它的语义就是"我还要时间"
 */
static HAL_StatusTypeDef CanGw_WaitFc(void)
{
    uint32_t t0 = HAL_GetTick();

    for (;;)
    {
        if (s_isotp_fwd.fc_ready != 0u)
        {
            uint8_t fs = s_isotp_fwd.fc_fs;

            s_isotp_fwd.fc_ready = 0u;

            if (fs == 0u)                   /* CTS：拿到底数，可以发 */
            {
                uint8_t st = s_isotp_fwd.fc_stmin;

                s_isotp_fwd.bs      = s_isotp_fwd.fc_bs;
                s_isotp_fwd.bs_left = (s_isotp_fwd.fc_bs == 0u)
                                      ? 0xFFu : s_isotp_fwd.fc_bs;

                /* ★ 2026-11-24 审计修：STmin 上限钳到 5 ms
                 * · 原来 0x00~0x7F 原样当毫秒用，最坏 127 ms/帧 × 37 帧 = 4.7 s，
                 *   而这 4.7 s 全跑在裸机主循环里 —— LVGL/Modbus/HTTP/5000 一起停摆
                 * · 我们的对端是 F103，实测 STmin 恒为 0；钳到 5 ms 是给"以后接别的
                 *   设备"留余地，同时保证最坏阻塞有上界（37 × 5 = 185 ms）
                 * · STmin 两段编码：0~127 毫秒，0xF1~0xF9 是 100~900 微秒；
                 *   微秒段和保留值一律按 1 ms 处理，只会更慢不会更快 */
                s_isotp_fwd.stmin = (st <= 127u) ? ((st > 5u) ? 5u : st) : 1u;

                {
                    uint32_t w = HAL_GetTick() - t0;

                    g_fwd_isotp_wait_ms += w;
                    if (w > g_fwd_isotp_wait_max)
                    {
                        g_fwd_isotp_wait_max = w;
                    }
                }

                g_fwd_isotp_fc++;
                return HAL_OK;
            }

            if (fs == 1u)                   /* WAIT：对端忙，继续等 */
            {
                t0 = HAL_GetTick();
                continue;
            }

            s_isotp_fwd.active = 0u;        /* OVFLW：对端收不下，这包作废 */
            return HAL_ERROR;
        }

        if ((HAL_GetTick() - t0) >= CAN_GW_ISOTP_FC_TIMEOUT)
        {
            return HAL_TIMEOUT;
        }

        HAL_Delay(1u);
    }
}

/* ★ 转发一帧，内部处理 ISO-TP 发送侧流控
 * · 单帧没有流控可言，直接发
 * · 首帧发完就置 need_fc，第一个连续帧之前必须拿到 CTS
 * · 返回 HAL_OK 只表示这一帧装进了邮箱，不代表对端一定收到
 */
static HAL_StatusTypeDef CanGw_FwdIsoTp_Inner(uint16_t id, const uint8_t *data, uint8_t len)
{
    uint8_t pci;

    if ((data == NULL) || (len == 0u))
    {
        return HAL_ERROR;
    }

    pci = (uint8_t)(data[0] & 0xF0u);

    /* ---- 单帧：一帧装得下，没有流控 ---- */
    if (pci == 0x00u)
    {
        s_isotp_fwd.active   = 0u;
        s_isotp_fwd.need_fc  = 0u;
        s_isotp_fwd.dropping = 0u;

        return CanGw_SendStd(id, data, len);
    }

    /* ---- 首帧：记下总长度，发出去之后必须等第一个流控帧 ---- */
    if (pci == 0x10u)
    {
        uint16_t total;

        if (len < 8u)
        {
            return HAL_ERROR;
        }

        total = (uint16_t)(((uint16_t)(data[0] & 0x0Fu) << 8) | (uint16_t)data[1]);

        /* 声明长度 7 以内本该用单帧，对端造错了：照原样发过去，让它自己按单帧解 */
        if (total <= 7u)
        {
            s_isotp_fwd.active  = 0u;
            s_isotp_fwd.need_fc = 0u;

            return CanGw_SendStd(id, data, len);
        }

        s_isotp_fwd.active   = 1u;
        s_isotp_fwd.total    = total;
        s_isotp_fwd.sent     = 6u;      /* 首帧自带 6 个数据字节 */
        s_isotp_fwd.bs       = 0u;
        s_isotp_fwd.bs_left  = 0u;
        s_isotp_fwd.stmin    = 0u;
        s_isotp_fwd.need_fc  = 1u;
        s_isotp_fwd.dropping = 0u;      /* 新包开始，前面丢弃状态作废 */
        s_isotp_fwd.fc_ready = 0u;      /* 丢掉上一包残留的流控帧 */

        g_fwd_isotp_ff++;

        /* ★ 2026-11-28 加：探针，首帧被处理的时刻
         * · 两次首帧之差就是"每块墙钟"
         * · 若 0x76 已落地，这段差就是 PC 侧空档（检测回包加下发下一块）
         * · 只做诊断，不参与任何控制
         */
        {
            uint32_t now = PROF_NOW();

            if (s_pf_lastff_valid != 0u)
            {
                uint32_t d = now - s_pf_lastff;

                g_pf_blk_cyc += (uint64_t)d;
                Pf_Max(&g_pf_blk_max, d);
                g_pf_blk_n++;
            }

            if (s_pf_rsp_pending != 0u)
            {
                uint32_t d = now - s_pf_rsp;

                g_pf_gap_cyc += (uint64_t)d;
                Pf_Max(&g_pf_gap_max, d);
                g_pf_gap_n++;
                s_pf_rsp_pending = 0u;
            }

            s_pf_lastff       = now;
            s_pf_lastff_valid = 1u;
        }

        return CanGw_SendStd(id, data, len);
    }

    /* ---- 连续帧 ---- */
    if (pci == 0x20u)
    {
        uint16_t          n;
        HAL_StatusTypeDef st;

        g_fwd_isotp_cf++;

        if (s_isotp_fwd.active == 0u)
        {
            /* 上一包被对端回 OVFLW 拒收：剩下的连续帧一律不发。
             * 原来这里照原样发出去，结果对端把它们全判成孤儿帧，
             * 串口就是连着几个 why=6，把真正的原因 (why=4) 挤出了环形缓冲。 */
            /* ★ 2026-11-24 审计修：丢弃要计数，而且不能永久卡住
             * · 原来静默 return HAL_OK：net_tcp 见 OK 就 ok++，drop 恒 0，
             *   指标显示"全部转发成功"实际数据被吞 —— 现场最难发现的一类缺陷
             * · 加 1 秒兜底：对端若只补 CF 不发新 FF，旧逻辑会永远卡在丢弃态，
             *   之后所有多帧报文都被吞 */
            if (s_isotp_fwd.dropping != 0u)
            {
                if ((HAL_GetTick() - s_isotp_fwd.drop_tick) > 1000u)
                {
                    s_isotp_fwd.dropping = 0u;      /* 超时兜底，恢复转发 */
                }
                else
                {
                    g_fwd_isotp_cf_dropped++;
                    return HAL_OK;
                }
            }

            /* 真的没收到首帧：流控救不了，照原样发，让对端自己丢 */
            return CanGw_SendStd(id, data, len);
        }

        /* 块发满了，或者首帧之后还没拿到第一个 CTS：先等流控帧 */
        if (s_isotp_fwd.need_fc != 0u)
        {
            HAL_StatusTypeDef fst;
            uint32_t          tw = PROF_NOW();

            fst = CanGw_WaitFc();

            /* 探针：等流控帧花的时间，单独抠出来。整包转发时间减去它就是软件开销 */
            {
                uint32_t dw = PROF_NOW() - tw;

                g_pf_fcw_cyc += (uint64_t)dw;
                Pf_Max(&g_pf_fcw_max, dw);
                g_pf_fcw_n++;
            }

            s_isotp_fwd.need_fc = 0u;

            if (fst == HAL_ERROR)
            {
                /* 对端回 OVFLW：这包它收不下，后面的连续帧全丢，
                 * 不再往总线上灌。返回 OK 是为了让上层的 ok 计数保持干净。
                 * dropping 一置，后续连续帧在函数开头就被拦掉，连邮箱都不碰。 */
                s_isotp_fwd.dropping = 1u;
                s_isotp_fwd.drop_tick = HAL_GetTick();   /* 兜底计时的起点 */
                g_fwd_isotp_fc_to++;
                return HAL_OK;
            }

            if (fst == HAL_TIMEOUT)
            {
                /* 等超时：降级为继续发，否则整包卡死在这里 */
                g_fwd_isotp_fc_to++;
                s_isotp_fwd.bs_left = 0xFFu;
                s_isotp_fwd.stmin   = 0u;
            }
        }

        st = CanGw_SendStd(id, data, len);
        if (st != HAL_OK)
        {
            return st;
        }

        /* 这一帧带走多少字节：最后一帧可能不满 7 个 */
        n = (uint16_t)(s_isotp_fwd.total - s_isotp_fwd.sent);
        if (n > 7u)
        {
            n = 7u;
        }
        s_isotp_fwd.sent = (uint16_t)(s_isotp_fwd.sent + n);

        /* 包发完了，状态清干净：下一帧连续帧就当孤儿处理 */
        if (s_isotp_fwd.sent >= s_isotp_fwd.total)
        {
            s_isotp_fwd.active  = 0u;
            s_isotp_fwd.need_fc = 0u;

            /* 探针：一整包发完的时刻，记录仪回 0x76 之后用来算它自己的处理时间 */
            s_pf_lastcf       = PROF_NOW();
            s_pf_lastcf_valid = 1u;

            return st;
        }

        /* 本块配额减一，减到 0 且对端要流控，就标记下一帧前必须等 */
        if ((s_isotp_fwd.bs != 0u) && (s_isotp_fwd.bs_left != 0xFFu))
        {
            if (s_isotp_fwd.bs_left > 0u)
            {
                s_isotp_fwd.bs_left--;
            }

            if (s_isotp_fwd.bs_left == 0u)
            {
                s_isotp_fwd.need_fc = 1u;
            }
        }

        /* 对端要求帧间隔就照做：STmin 是它给的，不是我们猜的 */
        if (s_isotp_fwd.stmin != 0u)
        {
            HAL_Delay(s_isotp_fwd.stmin);
        }

        return st;
    }

    /* 其它帧型（流控帧本身等）不属于转发方向，照原样发 */
    return CanGw_SendStd(id, data, len);
}

/* ★ 2026-11-28 加：带计时的转发入口
 * · 函数体原样留在 CanGw_FwdIsoTp_Inner 里，行为逐字不变
 * · 一次打点约 6 个周期，1622 次转发合计不到 0.1 ms
 */
HAL_StatusTypeDef CanGw_FwdIsoTp(uint16_t id, const uint8_t *data, uint8_t len)
{
    uint32_t          t0 = PROF_NOW();
    HAL_StatusTypeDef st = CanGw_FwdIsoTp_Inner(id, data, len);
    uint32_t          d  = PROF_NOW() - t0;

    g_pf_fwd_cyc += (uint64_t)d;
    Pf_Max(&g_pf_fwd_max, d);
    g_pf_fwd_n++;

    return st;
}

/*==============================================================================
 *  ★ 命令下发（2026-11-24 加）
 *
 *  ★ 做什么
 *    F407 往 0x201 发一帧命令，F103 执行后往 0x301 回一条 ACK。
 *    这是网关从"只会收"变成"能主动控制"的那条通路。
 *
 *  ★ 为什么不能靠 PC 转发
 *    原来想让 F103 干什么，只能电脑从 TCP 5000 发 CAN 命令进来。
 *    那样网关只是个转接头：断网就失控，也没法按总线上的条件自己动作。
 *
 *  ★ 帧格式（和协议契约一致）
 *    0x201: data[0]=命令码 data[1..2]=参数 data[3..7]=保留
 *    0x301: data[0]=回显命令码 data[1]=结果（0 成功）
 *
 *  ★ 怎么验证
 *    命令通道发 CMD 02，F103 停止记录；CQ 看到 ack_cnt 涨且 res=0。
 *============================================================================*/

/* ★ ack_* 由接收中断写，last_cmd/cmd_cnt 由任务上下文写，两组不交叉 */
static CanGwCmd_t s_cmd;

HAL_StatusTypeDef CanGw_SendCmd(uint8_t cmd, uint8_t p1, uint8_t p2)
{
    uint8_t d[8];

    d[0] = cmd;
    d[1] = p1;
    d[2] = p2;
    d[3] = 0u;
    d[4] = 0u;
    d[5] = 0u;
    d[6] = 0u;
    d[7] = 0u;

    if (CanGw_SendStd(CAN_GW_ID_CMD, d, 8u) != HAL_OK)
    {
        return HAL_ERROR;
    }

    s_cmd.last_cmd = cmd;
    s_cmd.cmd_cnt++;

    return HAL_OK;
}

const CanGwCmd_t *CanGw_GetCmd(void)
{
    return &s_cmd;
}

/*==============================================================================
 *  ★ 对时下发（2026-11-28 加）
 *
 *  ★ 做什么
 *    网关把手里可信的 Unix 秒经 0x0A0 发给记录仪，记录仪写进自己的 RTC。
 *
 *  ★ 为什么需要
 *    记录仪那块 LSE 实测漂 62 ppm，约合每天 5.4 秒（2026-11-28 与 PC 对比测得），
 *    而 CAN 总线就在旁边。让网关顺手给它对时，比换晶振便宜得多。
 *
 *  ★ 为什么只在自己可信时才发
 *    网关原来抄记录仪的时间（0x102 帧带 unix 秒）。两边互相抄就成了
 *    A 抄 B、B 抄 A，两个不准的钟互相校准，谁也不会变准，
 *    还会把 PC 刚给的好时间冲掉。所以以 g_rtc_trust 为闸门。
 *
 *  ★ 怎么验证
 *    TCP 发 TIME <unix>，记录仪串口的时间立刻跳到新值；
 *    分析仪抓包能看到 0x0A0 每 5 分钟一帧。
 *============================================================================*/

static uint8_t  s_ts_seq;
static uint32_t s_ts_tick;                 /* 上次发送时刻，0 = 一帧都没发过 */

HAL_StatusTypeDef CanGw_TimeSyncPush(void)
{
    uint8_t  d[8];
    uint32_t unix_s;
    uint8_t  src;

    src = Rtc_TrustGet();
    if (src == 0u)
    {
        return HAL_ERROR;                  /* 手里没有可信时间，一帧都不发 */
    }

    unix_s = Rtc_GetUnix();

    d[0] = CAN_GW_TS_MAGIC;
    d[1] = s_ts_seq;
    s_ts_seq++;
    d[2] = (uint8_t)(unix_s & 0xFFu);
    d[3] = (uint8_t)((unix_s >> 8) & 0xFFu);
    d[4] = (uint8_t)((unix_s >> 16) & 0xFFu);
    d[5] = (uint8_t)((unix_s >> 24) & 0xFFu);
    d[6] = src;
    d[7] = 0u;

    if (CanGw_SendStd(CAN_GW_ID_TIMESYNC, d, 8u) != HAL_OK)
    {
        return HAL_ERROR;
    }

    s_ts_tick = HAL_GetTick();
    return HAL_OK;
}

void CanGw_TimeSyncPoll(void)
{
    if (Rtc_TrustGet() == 0u)
    {
        return;                            /* 时间不可信，不往下发 */
    }

    /* s_ts_tick 为 0 表示开机后一帧都没发过：先补一帧，别等满 5 分钟 */
    if ((s_ts_tick != 0u) && ((HAL_GetTick() - s_ts_tick) < CAN_GW_TS_PERIOD_MS))
    {
        return;
    }

    (void)CanGw_TimeSyncPush();
}

/* ★ 告警快照（2026-11-24 加）：全部字段由接收中断写，任务侧只读 */
static CanGwAlarm_t s_alarm;

const CanGwAlarm_t *CanGw_GetAlarm(void)
{
    return &s_alarm;
}

/*==============================================================================
 *  ★ 路由表与跨通道转发（2026-11-24 加，双通道网关的核心）
 *
 *  ★ 做了什么
 *    中断里只把收到的帧塞进一个小队列，主循环再按路由表决定往哪条通道转。
 *    中断里不直接发帧：装邮箱可能失败，也不该在中断里做路由决策。
 *
 *  ★ 为什么表只配单向
 *    只配 CAN1 到 CAN2。两个方向都配的话，CAN2 收到的帧又会被转回 CAN1，
 *    形成回环风暴。要双向必须加来源标记或 TTL，那是下一步的事。
 *
 *  ★ 影响什么
 *    CAN2 现在还在回环模式，转发出去的帧会被它自己收回，
 *    正好用 CAN2 的接收计数来自证"路由链路通了"。
 *
 *  ★ 怎么验证
 *    TCP 敲 Q：c2tx 和 c2rx 应该同步增长，且约等于 CAN1 收到的遥测帧数。
 *============================================================================*/

typedef struct {
	uint16_t id;
	uint8_t  ch;
	uint8_t  dlc;
	uint8_t  data[8];
} GwRxItem_t;

typedef struct {
	uint8_t  src_ch;
	uint16_t src_id;
	uint8_t  dst_ch;
	uint16_t dst_id;
} GwRoute_t;

#define GW_RXQ_LEN   16u

/* 四条路由：F103 的四类遥测帧从 CAN1 转到 CAN2 */
static const GwRoute_t s_routes[] = {
	{ 0u, 0x101u, 1u, 0x101u },
	{ 0u, 0x102u, 1u, 0x102u },
	{ 0u, 0x103u, 1u, 0x103u },
	{ 0u, 0x104u, 1u, 0x104u },
	{ 0u, 0x105u, 1u, 0x105u },	/* 2026-11-27 新增：0x105 行尾帧 */
	{ 0u, 0x1B1u, 1u, 0x1B1u },	/* 2026-11-26 新增：第二块 F103 对射式计次帧 */
	{ 0u, 0x1B2u, 1u, 0x1B2u },	/* 2026-11-26 新增：第二块 F103 避障模块帧 */
	/* ★ 2026-11-26 加：反向路由（CAN2 到 CAN1）
	 * · 网关要能双向，上位机通过 CAN2 下发的命令才能到 CAN1 上的现场设备
	 * · 反向用的 ID 必须和正向不重叠，否则同一帧会被来回转，形成回环风暴
	 * · 正向用 0x1xx，反向就用 0x2xx，一眼能分清 */
	{ 1u, 0x201u, 0u, 0x201u },
	{ 1u, 0x202u, 0u, 0x202u },
	{ 1u, 0x203u, 0u, 0x203u }
};
#define GW_ROUTE_CNT  (sizeof(s_routes) / sizeof(s_routes[0]))

static volatile GwRxItem_t s_rxq[GW_RXQ_LEN];
static volatile uint8_t    s_rxq_head = 0u;    /* 中断写 */
static volatile uint8_t    s_rxq_tail = 0u;    /* 主循环读 */
static volatile uint8_t    s_rxq_ovf  = 0u;

volatile uint32_t g_can2_rx_frames = 0u;
volatile uint32_t g_can2_tx_frames = 0u;
volatile uint32_t g_gw_route_hit   = 0u;
volatile uint32_t g_gw_route_miss  = 0u;

/* ★ 2026-11-26 加：反向路由（CAN2 到 CAN1）命中数，单独计数
 * · 只看 g_gw_route_hit 的话分不清两个方向各转了多少
 * · 有了这个数，验证双向路由时直接看它在不在涨 */
volatile uint32_t g_gw_up_hit      = 0u;

/* ★ 2026-11-26 加：第二块 F103 发上来的传感器数据
 * · 在 CanGw_RouteDrain 里从 0x1B1 / 0x1B2 解出来，界面直接读
 * · 这两帧同时也会被路由到 CAN2，两条路互不影响 */
volatile uint32_t g_node_beam    = 0u;
volatile uint8_t  g_node_st      = 0u;
volatile uint16_t g_node_beam_ao = 0u;
volatile uint16_t g_node_ir_ao   = 0u;
volatile uint8_t  g_node_do      = 0u;
volatile uint8_t  g_node_near    = 0u;

/* ★ 中断里入队：队列满就丢并记一次溢出
 * · 单生产者单消费者，只有头和尾两个下标，不需要临界区
 * · 丢一帧远好于在中断里等主循环腾位置 */
static void Gw_RxPush(uint8_t ch, uint16_t id, const uint8_t *data, uint8_t dlc)
{
	uint8_t next = (uint8_t)((s_rxq_head + 1u) % GW_RXQ_LEN);
	uint8_t i;

	if (next == s_rxq_tail)
	{
		s_rxq_ovf++;
		return;
	}
	if (dlc > 8u) { dlc = 8u; }

	s_rxq[s_rxq_head].id  = id;
	s_rxq[s_rxq_head].ch  = ch;
	s_rxq[s_rxq_head].dlc = dlc;
	for (i = 0u; i < dlc; i++) { s_rxq[s_rxq_head].data[i] = data[i]; }

	s_rxq_head = next;
}

/*==============================================================================
 *  ★ 2026-11-30 加：每路 CAN 的发送健康状态
 *
 *  ★ 做了什么
 *    按通道记录装邮箱成功/失败的次数和连续失败数。连续失败到阈值就判 DOWN，
 *    路由不再往它推帧；DOWN 后每 5 秒只试发一帧探活。
 *
 *  ★ 为什么需要
 *    CAN2 总线上没有第二个节点，发出的帧得不到应答，bxCAN 一直重传，
 *    3 个发送邮箱被占死。原来每帧都先试发、失败再进 8 格后备队列，
 *    队列一满就 g_gw_txq_drop++，约 70 次/秒的丢弃把"真丢帧"计数污染成 98 万。
 *
 *  ★ 阈值和周期的依据
 *    70 帧/秒是 2026-11-30 实测：Q 的 c2rt 在 3 小时 54 分里涨 984667，
 *    合 70.1 帧/秒。20 次连续失败约 0.29 秒，比一次主循环长得多，
 *    又短到不会让后备队列反复灌满。
 *
 *  ★ 影响什么
 *    DOWN 的通道不再进后备队列，也不再增加 g_gw_txq_drop；
 *    被跳过的帧单独记在 g_gw_dst_down 和该通道的 skip 里。
 *============================================================================*/
#define GW_CH_DOWN_FAILS   20u      /* 连续失败到这个数就判 DOWN */
#define GW_CH_PROBE_MS     5000u    /* DOWN 后每 5 秒探活一次 */
#define GW_CH_PROBE_ID     0x7FFu   /* 探活帧 ID，不在任何路由表里，DLC 0 */

typedef struct
{
    uint8_t  state;          /* CAN_GW_CH_UP / CAN_GW_CH_DOWN */
    uint32_t ok;             /* 装邮箱成功次数（只统计路由发送） */
    uint32_t fail;           /* 装邮箱失败次数 */
    uint32_t run;            /* 当前连续失败次数 */
    uint32_t skip;           /* 因本通道 DOWN 被跳过的帧数 */
    uint32_t probe_n;        /* 探活尝试次数 */
    uint32_t probe_fail;     /* 探活失败次数 */
    uint32_t recover_n;      /* 从 DOWN 恢复的次数 */
    uint32_t last_probe_ms;  /* 最近一次探活时刻，0 = 还没探过 */
} GwChHealth_t;

static GwChHealth_t s_ch[2];

volatile uint32_t g_gw_dst_down = 0u;

/* ★ 取通道状态：越界按 UP 处理（路由表只有 0/1，越界属于代码错，不在这里防） */
static uint8_t Gw_ChState(uint8_t ch)
{
    return (ch < 2u) ? s_ch[ch].state : (uint8_t)CAN_GW_CH_UP;
}

/* ★ 每次装邮箱后更新健康
 * · 只统计 CanGw_SendStdCh（路由发送）；ISO-TP/应用层的 CanGw_SendStd 不计入，
 *   否则 OTA 突发时邮箱短暂满会被误判成总线故障
 * · 成功一次就把连续失败清零：总线恢复后第一次装邮箱成功就该恢复转发
 */
static void Gw_ChOnSend(uint8_t ch, uint8_t ok)
{
    GwChHealth_t *h;

    if (ch >= 2u) { return; }
    h = &s_ch[ch];

    if (ok != 0u)
    {
        h->ok++;
        h->run = 0u;
        return;
    }

    h->fail++;
    if (h->run < 0xFFFFFFFFu) { h->run++; }

    if ((h->state == (uint8_t)CAN_GW_CH_UP) && (h->run >= GW_CH_DOWN_FAILS))
    {
        h->state         = (uint8_t)CAN_GW_CH_DOWN;
        h->last_probe_ms = HAL_GetTick();   /* 从判定这一刻开始算 5 秒 */
    }
}
/* ★ 在指定通道上发一帧（ch：0 = CAN1，1 = CAN2）
 * · 返回 HAL_OK 只代表装进邮箱，不代表总线上已经发完 */
HAL_StatusTypeDef CanGw_SendStdCh(uint8_t ch, uint16_t std_id, const uint8_t *data, uint8_t len)
{
	CAN_TxHeaderTypeDef header = {0};
	CAN_HandleTypeDef  *h = (ch != 0u) ? &hcan2 : &hcan1;
	uint8_t  buf[8] = {0};
	uint32_t mailbox = 0u;

	if (len > 8u) { return HAL_ERROR; }
	if ((data == NULL) && (len > 0u)) { return HAL_ERROR; }
	if (len > 0u) { memcpy(buf, data, (size_t)len); }

	header.StdId              = (uint32_t)std_id & 0x7FFu;
	header.ExtId              = 0u;
	header.IDE                = CAN_ID_STD;
	header.RTR                = CAN_RTR_DATA;
	header.DLC                = len;
	header.TransmitGlobalTime = DISABLE;

	if (HAL_CAN_AddTxMessage(h, &header, buf, &mailbox) != HAL_OK)
	{
		Gw_ChOnSend(ch, 0u);
		return HAL_ERROR;
	}
	Gw_ChOnSend(ch, 1u);
	if (ch != 0u) { g_can2_tx_frames++; }
	return HAL_OK;
}

/* ★ TX 后备队列（2026-11-24 加）
 * 做了什么：转发时如果目标通道邮箱已满，帧先进这里，下一轮再发
 * 为什么不能就地重试：在同步路径里 HAL_Delay 重试，正是把主循环拖到 334 ms 的做法
 * 为什么 8 格：最坏是两路各 4 帧一串，8 格够两轮；真满了才丢并计数
 * 怎么验证：Q 里 c2rt 与 c2tx 的增量应当相等，txd 保持 0
 */
typedef struct {
	uint16_t id;
	uint8_t  ch;
	uint8_t  dlc;
	uint8_t  data[8];
} GwTxItem_t;

#define GW_TXQ_LEN   8u

static GwTxItem_t s_txq[GW_TXQ_LEN];
static uint8_t     s_txq_head = 0u;
static uint8_t     s_txq_tail = 0u;
volatile uint32_t  g_gw_txq_drop = 0u;

static void Gw_TxPush(uint8_t ch, uint16_t id, const uint8_t *data, uint8_t dlc)
{
	uint8_t next = (uint8_t)((s_txq_head + 1u) % GW_TXQ_LEN);
	uint8_t i;

	if (next == s_txq_tail)
	{
		g_gw_txq_drop++;
		return;
	}
	if (dlc > 8u) { dlc = 8u; }

	s_txq[s_txq_head].ch  = ch;
	s_txq[s_txq_head].id  = id;
	s_txq[s_txq_head].dlc = dlc;
	for (i = 0u; i < dlc; i++) { s_txq[s_txq_head].data[i] = data[i]; }

	s_txq_head = next;
}

/* ★ 每轮先清后备队列：发成功才出队，失败就停
 * · 失败说明邮箱还满着，继续试只是空转，留给下一轮（2 ms 后）
 * · 每次最多清一整圈，防止挤占主循环 */
void CanGw_TxFlush(void)
{
	uint8_t n = 0u;

	while ((s_txq_tail != s_txq_head) && (n < GW_TXQ_LEN))
	{
		uint8_t  ch  = s_txq[s_txq_tail].ch;
		uint16_t id  = s_txq[s_txq_tail].id;
		uint8_t  dlc = s_txq[s_txq_tail].dlc;
		uint8_t  buf[8] = {0};
		uint8_t  i;

		for (i = 0u; i < dlc; i++) { buf[i] = s_txq[s_txq_tail].data[i]; }

		if (Gw_ChState(ch) == (uint8_t)CAN_GW_CH_DOWN)
		{
			/* 目标通道已判 DOWN：这条排队帧不再试发，直接丢掉并记"跳过"
			 * 不能 break：排在它后面的 CAN1 帧会被队头堵死
			 * 丢的帧只记 g_gw_dst_down，不碰 g_gw_txq_drop（那是队列满的真丢弃） */
			s_ch[ch].skip++;
			g_gw_dst_down++;
			s_txq_tail = (uint8_t)((s_txq_tail + 1u) % GW_TXQ_LEN);
			n++;
			continue;
		}
		if (CanGw_SendStdCh(ch, id, buf, dlc) != HAL_OK)
		{
			break;
		}
		s_txq_tail = (uint8_t)((s_txq_tail + 1u) % GW_TXQ_LEN);
		n++;
	}
}

/* ★ 主循环里排空队列并按表转发
 * · 没命中路由表的帧只计数（g_gw_route_miss），以后要查"漏了什么"就看它
 * · 一轮最多处理一整圈，防止某条通道灌得太快把主循环钉死 */
void CanGw_RouteDrain(void)
{
	uint8_t n = 0u;

	while ((s_rxq_tail != s_rxq_head) && (n < GW_RXQ_LEN))
	{
		uint16_t id  = s_rxq[s_rxq_tail].id;
		uint8_t  ch  = s_rxq[s_rxq_tail].ch;
		uint8_t  dlc = s_rxq[s_rxq_tail].dlc;
		uint8_t  buf[8] = {0};
		uint8_t  i;
		uint8_t  hit = 0u;

		for (i = 0u; i < dlc; i++) { buf[i] = s_rxq[s_rxq_tail].data[i]; }

		/* ★ 2026-11-26 加：解出第二块 F103 的传感器帧给界面用
		 * · 字节布局在 F103 那边的 main.c 里，改一边必须改另一边
		 * · 0x1B1：计次 4 字节 + 电平 1 + 对射 AO 2 字节 + 标记
		 * · 0x1B2：避障 AO 2 字节 + DO 1 + 软阈值 1 + 事件数 2 + 标记 */
		if ((id == 0x1B1u) && (dlc >= 6u))
		{
			g_node_beam    = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
			                 ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
			g_node_st      = buf[4];
			g_node_beam_ao = (uint16_t)((uint16_t)buf[5] | ((uint16_t)buf[6] << 8));
		}
		else if ((id == 0x1B2u) && (dlc >= 4u))
		{
			g_node_ir_ao = (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
			g_node_do    = buf[2];
			g_node_near  = buf[3];
		}

		for (i = 0u; i < (uint8_t)GW_ROUTE_CNT; i++)
		{
			if ((s_routes[i].src_ch == ch) && (s_routes[i].src_id == id))
			{
				uint8_t dst = s_routes[i].dst_ch;

				if (Gw_ChState(dst) == (uint8_t)CAN_GW_CH_DOWN)
				{
					/* 目标通道不可用：不试发、不进后备队列，单独计数
					 * CAN2 空总线时这里每秒吃掉约 70 帧，g_gw_txq_drop 不再涨 */
					s_ch[dst].skip++;
					g_gw_dst_down++;
				}
				else if (CanGw_SendStdCh(dst, s_routes[i].dst_id, buf, dlc) != HAL_OK)
				{
					Gw_TxPush(dst, s_routes[i].dst_id, buf, dlc);
				}
				g_gw_route_hit++;
				if (s_routes[i].src_ch != 0u) { g_gw_up_hit++; }
				hit = 1u;
				break;
			}
		}
		if (hit == 0u) { g_gw_route_miss++; }

		s_rxq_tail = (uint8_t)((s_rxq_tail + 1u) % GW_RXQ_LEN);
		n++;
	}
}

/*==============================================================================
 *  ★ 2026-11-30 加：CANST 回包与通道探活
 *
 *  ★ 做了什么
 *    Gw_ChAppend 拼一路的状态，CanGw_FormatStatus 拼成 CANST 一整行；
 *    CanGw_HealthPoll 检查 DOWN 的通道，到 5 秒就试发一帧探活。
 *
 *  ★ 探活帧怎么选
 *    用 0x7FF、DLC 0：不在本工程任何路由表里，不会和业务 ID 冲突；
 *    总线上即使有别的节点收到，DLC 0 也没有数据可解。
 *
 *  ★ 为什么探活只看"能不能装进邮箱"
 *    总线真的恢复后，卡住的 3 个发送邮箱会先把旧帧发出去，空出来之后
 *    探活帧才装得进去；装进去了再把状态标回 UP，转发自动恢复。
 *    这里不阻塞等应答，主循环最多多一次装邮箱的调用。
 *
 *  ★ 怎么验证
 *    CAN2 空总线：CANST 里 c2=DOWN、dd 每秒涨约 70、pn 每 5 秒加一；
 *    CANST R 之后先 UP，几十毫秒内又回 DOWN（连续失败重新到 20）。
 *============================================================================*/
static uint16_t Gw_ChAppend(char *out, uint16_t used, uint16_t max, uint8_t ch)
{
    const GwChHealth_t *h = &s_ch[ch];
    char     psbuf[12];
    uint32_t age;
    int      r;

    if (used >= (uint16_t)(max - 1u)) { return used; }

    if (h->probe_n == 0u)
    {
        (void)snprintf(psbuf, sizeof(psbuf), "-");
    }
    else
    {
        age = (uint32_t)(HAL_GetTick() - h->last_probe_ms) / 1000u;
        (void)snprintf(psbuf, sizeof(psbuf), "%lu", (unsigned long)age);
    }

    r = snprintf(out + used, (size_t)(max - used),
                 "c%u=%s ok=%lu fail=%lu run=%lu sk=%lu pn=%lu pf=%lu rc=%lu ps=%s ",
                 (unsigned)(ch + 1u),
                 (h->state == (uint8_t)CAN_GW_CH_DOWN) ? "DOWN" : "UP",
                 (unsigned long)h->ok,
                 (unsigned long)h->fail,
                 (unsigned long)h->run,
                 (unsigned long)h->skip,
                 (unsigned long)h->probe_n,
                 (unsigned long)h->probe_fail,
                 (unsigned long)h->recover_n,
                 psbuf);

    if (r <= 0) { return used; }
    if ((uint32_t)r >= (uint32_t)(max - used)) { return (uint16_t)(max - 1u); }
    return (uint16_t)(used + (uint16_t)r);
}

/* ★ 拼 CANST 一整行，返回写入的字符数（不含结尾的 0） */
uint16_t CanGw_FormatStatus(char *out, uint16_t max)
{
    uint16_t used;
    uint32_t q;
    uint32_t tec1;
    uint32_t tec2;
    int      r;

    if (max < 16u) { return 0u; }

    used = (uint16_t)snprintf(out, (size_t)max, "CANST ");

    used = Gw_ChAppend(out, used, max, 0u);
    used = Gw_ChAppend(out, used, max, 1u);

    q    = (uint32_t)((s_txq_head + GW_TXQ_LEN - s_txq_tail) % GW_TXQ_LEN);
    tec1 = (uint32_t)((hcan1.Instance->ESR >> 16) & 0xFFu);
    tec2 = (uint32_t)((hcan2.Instance->ESR >> 16) & 0xFFu);

    if (used >= (uint16_t)(max - 1u)) { return used; }

    r = snprintf(out + used, (size_t)(max - used),
                 "td=%lu dd=%lu q=%lu tec1=%lu tec2=%lu\r\n",
                 (unsigned long)g_gw_txq_drop,
                 (unsigned long)g_gw_dst_down,
                 (unsigned long)q,
                 (unsigned long)tec1,
                 (unsigned long)tec2);

    if (r <= 0) { return used; }
    if ((uint32_t)r >= (uint32_t)(max - used)) { return (uint16_t)(max - 1u); }
    return (uint16_t)(used + (uint16_t)r);
}

/* ★ DOWN 的通道每 5 秒试发一帧探活，成功就恢复转发 */
void CanGw_HealthPoll(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t  ch;

    for (ch = 0u; ch < 2u; ch++)
    {
        GwChHealth_t *h = &s_ch[ch];

        if (h->state != (uint8_t)CAN_GW_CH_DOWN) { continue; }
        if ((uint32_t)(now - h->last_probe_ms) < GW_CH_PROBE_MS) { continue; }

        h->last_probe_ms = now;
        h->probe_n++;

        if (CanGw_SendStdCh(ch, GW_CH_PROBE_ID, NULL, 0u) == HAL_OK)
        {
            h->state = (uint8_t)CAN_GW_CH_UP;
            h->run   = 0u;
            h->recover_n++;
        }
        else
        {
            h->probe_fail++;
        }
    }
}

/* ★ 调试口：把 DOWN 的通道强制标回 UP 并立刻探活一次
 * · 返回 1 = 探活成功，0 = 探活失败，2 = 本来就是 UP 没动，0xFF = 通道号非法
 * · 探活失败也先保持 UP：让正常转发在接下来的几十毫秒里重新累计失败、
 *   再次掉回 DOWN，这样"强制恢复 -> 探活 -> 再判 DOWN"整条分支都被执行到
 */
uint8_t CanGw_DebugForceUp(uint8_t ch)
{
    GwChHealth_t *h;

    if (ch >= 2u) { return 0xFFu; }
    h = &s_ch[ch];

    if (h->state != (uint8_t)CAN_GW_CH_DOWN) { return 2u; }

    h->state         = (uint8_t)CAN_GW_CH_UP;
    h->run           = 0u;
    h->last_probe_ms = HAL_GetTick();
    h->probe_n++;
    h->recover_n++;

    if (CanGw_SendStdCh(ch, GW_CH_PROBE_ID, NULL, 0u) == HAL_OK)
    {
        return 1u;
    }

    h->probe_fail++;
    return 0u;
}
/* 2026-11-27 加：原始帧队列
 * 做什么：中断只把收到的帧塞进来，解码全部交给主循环
 * 为什么：解码链有十几个分支，五帧连发时中断占用约 35 微秒，
 *   超过 SDIO 发送 FIFO 的补货窗口（6MHz 下约 21 微秒），触发 TX_UNDERRUN
 * 影响什么：每帧中断从 7 微秒降到 1~2 微秒；解码延后不到 1 毫秒
 */
#define GW_RAWQ_LEN   32u

typedef struct
{
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t tick_ms;
} GwRaw_t;

static volatile GwRaw_t s_rawq[GW_RAWQ_LEN];
static volatile uint8_t s_rawq_head;
static volatile uint8_t s_rawq_tail;
volatile uint32_t g_gw_rawq_ovf;

/* ★ 收到一帧
 * · 中断里只做取值和计数，不做任何打印和刷屏
 * · 数据直接写进 g_can_last_rx.data，主循环读来显示
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header = {0};

    /* 2026-11-24 加：CAN2 收到帧只做两件事——计数、入路由队列
     * 为什么不做 F103 那套解码：CAN2 是转发目标，不是采集来源；
     *   两边的字节布局并不相同，硬套会解出错值
     * 怎么验证：Q 里的 c2rx 随转发增长 */
    if (hcan->Instance == CAN2)
    {
	uint8_t buf2[8] = {0};

	if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, buf2) != HAL_OK)
	{
		return;
	}
	g_can2_rx_frames++;
	/* 只计数不入路由队列：路由表暂时只有 CAN1 到 CAN2 一个方向 */
	return;
    }

    if (hcan->Instance != CAN1)
    {
        return;
    }

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, g_can_last_rx.data) != HAL_OK)
    {
        return;
    }

    g_can_last_rx.id      = (header.IDE == CAN_ID_STD) ? header.StdId : header.ExtId;
    g_can_last_rx.dlc     = (uint8_t)header.DLC;
    g_can_last_rx.tick_ms = HAL_GetTick();
    g_can_rx_frames++;

    /* ★ 2026-11-28 修：ISO-TP 流控帧必须在这里认，不能放到主循环的 CanGw_Decode
     *
     * 为什么
     *   发送侧 CanGw_WaitFc() 是在主循环里死等的，而能解析流控帧的
     *   CanGw_Decode() 也是主循环调的。等的人把唯一能叫醒它的那个循环堵死了，
     *   于是每次都等满 20 ms 超时再盲发。实测 Q 里 fc=0 / to=328，
     *   而 PCAN 在总线上抓到记录仪 1 ms 就回了 30 08 00 的流控帧。
     *   一个 256 字节块白等 20 ms，这就是 OTA 只有 2.4 KB/s 的根因。
     *
     * 为什么可以放回中断
     *   2026-11-27 把整批解码挪出中断，是因为约 5 微秒/帧会把 SDIO 发送
     *   FIFO 饿空。流控识别是个例外：它只搬 3 个字节、不做任何等待，
     *   而且只有 ID 命中 0x3E0 的帧才进来，正常遥测帧只多一次比较。
     *
     * 怎么验证
     *   Q 里 fc 随每块增长、to 不再增长；同样的 OTA 传输时间应显著缩短。 */
    if ((g_can_last_rx.id == CAN_GW_ISOTP_ID_RESP) &&
        (g_can_last_rx.dlc >= 3u) &&
        ((g_can_last_rx.data[0] & 0xF0u) == 0x30u))
    {
        s_isotp_fwd.fc_fs    = (uint8_t)(g_can_last_rx.data[0] & 0x0Fu);
        s_isotp_fwd.fc_bs    = g_can_last_rx.data[1];
        s_isotp_fwd.fc_stmin = g_can_last_rx.data[2];
        s_isotp_fwd.fc_ready = 1u;
    }

    /* ★ 2026-11-28 加：探针，记录仪回包落地的时刻
     * · 只认 0x3E0 的单帧（PCI 高 4 位为 0），那是 UDS 的 0x76 肯定响应
     * · 这里只记时刻，间隔由主循环处理下一个首帧时算，中断里不做减法
     * · 没有这一条，整块时间就分不清是记录仪在干活还是 PC 在等
     */
    if ((g_can_last_rx.id == CAN_GW_ISOTP_ID_RESP) &&
        ((g_can_last_rx.data[0] & 0xF0u) == 0x00u))
    {
        uint32_t now = PROF_NOW();

        if (s_pf_lastcf_valid != 0u)
        {
            uint32_t d = now - s_pf_lastcf;

            g_pf_rec_cyc += (uint64_t)d;
            Pf_Max(&g_pf_rec_max, d);
            g_pf_rec_n++;
            s_pf_lastcf_valid = 0u;
        }

        s_pf_rsp         = now;
        s_pf_rsp_pending = 1u;
    }

    /* 2026-11-27 改：中断只入队，一个字节都不解 */
    {
        uint8_t next = (uint8_t)(s_rawq_head + 1u);

        if ((uint8_t)(next - s_rawq_tail) < GW_RAWQ_LEN)
        {
            volatile GwRaw_t *slot = &s_rawq[s_rawq_head % GW_RAWQ_LEN];
            uint8_t i;

            slot->id      = g_can_last_rx.id;
            slot->dlc     = g_can_last_rx.dlc;
            slot->tick_ms = g_can_last_rx.tick_ms;
            for (i = 0u; i < 8u; i++)
            {
                slot->data[i] = g_can_last_rx.data[i];
            }
            __DMB();
            s_rawq_head = next;
        }
        else
        {
            g_gw_rawq_ovf++;
        }
    }

    return;
}

/*==============================================================================
 *  解码：原来在中断里，2026-11-27 挪到主循环
 *
 *  做了什么
 *    抓帧、ISO-TP 流控识别、0x101~0x105 逐帧解包、交 SD 账本攒行、入路由队列。
 *
 *  为什么挪出来
 *    这十几行分支加起来约 5 微秒/帧，五帧连发就是 25 微秒以上，
 *    足以把 SDIO 的发送 FIFO 饿空（TX_UNDERRUN）。
 *
 *  怎么验证
 *    g_sdlog.last_hal_err 不再出现 0x10。
 *============================================================================*/
/*==============================================================================
 *  0x102 状态心跳的统计与对时（P0 从解码分支里拆出来）
 *
 *  做什么
 *    StatDrop 在写字段前按“上一帧 seq”算丢帧；
 *    StatAfter 在写字段后处理布局标志与网关 RTC 校准。
 *
 *  为什么拆前后两段
 *    原分支先用帧里的 seq 和 s_data.seq（旧值）比较，再把新值写回去。
 *    字段改成查表写之后，必须先算差值，否则会拿新值和新值比，drop 恒 0。
 *
 *  影响什么
 *    只有 0x102 多两次调用；值、计数、对时条件与改前一致。
 *============================================================================*/
static void CanGw_StatDrop(const GwRaw_t *f)
{
    uint16_t seq = (uint16_t)((uint16_t)f->data[0] |
                              ((uint16_t)f->data[1] << 8));

    if (s_data.stat_frames != 0u)
    {
        uint16_t expect = (uint16_t)(s_data.seq + 1u);

        if (seq != expect)
        {
            /* 只有“往前跳”才算丢帧；对面复位后 seq 从 1 重来，差值接近 65535 */
            uint16_t gap = (uint16_t)(seq - expect);

            if (gap < 0x8000u)
            {
                s_data.drop += gap;
            }
        }
    }
}

static void CanGw_StatAfter(void)
{
    s_data.layout_ok = (uint8_t)((s_data.proto_ver == GW_LAYOUT_VER) ? 1u : 0u);
    if (s_data.layout_ok == 0u)
    {
        s_data.layout_bad++;
    }

    /* 2026-11-28 加：网关自己手里有可信时间时，不许被记录仪覆盖 */
    if (Rtc_TrustGet() == 0u)
    {
        int32_t diff = (int32_t)(Rtc_GetUnix() - s_data.rtc);

        if ((s_data.rtc > 1600000000u) && ((diff > 2) || (diff < -2)))
        {
            Rtc_SetUnix(s_data.rtc);
        }
    }
}

static void CanGw_Decode(const GwRaw_t *f)
{

    /* 2026-11-27 加：把这一帧交给 SD 镜像账本攒行
     * 做什么：按 ID 把五帧各自的值存起来，等 0x105 到齐再认定一行
     * 为什么放在解码分支之前：下面几个 else if 里有提前 return，放后面会漏帧
     * 影响什么：中断里只搬字段和计数，拼文本与写卡都在主循环里做
     * 怎么验证：g_sdlog.row_ok 每秒涨 10，row_bad 保持 0 */
    SdLog_OnFrame(f->id, f->data, f->dlc);

    /* 2026-11-27 加：给网关的设备表打一次点
     * 做什么：按 CAN ID 段认出是哪台设备，记下"它刚才还在说话"
     * 为什么单独一张表：网关该认识"设备"，而不是"温度湿度"这些记录仪的字段
     * 影响什么：一次 ID 段比较 + 几个赋值，在主循环里，不进中断
     * 怎么验证：两台设备在线时界面上有两张卡；拔掉一台 1.5 秒后它变灰 */
    /* 2026-11-27 改：设备自描述帧走专门的处理，其余帧按 ID 段认设备。
     * 为什么分开：DEVINFO 是"我是谁"，数据帧是"我在量什么"，
     *   两者混在同一个函数里会让 GwDev_OnFrame 越写越像记录仪解析器。 */
    if (f->id == GW_DEVINFO_ID)
    {
        GwDev_OnDevInfo(f->data, f->dlc);
    }
    else
    {
        GwDev_OnFrame((uint16_t)f->id);
    }

    /* 2026-11-24 加：入路由队列，由主循环决定要不要转出去 */
    Gw_RxPush(0u, (uint16_t)f->id, f->data, f->dlc);

    /* ★ 抓帧：只要 ID 对上就抄一份，放在解码分支之前
     *   · 放在前面是因为要抓的是"任意 ID"，不限于 0x101/0x102 那两个分支
     *   · 只抄 8 个字节，中断里的开销可以忽略 */
    if (g_can_cap_id == f->id)
    {
        uint8_t ci;

        for (ci = 0u; ci < 8u; ci++)
        {
            g_can_cap_data[ci] = f->data[ci];
        }
        g_can_cap_dlc = f->dlc;
        g_can_cap_hit = 1u;
        g_can_cap_cnt++;
    }

    /* ★ ISO-TP 流控帧识别已挪回接收中断（2026-11-28）
     *
     * 为什么要挪
     *   这里跑在主循环，而 CanGw_WaitFc() 也在主循环里死等流控帧。
     *   两个都在主循环，等于等的人把唯一能叫醒它的代码堵死了，永远等不到。
     *   实测 Q 里 fc=0 / to=328，而 PCAN 在总线上抓到记录仪 1 ms 就回了流控。
     *
     * 性质
     *   2026-11-23 的这里原本写着"中断里只搬 3 个字节进状态"，
     *   说明它本来就该在中断。是 2026-11-27 为了 SDIO 不饿死而把整批解码
     *   外移到主循环时，把流控识别一起带出来了 —— 属于外移带出的回归。
     *   现在它在 HAL_CAN_RxFifo0MsgPendingCallback 里，说明也写在那儿。 */
    /* ★ 点表种子驱动的实时解码（P0，2026-11-28）
     * 做什么：0x101~0x105 的字节到字段映射改查 g_pt_frame / g_pt_ch
     * 为什么：这四处硬编码要能被 pt_export.py 从同一份常量导出成 DEV.TXT
     * 影响什么：字段值、帧计数、时间戳、布局门控与改前一致
     * 怎么验证：pt_verify.py 比对 24 个寄存器与 CSV；hostsim 逐字节回放 */
    {
        const PtFrameSeed_t *fr = Pt_SeedFrameOf((uint16_t)f->id);

        if (fr != NULL)
        {
            uint8_t k;

            if (f->dlc < fr->dlc)
            {
                return;
            }
            /* 扩展帧：布局版本不符就一个字节都不解（沿用 2026-11-24 的判断） */
            if ((fr->gate_layout != 0u) && (s_data.layout_ok == 0u))
            {
                return;
            }

            /* 0x102 的丢帧统计必须在写 s_data.seq 之前算，否则拿新值比新值 */
            if (fr->can_id == 0x102u)
            {
                CanGw_StatDrop(f);
            }

            for (k = 0u; k < fr->ch_cnt; k++)
            {
                const PtChSeed_t *ch = &g_pt_ch[fr->ch_first + k];

                Pt_SeedStoreSdata((uint8_t *)&s_data + ch->s_off, ch->type,
                                  Pt_SeedExtract(f->data, ch->off, ch->type));
            }

            if (fr->cnt_off != 0xFFFFu)
            {
                uint32_t *pcnt = (uint32_t *)((uint8_t *)&s_data + fr->cnt_off);

                (*pcnt)++;
            }
            if (fr->stamp_off != 0xFFFFu)
            {
                *(uint32_t *)((uint8_t *)&s_data + fr->stamp_off) = f->tick_ms;
            }

            if (fr->can_id == 0x102u)
            {
                CanGw_StatAfter();
            }
            return;
        }
    }

    /* ★ 命令 ACK（2026-11-24 加）：F103 收到 0x201 之后回 0x301
     * · data[0] 回显命令码，data[1] 是执行结果，0 表示成功
     * · 中断里只记状态不打印，主循环和命令通道自己来读 */
    if ((f->id == CAN_GW_ID_ACK) && (f->dlc >= 2u))
    {
        s_cmd.ack_code   = f->data[0];
        s_cmd.ack_result = f->data[1];
        s_cmd.ack_tick   = f->tick_ms;
        s_cmd.ack_cnt++;
    }
    /* ★ 故障告警（2026-11-24 加）：F103 在 Event_LogFail 时发 0x080
     * · data[0]=通道 data[1]=原因 data[2..3]=该通道累计次数（小端）
     * · 中断里只搬字段，判断和显示交给命令通道与界面 */
    else if ((f->id == CAN_GW_ID_ALARM) && (f->dlc >= 4u))
    {
        s_alarm.ch     = f->data[0];
        s_alarm.reason = f->data[1];
        s_alarm.count  = (uint16_t)((uint16_t)f->data[2] |
                                    ((uint16_t)f->data[3] << 8));
        s_alarm.tick   = f->tick_ms;
        s_alarm.total++;
    }
}

/*==============================================================================
 *  主循环侧：把原始帧队列里的帧逐个解出来
 *
 *  做了什么
 *    按先进先出取出 GwRaw_t，再走原来的整条解码链。
 *
 *  为什么用局部变量而不是直接解队列里的槽
 *    队列那头可能随时被中断写下一个槽，用局部快照最稳。
 *
 *  怎么验证
 *    row_ok 仍然每秒涨 10，g_gw_rawq_ovf 保持 0。
 *============================================================================*/
void CanGw_ProcessRaw(void)
{
    GwRaw_t f;
    uint8_t i;

    while (s_rawq_tail != s_rawq_head)
    {
        volatile GwRaw_t *slot = &s_rawq[s_rawq_tail % GW_RAWQ_LEN];

        f.id      = slot->id;
        f.dlc     = slot->dlc;
        f.tick_ms = slot->tick_ms;
        for (i = 0u; i < 8u; i++)
        {
            f.data[i] = slot->data[i];
        }
        __DMB();
        s_rawq_tail++;

        /* 兼容：还有别的代码读这个全局，保持它有最新值 */
        g_can_last_rx.id      = f.id;
        g_can_last_rx.dlc     = f.dlc;
        g_can_last_rx.tick_ms = f.tick_ms;
        for (i = 0u; i < 8u; i++)
        {
            g_can_last_rx.data[i] = f.data[i];
        }

        CanGw_Decode(&f);
    }
}

/* ★ 取最新遥测值 */
const CanGwData_t *CanGw_GetData(void)
{
    return &s_data;
}

/* ★ 维护链路有效标志
 * · 判据只有一个：最近 500 毫秒内收到过 0x101
 * · 没有用错误中断来判断，因为总线安静时不会有错误，但也没数据 */
void CanGw_Poll(void)
{
    /* 2026-11-27 加：先把中断攒下的原始帧解出来。
     * 后面的 TxFlush 和链路有效标志都依赖解码结果。 */
    CanGw_ProcessRaw();

    /* 2026-11-24 加：双通道路由。放在维护链路标志之前，
     * 因为标志依赖解码结果，而路由只依赖帧本身 */
    /* 2026-11-24 加：先把上一轮没发出去的帧补发掉，再收新的 */
    CanGw_TxFlush();

    /* 2026-11-24 加：CAN2 用轮询收帧，不挂中断
     * 为什么：回环自检必须自己轮询拿帧，一旦挂了中断就会被回调抢走；
     *   而且 CAN2 现在没有业务负载，2 ms 一轮足够（一帧 250 us，FIFO 3 级）
     * 怎么验证：Q 里 c2rx 和 c2tx 应该同步增长
     */
    {
	CAN_RxHeaderTypeDef rx2 = {0};
	uint8_t buf3[8];

	while (HAL_CAN_GetRxFifoFillLevel(&hcan2, CAN_RX_FIFO0) > 0u)
	{
		if (HAL_CAN_GetRxMessage(&hcan2, CAN_RX_FIFO0, &rx2, buf3) != HAL_OK)
		{
			break;
		}
		g_can2_rx_frames++;
	}
    }

    CanGw_RouteDrain();

    /* 2026-11-30 加：DOWN 的通道每 5 秒试发一帧探活 */
    CanGw_HealthPoll();

    if (s_data.frames == 0u)
    {
        s_data.valid = 0u;
        return;
    }

    s_data.valid = ((HAL_GetTick() - s_data.last_tick) < CAN_GW_TIMEOUT_MS)
                   ? 1u : 0u;
}

/* ★ 错误状态变化
 * · 错误中断挂在 CAN1_SCE 上，这里只统计不处理
 * · 应答错误说明总线上只有自己一个节点，或者对端没上电
 * · bus-off 说明波特率不匹配或者 CANH/CANL 接反、短路
 */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    uint32_t err = 0u;

    if (hcan->Instance != CAN1)
    {
        return;
    }

    err = HAL_CAN_GetError(hcan);
    g_can_last_err = err;
    g_can_err_cnt++;

    if ((err & HAL_CAN_ERROR_ACK) != 0u)
    {
        g_can_ack_err++;
    }
    if ((err & HAL_CAN_ERROR_BOF) != 0u)
    {
        g_can_busoff_cnt++;
    }
}

/* ★ 中断入口
 * · HAL 的中断处理在 stm32f4xx_hal_can.c 里，这里只做转发
 * · stm32f4xx_it.c 里没有 CAN 的中断函数，不会重复定义
 */
void CAN1_TX_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}

void CAN1_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}


void CAN2_TX_IRQHandler(void)
{
	HAL_CAN_IRQHandler(&hcan2);
}

void CAN2_RX0_IRQHandler(void)
{
	HAL_CAN_IRQHandler(&hcan2);
}

void CAN2_SCE_IRQHandler(void)
{
	HAL_CAN_IRQHandler(&hcan2);
}

void CAN1_SCE_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}
