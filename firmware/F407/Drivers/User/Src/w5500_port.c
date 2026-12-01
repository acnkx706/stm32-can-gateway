/**
  ******************************************************************************
  * @file    w5500_port.c
  * @brief   W5500 移植层：SPI 总线 + GPIO + ioLibrary 回调 + 5 步初始化
  ******************************************************************************
  * ★ 做了什么
  *    用 STM32 HAL 实现 ioLibrary 需要的 4 组回调：临界区、CS、单字节、突发
  *    把 GPIO/SPI 初始化、硬复位、寄存器校准、wizchip_init 收成一个入口
  *
  * ★ 为什么不用 HAL_SPI_MspInit
  *    lcd_spi_154.c 里已经有一个 HAL_SPI_MspInit，且只处理 SPI3
  *    HAL_SPI_Init 只会调用它，W5500 用的 SPI1/SPI2 引脚不会有人配
  *
  * ★ 影响什么
  *    PB10/PB12~PB15（SPI2）或 PA4~PA7（SPI1）被本文件独占
  *    临界区回调会短时关中断，CAN 接收中断推迟到退出临界区之后
  *
  * ★ 怎么验证
  *    跑 W5500_PortTest()，打印 VERSIONR = 0x04 即为通；失败时 W5500_PortLastStep() 给出停在第几步
  ******************************************************************************
  */

#include "w5500_port.h"
#include "main.h"
#include "usart.h"

#include "wizchip_conf.h"
#include "w5500.h"

/* 2026-11-30 加：自愈要重开五个服务的 socket，并格式化 WDRST S 的回包 */
#include "net_tcp.h"
#include "net_up.h"
#include "web_srv.h"
#include "modbus_tcp.h"
#include <stdio.h>

/* ==========================================================================
 *  2026-11-22: SPI selection switch.
 *  Set W5500_USE_SPI1 to 1 AFTER rewiring the module to SPI1 pins.
 *
 *  SPI2 (default, current wiring):
 *      PB13 SCK / PB14 MISO / PB15 MOSI / PB12 CS / PB1 RST
 *      APB1 = 42 MHz, max SCLK = 21 MHz (prescaler /2)
 *  SPI1 (needs rewiring):
 *      PA5  SCK / PA6  MISO / PA7  MOSI / PA4  CS / PB1 RST
 *      APB2 = 84 MHz, max SCLK = 42 MHz (prescaler /2)
 *
 *  Why: at 0.656 MHz the W5500 silently drops Sn_CR commands (96/96 failed).
 *       At 21 MHz commands are accepted but SPI reads still glitch now and
 *       then. SPI1 can double SCLK to 42 MHz; that is the next variable to try.
 *
 *  RST stays on PB1 in both configurations, so it needs its own port macro.
 *  2026-11-29: moved RST PB10 -> PB1 so that PB10/PB11 become USART3 for the
 *  ToF Modbus RTU master. RST is a plain output, any idle GPIO works; PB1 was
 *  picked because it has no alternate function and no strapping role.
 * ========================================================================== */
#define W5500_USE_SPI1      1

#if (W5500_USE_SPI1 == 0)
  #define W5500_SPI           SPI2
  #define W5500_SPI_CLK_EN()  __HAL_RCC_SPI2_CLK_ENABLE()
  #define W5500_PORT          GPIOB
  #define W5500_SCK_PIN       GPIO_PIN_13
  #define W5500_MISO_PIN      GPIO_PIN_14
  #define W5500_MOSI_PIN      GPIO_PIN_15
  #define W5500_CS_PIN        GPIO_PIN_12
  #define W5500_RST_PORT      GPIOB
  #define W5500_RST_PIN       GPIO_PIN_1
  #define W5500_AF            GPIO_AF5_SPI2
  #define W5500_SPI_PRESCALER SPI_BAUDRATEPRESCALER_2   /* 42 MHz / 2 = 21 MHz */
#else
  #define W5500_SPI           SPI1
  #define W5500_SPI_CLK_EN()  __HAL_RCC_SPI1_CLK_ENABLE()
  #define W5500_PORT          GPIOA
  #define W5500_SCK_PIN       GPIO_PIN_5
  #define W5500_MISO_PIN      GPIO_PIN_6
  #define W5500_MOSI_PIN      GPIO_PIN_7
  #define W5500_CS_PIN        GPIO_PIN_4
  #define W5500_RST_PORT      GPIOB
  #define W5500_RST_PIN       GPIO_PIN_1
  #define W5500_AF            GPIO_AF5_SPI1
  #define W5500_SPI_PRESCALER SPI_BAUDRATEPRESCALER_2   /* SPI1: 84 MHz / 2 = 42 MHz */
  /* Use SPI_BAUDRATEPRESCALER_4 for 21 MHz (same speed, different bus) */
#endif

/* Both GPIOB (RST) and the SPI port clock must be on. */
#define W5500_GPIO_CLK_EN() do { \
        __HAL_RCC_GPIOB_CLK_ENABLE(); \
        __HAL_RCC_GPIOA_CLK_ENABLE(); \
    } while (0)

/* ★ 保存 PRIMASK：退出临界区时按原值恢复，嵌套调用不会提前开中断 */
static uint32_t s_primask = 0u;
static SPI_HandleTypeDef s_hspi2;
static uint8_t s_init_step = 0u;

/*==============================================================================
 *  ioLibrary 回调（临界区 / CS / 单字节 / 突发）
 *============================================================================*/

/* 进临界区：关中断并记下 PRIMASK，退出时按原值恢复 */
static void W5500_CrisEnter(void)
{
    s_primask = __get_PRIMASK();
    __disable_irq();
}

static void W5500_CrisExit(void)
{
    __set_PRIMASK(s_primask);
}

/* 片选：CS 拉低选中 W5500，低电平有效 */
static void W5500_CsSelect(void)
{
    HAL_GPIO_WritePin(W5500_PORT, W5500_CS_PIN, GPIO_PIN_RESET);
}

static void W5500_CsDeselect(void)
{
    HAL_GPIO_WritePin(W5500_PORT, W5500_CS_PIN, GPIO_PIN_SET);

    /* ★ CS 拉高后空转 8 次再返回
     *    W5500 的一帧以 CS 拉高结束，芯片内部还要一点时间收尾
     *    2026-11-22 实测省掉这段，RCR 连读 10 次有 2 次读成 0x10（应为 0x08）
     *    验证：W5500_DumpRegs 里 RCR 连打 10 次，应全为 0x08
     */
    {
        volatile uint32_t d = 8u;
        while (d > 0u) { d--; }
    }
}

/* ★ SPI 单字节读的成功计数 */
/* ★ SPI 单字节读的失败计数
 *    volatile：防止被 -O2 优化掉，调试器里能实时看，不参与流程判断 */
volatile uint32_t g_spi_ok_cnt  = 0u;
volatile uint32_t g_spi_err_cnt = 0u;

static uint8_t W5500_SpiReadByte(void)
{
    uint8_t tx = 0xFFu;
    uint8_t rx = 0x00u;
    HAL_StatusTypeDef st;

    st = HAL_SPI_TransmitReceive(&s_hspi2, &tx, &rx, 1u, 10u);

    if (st == HAL_OK)
    {
        g_spi_ok_cnt++;
    }
    else
    {
        g_spi_err_cnt++;
    }

    return rx;
}

static void W5500_SpiWriteByte(uint8_t wb)
{
    (void)HAL_SPI_Transmit(&s_hspi2, &wb, 1u, 10u);
}

/* ★ 突发读改成逐字节 TransmitReceive（发 0xFF，收回数据）
 * ★ 为什么
 *    2026-11-22 用 HAL_SPI_Receive 时 VERSIONR 正常，但 RTR 两字节读回 0x0710
 *    （应为 0x07D0），怀疑 Receive 发的占位字节和写路径不一致
 * ★ 影响什么
 *    每字节一次 HAL 调用，SCLK 21MHz 下吞吐低于 DMA 连续读
 * ★ 怎么验证
 *    W5500_DumpRegs 连读 RTR 10 次，应恒为 0x07D0
 */
static void W5500_SpiReadBurst(uint8_t *pBuf, uint16_t len)
{
    uint16_t i;
    uint8_t  tx;

    for (i = 0u; i < len; i++)
    {
        tx = 0xFFu;
        (void)HAL_SPI_TransmitReceive(&s_hspi2, &tx, &pBuf[i], 1u, 10u);
    }
}

static void W5500_SpiWriteBurst(uint8_t *pBuf, uint16_t len)
{
    uint16_t i;

    for (i = 0u; i < len; i++)
    {
        (void)HAL_SPI_Transmit(&s_hspi2, &pBuf[i], 1u, 10u);
    }
}

/*==============================================================================
 *  初始化入口
 *============================================================================*/

/* ★ SPI 初始化：模式 0（CPOL=0 / CPHA=0），8 位，MSB 先行
 * ★ 时钟
 *    当前接 SPI1：APB2 84MHz / 2 = 42MHz；改回 SPI2 时 APB1 42MHz / 2 = 21MHz
 * ★ 为什么不再降速
 *    2026-11-22 实测 0.656MHz 下 Sn_CR 命令被芯片静默丢弃（96/96 OPEN 失败）
 */
static void W5500_SpiInit(void)
{
    GPIO_InitTypeDef gpio = {0};

    W5500_GPIO_CLK_EN();
    W5500_SPI_CLK_EN();

    /* SCK / MISO / MOSI：复用推挽，上拉 */
    gpio.Pin       = W5500_SCK_PIN | W5500_MISO_PIN | W5500_MOSI_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = W5500_AF;
    HAL_GPIO_Init(W5500_PORT, &gpio);

    /* CS goes on the SPI port, RST may be on a different port. */
    gpio.Pin       = W5500_CS_PIN;
    gpio.Mode      = GPIO_MODE_OUTPUT_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(W5500_PORT, &gpio);

    gpio.Pin       = W5500_RST_PIN;
    HAL_GPIO_Init(W5500_RST_PORT, &gpio);

    W5500_CsDeselect();
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST_PIN, GPIO_PIN_SET);

    s_hspi2.Instance               = W5500_SPI;
    s_hspi2.Init.Mode              = SPI_MODE_MASTER;
    s_hspi2.Init.Direction         = SPI_DIRECTION_2LINES;
    s_hspi2.Init.DataSize          = SPI_DATASIZE_8BIT;
    s_hspi2.Init.CLKPolarity       = SPI_POLARITY_LOW;
    s_hspi2.Init.CLKPhase          = SPI_PHASE_1EDGE;
    s_hspi2.Init.NSS               = SPI_NSS_SOFT;
    /* 2026-11-22: SCLK MUST stay at ~21 MHz on this board.
     * At PCLK1/64 (0.656 MHz) every register / SRAM / VERSIONR access
     * succeeded, but Sn_CR commands were silently discarded:
     * 96/96 OPEN attempts returned SOCK_CLOSED in the G0 control group.
     * At PCLK1/2 (21 MHz) OPEN/LISTEN are accepted probabilistically
     * (measured 1..6 retries to SOCK_INIT, then SOCK_LISTEN).
     * The bounded retry loops in socket.c compensate for that. */
    s_hspi2.Init.BaudRatePrescaler = W5500_SPI_PRESCALER;
    s_hspi2.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    s_hspi2.Init.TIMode            = SPI_TIMODE_DISABLE;
    s_hspi2.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    s_hspi2.Init.CRCPolynomial     = 7u;
    (void)HAL_SPI_Init(&s_hspi2);
}

/* W5500 硬复位：RST 拉低 50ms，释放后再等 200ms（对齐第三方厂家例程，2026-11-22） */
static void W5500_HardReset(void)
{
    /* 2026-11-22: match NiRen vendor reference (USER/W5500.c,
     * W5500_Hardware_Reset): RST low 50 ms, then 200 ms after release.
     * Previous 2 ms / 5 ms is far shorter. SPI registers answer early,
     * but the internal PLL / socket engine needs the longer window;
     * the vendor also waits for PHYCFGR.LINK before any register access. */
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST_PIN, GPIO_PIN_RESET);
    HAL_Delay(50u);
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST_PIN, GPIO_PIN_SET);
    HAL_Delay(200u);
}

/* ★ 芯片初始化：软复位后重写 8 个 socket 缓冲和 RTR/RCR，读回校验，最多重试 3 次
 * ★ 为什么
 *    wizchip_sw_reset() 只拿一次 getMR() 当延时（几十 us），紧随的缓冲写入
 *    可能被未结束的复位吞掉；缓冲读回 0 时 OPEN 会静默失败（Sn_SR 停在 0x00）
 * ★ 影响什么
 *    只被 W5500_PortInit 调一次，失败返回 -1，初始化停在 step 3
 * ★ 怎么验证
 *    串口 [CHIP] socket buffer 2KB verified；W5500_DumpRegs 里 8 个 TXBUF/RXBUF 都应是 2
 */
static int8_t W5500_ChipInit(void)
{
    uint8_t i, retry, ok;

    for (retry = 0u; retry < 3u; retry++)
    {
        wizchip_sw_reset();
        HAL_Delay(50u);

        for (i = 0u; i < 8u; i++)
        {
            setSn_TXBUF_SIZE(i, 2u);
            setSn_RXBUF_SIZE(i, 2u);
        }

        setRTR(0x07D0u);
        setRCR(8u);

        ok = 1u;
        for (i = 0u; i < 8u; i++)
        {
            if ((getSn_TXBUF_SIZE(i) != 2u) || (getSn_RXBUF_SIZE(i) != 2u))
            {
                ok = 0u;
                break;
            }
        }

        if (ok != 0u)
        {
            printf("[CHIP] socket buffer 2KB verified, reset-retry=%u\r\n",
                   (unsigned)retry);
            return 0;
        }
    }

    printf("[CHIP] FATAL: socket buffer init failed after 3 tries\r\n");
    return -1;
}

int8_t W5500_PortInit(void)
{
    s_init_step = 1u;

    /* 第 1 步：GPIO 与 SPI 初始化 */
    W5500_SpiInit();
    s_init_step = 2u;

    /* 第 2 步：硬复位 W5500 */
    W5500_HardReset();
    s_init_step = 3u;

    /* 第 3 步：注册 4 组 ioLibrary 回调
     *    必须在 wizchip_init 之前注册，否则初始化内部拿到的是空回调 */
    reg_wizchip_cris_cbfunc(W5500_CrisEnter, W5500_CrisExit);
    reg_wizchip_cs_cbfunc(W5500_CsSelect, W5500_CsDeselect);
    reg_wizchip_spi_cbfunc(W5500_SpiReadByte, W5500_SpiWriteByte);
    reg_wizchip_spiburst_cbfunc(W5500_SpiReadBurst, W5500_SpiWriteBurst);

    /* 第 4 步：芯片初始化 + socket 缓冲
     *    wizchip_init 按参数写缓冲，之后的复位收尾由 W5500_ChipInit 重写并校验 */
    {
        static uint8_t txsize[8] = {2u, 2u, 2u, 2u, 2u, 2u, 2u, 2u};
        static uint8_t rxsize[8] = {2u, 2u, 2u, 2u, 2u, 2u, 2u, 2u};

        if (wizchip_init(txsize, rxsize) != 0)
        {
            return -1;
        }

        /* 2026-11-22: wizchip_init() calls wizchip_sw_reset() internally,
         * and that function uses only ONE getMR() as "for delay"
         * (wizchip_conf.c line 407, a few tens of microseconds). The 8 socket
         * TXBUF/RXBUF writes that follow can be swallowed by the still-running
         * reset -> buffer size 0 -> OPEN is silently ignored, Sn_SR stays 0x00.
         * This function was also written but NEVER CALLED (Keil warning
         * #177-D). Now re-write the sizes AFTER reset settles, verify by
         * read-back and retry up to 3 times. */
        if (W5500_ChipInit() != 0)
        {
            return -3;
        }
    }
    s_init_step = 4u;

    /* 第 5 步：读 VERSIONR，应为 0x04，否则返回 -2 */
    if (getVERSIONR() != W5500_VERSION_VAL)
    {
        return -2;
    }
    s_init_step = 5u;

    return 0;
}

/*==============================================================================
 *  网络参数（静态 IP，不用 DHCP）
 *
 *  MAC 首字节 0x02 = 本地管理地址，不会和真实网卡冲突
 *  网段 192.168.1.x，避开常见路由器的 192.168.0.x / 10.x
 *============================================================================*/
static wiz_NetInfo s_netinfo =
{
    {0x02u, 0x00u, 0x00u, 0x00u, 0x00u, 0x01u},   /* MAC */
    {192u, 168u, 1u, 100u},                      /* IP  */
    {255u, 255u, 255u, 0u},                       /* 子网掩码 */
    {192u, 168u, 1u, 1u},                         /* 网关 */
    {192u, 168u, 1u, 1u},                         /* DNS */
    NETINFO_STATIC
};

/* ★ 读 PHY 链路状态：1 = 网线连上对端，0 = 没连上或对端没通 */
uint8_t W5500_LinkUp(void)
{
    return (uint8_t)((getPHYCFGR() & 0x01u) != 0u);
}

/* ★ 写 MAC/IP/掩码/网关，打印后读 PHY 状态
 *    返回 1 = 链路已连上，0 = 没连上，先查网线和对端，不是 SPI 问题
 */
uint8_t W5500_NetInit(void)
{
    uint8_t phy;
    uint8_t i;

    wizchip_setnetinfo(&s_netinfo);

    printf("[W5500] MAC ");
    for (i = 0u; i < 6u; i++) { printf("%02X%s", s_netinfo.mac[i], (i < 5u) ? ":" : ""); }
    printf("\r\n");

    printf("[W5500] IP  %u.%u.%u.%u / %u.%u.%u.%u  GW %u.%u.%u.%u\r\n",
           s_netinfo.ip[0], s_netinfo.ip[1], s_netinfo.ip[2], s_netinfo.ip[3],
           s_netinfo.sn[0], s_netinfo.sn[1], s_netinfo.sn[2], s_netinfo.sn[3],
           s_netinfo.gw[0], s_netinfo.gw[1], s_netinfo.gw[2], s_netinfo.gw[3]);

    phy = getPHYCFGR();

    if ((phy & 0x01u) != 0u)
    {
        printf("[W5500] LINK UP, %s, %s duplex\r\n",
               ((phy & 0x02u) != 0u) ? "100M" : "10M",
               ((phy & 0x04u) != 0u) ? "full" : "half");
        return 1u;
    }

    printf("[W5500] LINK DOWN - check the RJ45 cable\r\n");
    return 0u;
}

/* ★ 2026-11-30 加：给 Web 读静态网络参数（见 w5500_port.h）
 * 为什么不在初始化时把 s_netinfo 变成非 static：
 *   谁都能改的全局会让"IP 只在一个地方配置"这条约束失效。
 */
void W5500_GetNetInfo(uint8_t *mac, uint8_t *ip, uint8_t *sn, uint8_t *gw)
{
    uint8_t i;

    if (mac != 0)
    {
        for (i = 0u; i < 6u; i++)
        {
            mac[i] = s_netinfo.mac[i];
        }
    }

    if (ip != 0)
    {
        for (i = 0u; i < 4u; i++)
        {
            ip[i] = s_netinfo.ip[i];
        }
    }

    if (sn != 0)
    {
        for (i = 0u; i < 4u; i++)
        {
            sn[i] = s_netinfo.sn[i];
        }
    }

    if (gw != 0)
    {
        for (i = 0u; i < 4u; i++)
        {
            gw[i] = s_netinfo.gw[i];
        }
    }
}

/*==============================================================================
 *  ★ 自愈：检测 + 硬复位 + PHY 复位 + 重新初始化（2026-11-30 加）
 *
 *  做什么：W5500_HealthPoll 每 100 ms 看一次芯片；命中组合判据时调
 *    W5500_Recover 做一次"长复位 + PHY 复位 + 全量重初始化 + 五个服务重开"。
 *
 *  为什么不能只重走 W5500_PortInit：两次失效都证明 ST-Link 复位 MCU 后
 *    固件重跑了 PortInit（RST 拉低 50 ms）照样救不回来，只有拔电才行；
 *    所以这里把 RST 脉冲拉到 200 ms，并在复位后额外做一次 PHY 寄存器复位。
 *
 *  影响什么：一次恢复阻塞约 1~2 s，期间主循环停住（IWDG 4 s 仍有余量）；
 *    恢复会断掉所有现有连接，这是设计行为。
 *
 *  怎么验证：WDRST 主动跑一次；TCPD 的 rc/rf/rl/lnk/sfc/cnd 可对账。
 *============================================================================*/

volatile W5500_Health_t g_w5500_health;

volatile uint32_t g_w5500_recover_cnt      = 0u;
volatile uint32_t g_w5500_recover_fail     = 0u;
volatile uint32_t g_w5500_recover_last_ms  = 0u;
volatile uint32_t g_w5500_recover_streak   = 0u;
volatile uint32_t g_w5500_sock_fail_streak = 0u;

static uint32_t s_sock_fail_first_ms = 0u;
static uint32_t s_health_tick        = 0u;
static uint32_t s_link_down_ms       = 0u;
static uint8_t  s_link_ever_up       = 0u;
static uint8_t  s_verify_pending     = 0u;
static uint32_t s_verify_deadline    = 0u;

/* 最近一次恢复的分步结果，供 WDRST S 读 */
static int8_t  s_last_rst      = 0;
static int8_t  s_last_phy      = 0;
static int8_t  s_last_link     = 0;
static int8_t  s_last_portinit = 0;
static uint8_t s_last_netinit  = 0u;
static int8_t  s_last_s0 = -1;
static int8_t  s_last_s1 = -1;
static int8_t  s_last_s2 = -1;
static int8_t  s_last_s5 = -1;   /* 2026-11-30 加：UDP 5002 发现 socket */
static int8_t  s_last_s7 = -1;
static uint8_t s_last_ok   = 0u;
static uint8_t s_last_step = 0u;

/* ★ PHY 单独复位（PHYCFGR.bit7）
 *
 * 做什么：读 PHYCFGR，把 bit7 清 0（PHY 复位），保持 20 ms，再置 1 释放，
 *   释放后等 100 ms。
 *
 * 为什么：芯片整片 RST 事后救不回来，怀疑是 PHY 后端卡在整片复位清不掉的
 *   状态里。W5500 的 PHYCFGR(0x002E) bit7 是独立的 PHY 复位位：WIZnet
 *   ioLibrary 的 w5500.h 里 PHYCFGR_RST 定义为 ~(1<<7)，注释写明
 *   "For PHY reset, must operate AND mask"；wizchip_conf.c 的 wizphy_reset()
 *   就是先清 bit7 再置回。厂商 SDK 里没有延时，这里补 20 ms 脉冲。
 *
 * 影响什么：只动 PHYCFGR 一个寄存器；PHY 复位后自协商要 1~2 s。
 *
 * 怎么验证：复位后 W5500_LinkUp() 最终应回到 1；WDRST S 里 phy=1。
 */
static uint8_t W5500_PhyReset(void)
{
    uint8_t tmp;

    tmp = (uint8_t)(getPHYCFGR() & (uint8_t)PHYCFGR_RST);   /* bit7=0：PHY 复位 */
    setPHYCFGR(tmp);
    HAL_Delay(20u);

    tmp = (uint8_t)(getPHYCFGR() | (uint8_t)(~PHYCFGR_RST)); /* bit7=1：释放 */
    setPHYCFGR(tmp);
    HAL_Delay(100u);

    return 1u;
}

/* ★ 有界等 PHY 链路，最多 ms 毫秒；返回 1 = 已 UP */
static uint8_t W5500_WaitLinkMs(uint16_t ms)
{
    uint16_t i;

    for (i = 0u; i < (uint16_t)(ms / 10u); i++)
    {
        if (W5500_LinkUp() != 0u)
        {
            return 1u;
        }
        HAL_Delay(10u);
    }

    return W5500_LinkUp();
}

void W5500_ReportSockFail(void)
{
    if (g_w5500_sock_fail_streak == 0u)
    {
        s_sock_fail_first_ms = HAL_GetTick();
    }
    g_w5500_sock_fail_streak++;
}

void W5500_ReportSockOk(void)
{
    g_w5500_sock_fail_streak = 0u;
    s_sock_fail_first_ms = 0u;
}

/* ★ 格式化最近一次恢复结果
 * 做什么：给 WDRST S 回一行；没跑过就回 none。
 * 为什么存成字符串：WDRST 本身会复位掉回包 socket，结果只能留给下一条连接读。
 * 影响什么：只读静态变量，不改任何状态。
 * 怎么验证：WDRST 后重连发 WDRST S，step 应指向失败的那一步。
 */
uint16_t W5500_FormatLastRecover(char *out, uint16_t cap)
{
    int m;

    if ((out == NULL) || (cap < 2u))
    {
        return 0u;
    }

    if (s_last_step == 0u)
    {
        m = snprintf(out, (size_t)cap, "WDRST last none\r\n");
    }
    else
    {
        m = snprintf(out, (size_t)cap,
                     "WDRST last step=%u rst=%d phy=%d link=%d portinit=%d netinit=%u "
                     "s0=%d s1=%d s2=%d s5=%d s7=%d ok=%u rc=%lu rf=%lu cnd=%lu\r\n",
                     (unsigned)s_last_step, (int)s_last_rst, (int)s_last_phy,
                     (int)s_last_link, (int)s_last_portinit, (unsigned)s_last_netinit,
                     (int)s_last_s0, (int)s_last_s1, (int)s_last_s2,
                     (int)s_last_s5, (int)s_last_s7,
                     (unsigned)s_last_ok,
                     (unsigned long)g_w5500_recover_cnt,
                     (unsigned long)g_w5500_recover_fail,
                     (unsigned long)g_w5500_health.cond_last);
    }

    return (m > 0) ? (uint16_t)m : 0u;
}

/* ★ 完整恢复：长复位 -> PortInit -> PHY 复位 -> NetInit -> 五个服务重开
 * 做什么：按固定顺序重初始化，每一步都留结果，失败时 step 指出停在哪。
 * 为什么先长复位再做 PHY 复位：整片复位能清掉的先清，清不掉的交给 PHY 独立复位。
 * 影响什么：阻塞约 1~2 s；所有连接断开；不碰 SD 和 Modbus 业务数据。
 * 怎么验证：WDRST S 的 portinit/netinit/s0/s1/s2/s5/s7 全 0 才算 ok=1。
 */
int8_t W5500_Recover(void)
{
    uint8_t ok = 1u;

    g_w5500_recover_last_ms = HAL_GetTick();
    s_last_step = 1u;

    /* 第 1 步：长复位脉冲 200 ms（PortInit 里只有 50 ms，两次失效证明不够） */
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST_PIN, GPIO_PIN_RESET);
    HAL_Delay(200u);
    HAL_GPIO_WritePin(W5500_RST_PORT, W5500_RST_PIN, GPIO_PIN_SET);
    HAL_Delay(200u);
    s_last_rst = 1;

    /* 第 2 步：重走端口级初始化（内部还有一次 50+200 ms 复位 + ChipInit） */
    s_last_portinit = W5500_PortInit();
    if (s_last_portinit != 0)
    {
        ok = 0u;
    }
    else
    {
        s_last_step = 2u;

        /* 第 3 步：PHY 独立复位（PHYCFGR.bit7） */
        s_last_phy = (int8_t)W5500_PhyReset();
        s_last_step = 3u;

        /* 第 4 步：重写 MAC/IP/掩码/网关，然后有界等链路。
         * netinit 只表示"写参数时 link 是否已经 UP"；PHY 自协商要 1~2 s，
         * 这里返回 0 不等于恢复失败，真正的验收在 15 s 窗口里做。 */
        s_last_netinit = W5500_NetInit();
        s_last_link    = (int8_t)W5500_WaitLinkMs(1000u);
        s_last_step = 4u;

        /* 第 5 步：五个服务重开 socket（只重开，不重跑业务初始化） */
        s_last_s0 = Net_TcpReopen();
        s_last_s1 = Modbus_TcpReopen();
        s_last_s2 = Web_SrvReopen();
        s_last_s5 = Net_DiscoveryReopen();
        s_last_s7 = Net_UpReopen();
        s_last_step = 5u;

        if ((s_last_s0 != 0) || (s_last_s1 != 0) ||
            (s_last_s2 <= 0) || (s_last_s5 != 0) || (s_last_s7 != 0))
        {
            ok = 0u;
        }
    }

    s_last_ok = ok;
    if (ok != 0u)
    {
        g_w5500_recover_cnt++;
    }
    else
    {
        g_w5500_recover_fail++;
    }

    /* 15 s 后验收：link 起来才算成功，否则记一次连续失败（3 次后 5 分钟退避） */
    s_verify_pending  = 1u;
    s_verify_deadline = HAL_GetTick() + 15000u;

    Net_TraceMark(5u);

    printf("[W5500] recover step=%u ok=%u rst=%d phy=%d link=%d portinit=%d netinit=%u "
           "s0=%d s1=%d s2=%d s5=%d s7=%d\r\n",
           (unsigned)s_last_step, (unsigned)ok, (int)s_last_rst, (int)s_last_phy,
           (int)s_last_link, (int)s_last_portinit, (unsigned)s_last_netinit,
           (int)s_last_s0, (int)s_last_s1, (int)s_last_s2, (int)s_last_s5,
           (int)s_last_s7);

    return (ok != 0u) ? 0 : -1;
}

/* ★ 健康检测：组合判据 + 速率限制
 *
 * 做什么：每 100 ms 读一次 VERSIONR / PHYCFGR，并看各服务的 socket 失败连击；
 *   条件 A（SPI 通但链路断 >=10 s）或条件 B（socket/listen 连续失败）成立时
 *   触发一次恢复。
 *
 * 为什么加"开机后 link 曾经 UP 过"这个门：没插网线时 link 本来就断，
 *   没有这个门会每 30 s 复位一次芯片，虽然任务说无害，但没有意义。
 *
 * 影响什么：每 100 ms 两次 SPI 读；触发时主循环阻塞一次恢复。
 *
 * 怎么验证：TCPD 的 lnk/sfc/cnd/rc 可看到状态与触发记录；
 *   用 SWD 读 g_w5500_health 可在网络全死时看到最后一拍。
 */
void W5500_HealthPoll(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t  ver;
    uint8_t  link;
    uint8_t  cond = 0u;

    if ((now - s_health_tick) < 100u)
    {
        return;
    }
    s_health_tick = now;

    ver  = getVERSIONR();
    link = W5500_LinkUp();

    g_w5500_health.tick              = now;
    g_w5500_health.ver               = ver;
    g_w5500_health.link              = link;
    g_w5500_health.ver_ok            = (uint8_t)((ver == W5500_VERSION_VAL) ? 1u : 0u);
    g_w5500_health.recover_cnt       = g_w5500_recover_cnt;
    g_w5500_health.recover_fail      = g_w5500_recover_fail;
    g_w5500_health.recover_last_ms   = g_w5500_recover_last_ms;
    g_w5500_health.sock_fail_streak  = g_w5500_sock_fail_streak;

    /* 15 s 验收窗口：link 起来就清连续失败计数 */
    if (s_verify_pending != 0u)
    {
        if (link != 0u)
        {
            s_verify_pending = 0u;
            g_w5500_recover_streak = 0u;
        }
        else if ((int32_t)(now - s_verify_deadline) >= 0)
        {
            s_verify_pending = 0u;
            g_w5500_recover_streak++;
        }
    }

    /* 条件 A：SPI 通但 PHY 说链路断，持续 >=10 s */
    if ((ver == W5500_VERSION_VAL) && (link != 0u))
    {
        s_link_ever_up = 1u;
        s_link_down_ms = 0u;
    }
    else if ((ver == W5500_VERSION_VAL) && (s_link_ever_up != 0u))
    {
        if (s_link_down_ms == 0u)
        {
            s_link_down_ms = now;
        }
        else if ((now - s_link_down_ms) >= 10000u)
        {
            cond = 1u;
        }
    }
    g_w5500_health.link_down_ms = s_link_down_ms;

    /* 条件 B：各服务 socket()/listen() 连续失败 >=5 次，或持续 >=10 s */
    if (g_w5500_sock_fail_streak >= 5u)
    {
        cond = 2u;
    }
    else if ((g_w5500_sock_fail_streak > 0u) &&
             ((now - s_sock_fail_first_ms) >= 10000u))
    {
        cond = 2u;
    }

    if ((cond == 0u) || (s_verify_pending != 0u))
    {
        return;
    }

    /* 速率限制：正常 30 s 一次；连续 3 次恢复后 15 s 仍没 link 起来则 5 分钟一次 */
    {
        uint32_t interval = (g_w5500_recover_streak >= 3u) ? 300000u : 30000u;

        if ((g_w5500_recover_last_ms != 0u) &&
            ((now - g_w5500_recover_last_ms) < interval))
        {
            return;
        }
    }

    g_w5500_health.cond_last = cond;
    s_link_down_ms = 0u;
    (void)W5500_Recover();
}

uint8_t W5500_PortLastStep(void)
{
    return s_init_step;
}

uint8_t W5500_PortReadVersion(void)
{
    return getVERSIONR();
}

/* ★ 2026-11-22 复查用：一张寄存器快照表，用已知值判断 SPI 通路
 *    目的：不看 OPEN 成不成功，只看已知值读得对不对，把故障分层
 *    期望：VERSIONR=0x04 RTR=0x07D0 RCR=0x08 8 个 socket 的 TXBUF/RXBUF 都是 2
 *    验证：串口逐项对照，哪项不对就查那一层（SPI 时序 / 复位 / 缓冲配置）
 */
void W5500_DumpRegs(void)
{
    uint8_t i;

    printf("[REG] VERSIONR=0x%02X (want 0x04)\r\n", (unsigned)getVERSIONR());
    printf("[REG] RTR=0x%04X (want 0x07D0)  RCR=0x%02X (want 0x08)\r\n",
           (unsigned)getRTR(), (unsigned)getRCR());

    for (i = 0u; i < 8u; i++)
    {
        printf("[REG] SN%u MR=0x%02X TXBUF=%u RXBUF=%u\r\n",
               (unsigned)i,
               (unsigned)getSn_MR(i),
               (unsigned)getSn_TXBUF_SIZE(i),
               (unsigned)getSn_RXBUF_SIZE(i));
    }

    /* ★ RTR 连读 10 次：看同一地址是否稳定（2026-11-22 出现过偶发跳变） */
    printf("[REG] RTR x10: ");
    for (i = 0u; i < 10u; i++) { printf("0x%04X ", (unsigned)getRTR()); }
    printf("\r\n");

    printf("[REG] RCR x10: ");
    for (i = 0u; i < 10u; i++) { printf("0x%02X ", (unsigned)getRCR()); }
    printf("\r\n");

    printf("[REG] VERSIONR x10: ");
    for (i = 0u; i < 10u; i++) { printf("0x%02X ", (unsigned)getVERSIONR()); }
    printf("\r\n");
}

/* ★ FDM1 单字节收发：帧格式照第三方厂家例程，CS 由调用者拉低
 * ★ 为什么
 *    2026-11-22 逻辑分析仪抓到的帧是 地址两字节 + 控制字节 + 数据字节，
 *    按字节收发才能和波形逐字节对；拼帧交给 W5500_FdmWrite/W5500_FdmRead
 * ★ 影响什么
 *    绕开 ioLibrary 直接访问寄存器，只用于核对硬件帧，不进正常收发流程
 * ★ 怎么验证
 *    W5500_FdmRead(0x0039, 0) 应得 0x04，否则查帧格式或接线
 */
static uint8_t W5500_BbByte(uint8_t tx)
{
    uint8_t txb = tx, rxb = 0u;
    (void)HAL_SPI_TransmitReceive(&s_hspi2, &txb, &rxb, 1u, 10u);
    return rxb;
}

static void W5500_FdmWrite(uint16_t addr, uint8_t block, uint8_t data)
{
    uint8_t ctrl = 0x01u | 0x04u | (uint8_t)(block << 3);

    HAL_GPIO_WritePin(W5500_PORT, W5500_CS_PIN, GPIO_PIN_RESET);
    (void)W5500_BbByte((uint8_t)(addr >> 8));
    (void)W5500_BbByte((uint8_t)(addr & 0xFFu));
    (void)W5500_BbByte(ctrl);
    (void)W5500_BbByte(data);
    HAL_GPIO_WritePin(W5500_PORT, W5500_CS_PIN, GPIO_PIN_SET);
}

static uint8_t W5500_FdmRead(uint16_t addr, uint8_t block)
{
    uint8_t ctrl = 0x01u | 0x00u | (uint8_t)(block << 3);
    uint8_t val;

    HAL_GPIO_WritePin(W5500_PORT, W5500_CS_PIN, GPIO_PIN_RESET);
    (void)W5500_BbByte((uint8_t)(addr >> 8));
    (void)W5500_BbByte((uint8_t)(addr & 0xFFu));
    (void)W5500_BbByte(ctrl);
    val = W5500_BbByte(0xFFu);
    HAL_GPIO_WritePin(W5500_PORT, W5500_CS_PIN, GPIO_PIN_SET);
    return val;
}

static void W5500_FdmWrite2(uint16_t addr, uint8_t block, uint16_t data)
{
    uint8_t ctrl = 0x02u | 0x04u | (uint8_t)(block << 3);

    HAL_GPIO_WritePin(W5500_PORT, W5500_CS_PIN, GPIO_PIN_RESET);
    (void)W5500_BbByte((uint8_t)(addr >> 8));
    (void)W5500_BbByte((uint8_t)(addr & 0xFFu));
    (void)W5500_BbByte(ctrl);
    (void)W5500_BbByte((uint8_t)(data >> 8));
    (void)W5500_BbByte((uint8_t)(data & 0xFFu));
    HAL_GPIO_WritePin(W5500_PORT, W5500_CS_PIN, GPIO_PIN_SET);
}

/* ★ OPEN 连发抓包：每 10ms 往 socket0 写一次 OPEN，进入后不返回
 * ★ 为什么
 *    2026-11-22 怀疑 OPEN 被芯片丢弃，需要稳定重复的波形给逻辑分析仪抓；
 *    之前只能抓到零散的读 Sn_SR、写 Sn_CR 帧，不好对齐
 * ★ 影响什么
 *    纯调试用，正常固件不要调用（main.c 里这一行已注释掉）
 * ★ 怎么验证
 *    抓 CS 低电平期间的 4 个字节：地址高、地址低、控制、数据，每 10ms 一帧
 */
void W5500_OpenBurstTest(void)
{
    uint8_t i;

    printf("[OB] ready in 3s...\r\n");
    HAL_Delay(3000u);

    printf("[OB] begin: continuous, 1 OPEN per 10ms, capture 50ms now\r\n");

    i = 0u;
    for (;;)
    {
        W5500_FdmWrite(0x0001u, 1u, 0x01u);

        i++;
        if ((i % 100u) == 0u)
        {
            printf("[OB] sent %u opens, last SR=0x%02X\r\n",
                   (unsigned)i, (unsigned)W5500_FdmRead(0x0003u, 1u));
        }

        HAL_Delay(10u);
    }
}

void W5500_VendorExactTest(void)
{
    uint8_t sr, i;

    printf("[VEX] start\r\n");

    W5500_FdmWrite(0x0000u, 0u, 0x80u);
    HAL_Delay(10);

    for (i = 0u; i < 8u; i++)
    {
        W5500_FdmWrite(0x001Eu, (uint8_t)(1u + 4u*i), 0x02u);
        W5500_FdmWrite(0x001Fu, (uint8_t)(1u + 4u*i), 0x02u);
    }

    W5500_FdmWrite2(0x001Cu, 1u, 1460u);
    W5500_FdmWrite2(0x0004u, 1u, 5000u);

    W5500_FdmWrite(0x0000u, 1u, 0x01u);
    HAL_Delay(1);
    W5500_FdmWrite(0x0001u, 1u, 0x01u);
    HAL_Delay(5);

    sr = W5500_FdmRead(0x0003u, 1u);
    printf("[VEX] after OPEN: SR=0x%02X MR=0x%02X CR=0x%02X IR=0x%02X\r\n",
           (unsigned)sr,
           (unsigned)W5500_FdmRead(0x0000u, 1u),
           (unsigned)W5500_FdmRead(0x0001u, 1u),
           (unsigned)W5500_FdmRead(0x0002u, 1u));

    if (sr == 0x13u)
    {
        printf("[VEX] OPEN OK !\r\n");
        W5500_FdmWrite(0x0001u, 1u, 0x02u);
        HAL_Delay(5);
        printf("[VEX] after LISTEN: SR=0x%02X (want 0x14)\r\n",
               (unsigned)W5500_FdmRead(0x0003u, 1u));
    }
    else
    {
        uint8_t sr_udp;

        printf("[VEX] TCP OPEN FAILED, trying UDP...\r\n");

        /* ★ UDP 模式：Sn_MR = 0x02 */
        W5500_FdmWrite(0x0001u, 1u, 0x10u);
        HAL_Delay(5);
        W5500_FdmWrite(0x0000u, 1u, 0x02u);
        HAL_Delay(1);
        W5500_FdmWrite(0x0004u, 1u, 0x13u);
        W5500_FdmWrite(0x0005u, 1u, 0x88u);
        W5500_FdmWrite(0x0001u, 1u, 0x01u);
        HAL_Delay(5);

        sr_udp = W5500_FdmRead(0x0003u, 1u);
        printf("[VEX] UDP: SR=0x%02X MR=0x%02X (UDP 成功的话应为 SR=0x13 MR=0x02)\r\n",
               (unsigned)sr_udp, (unsigned)W5500_FdmRead(0x0000u, 1u));

        if (sr_udp == 0x13u)
        {
            printf("[VEX] UDP OPEN OK -> TCP 这边完全打不开了，UDP 这条路还能通\r\n");
        }
        else
        {
            printf("[VEX] UDP ALSO FAILED -> socket 这条路也打不开，整条链路已经彻底失败了\r\n");
        }
    }
}

void W5500_FdmSocketTest(void)
{
    uint8_t sr;

    printf("[FDM] VERSIONR = 0x%02X\r\n", (unsigned)W5500_FdmRead(0x0039u, 0u));

    W5500_FdmWrite(0x0001u, 1u, 0x10u);
    HAL_Delay(5);
    W5500_FdmWrite(0x0000u, 1u, 0x01u);
    W5500_FdmWrite(0x0004u, 1u, 0x13u);
    W5500_FdmWrite(0x0005u, 1u, 0x88u);
    W5500_FdmWrite(0x0001u, 1u, 0x01u);
    HAL_Delay(5);

    sr = W5500_FdmRead(0x0003u, 1u);
    printf("[FDM] after OPEN: SR=0x%02X MR=0x%02X CR=0x%02X\r\n",
           (unsigned)sr,
           (unsigned)W5500_FdmRead(0x0000u, 1u),
           (unsigned)W5500_FdmRead(0x0001u, 1u));

    if (sr == 0x13u) { printf("[FDM] OPEN OK\r\n"); }
    else
    {
        uint8_t k, s3;

        printf("[FDM] OPEN FAILED, trying more options\r\n");

        setSn_TXBUF_SIZE(0, 16u);
        setSn_RXBUF_SIZE(0, 16u);
        HAL_Delay(2);
        printf("[FDM] buf16: TX=%u RX=%u\r\n",
               (unsigned)getSn_TXBUF_SIZE(0), (unsigned)getSn_RXBUF_SIZE(0));

        W5500_FdmWrite(0x0001u, 1u, 0x10u);
        HAL_Delay(5);
        W5500_FdmWrite(0x0000u, 1u, 0x01u);
        W5500_FdmWrite(0x0001u, 1u, 0x01u);

        for (k = 0u; k < 50u; k++)
        {
            HAL_Delay(10);
            sr = W5500_FdmRead(0x0003u, 1u);
            if (sr != 0x00u) { break; }
        }
        printf("[FDM] poll SR=0x%02X after %u ms\r\n", (unsigned)sr, (unsigned)((k+1u)*10u));

        s3 = W5500_FdmRead(0x0003u, (uint8_t)(1u + 4u*3u));
        printf("[FDM] socket3 SR before=0x%02X\r\n", (unsigned)s3);
        W5500_FdmWrite(0x0000u, (uint8_t)(1u + 4u*3u), 0x01u);
        W5500_FdmWrite(0x0001u, (uint8_t)(1u + 4u*3u), 0x01u);
        HAL_Delay(10);
        s3 = W5500_FdmRead(0x0003u, (uint8_t)(1u + 4u*3u));
        printf("[FDM] socket3 SR after=0x%02X\r\n", (unsigned)s3);
    }
}

/* ★ 手动开 socket 0：直接写 Sn_MR / Sn_PORT / Sn_CR，绕开 ioLibrary 的 socket()
 *    打印 OPEN 前后的 SR、MR、CR 和缓冲区大小，判断卡在哪一步
 */
void W5500_ManualSocketTest(void)
{
    uint8_t sr1, sr2;

    WIZCHIP_WRITE(Sn_CR(0), Sn_CR_CLOSE);
    HAL_Delay(5);
    sr1 = getSn_SR(0);

    WIZCHIP_WRITE(Sn_MR(0), 0x01u);
    WIZCHIP_WRITE(Sn_PORT(0), 0x13u);
    WIZCHIP_WRITE(Sn_PORT(0) + 1u, 0x88u);

    WIZCHIP_WRITE(Sn_CR(0), Sn_CR_OPEN);
    HAL_Delay(10);

    sr2 = getSn_SR(0);

    printf("[MANUAL] before SR=0x%02X  after-open SR=0x%02X  MR=0x%02X CR=0x%02X\r\n",
           (unsigned)sr1, (unsigned)sr2,
           (unsigned)getSn_MR(0), (unsigned)getSn_CR(0));

    /* ★ 打印 4 个缓冲区大小
     *    W5500 在 TXBUF/RXBUF 为 0 时 OPEN 会静默失败：CR 读回已清零，SR 仍是 0x00
     */
    printf("[MANUAL] TXBUF0=%u RXBUF0=%u  TXBUF1=%u RXBUF1=%u\r\n",
           (unsigned)getSn_TXBUF_SIZE(0), (unsigned)getSn_RXBUF_SIZE(0),
           (unsigned)getSn_TXBUF_SIZE(1), (unsigned)getSn_RXBUF_SIZE(1));

    if (sr2 == 0x13u)
    {
        printf("[MANUAL] OPEN ok\r\n");
        WIZCHIP_WRITE(Sn_CR(0), Sn_CR_CLOSE);
    }
    else
    {
        printf("[MANUAL] OPEN FAILED\r\n");

        /* ★ 再试一次：先把 socket0 缓冲设回 2KB，再发一次 OPEN */
        setSn_TXBUF_SIZE(0, 2u);
        setSn_RXBUF_SIZE(0, 2u);
        HAL_Delay(2);
        printf("[MANUAL] after set buf: TXBUF0=%u RXBUF0=%u\r\n",
               (unsigned)getSn_TXBUF_SIZE(0), (unsigned)getSn_RXBUF_SIZE(0));

        WIZCHIP_WRITE(Sn_CR(0), Sn_CR_CLOSE);
        HAL_Delay(5);
        WIZCHIP_WRITE(Sn_MR(0), 0x01u);
        WIZCHIP_WRITE(Sn_PORT(0), 0x13u);
        WIZCHIP_WRITE(Sn_PORT(0) + 1u, 0x88u);
        WIZCHIP_WRITE(Sn_CR(0), Sn_CR_OPEN);
        HAL_Delay(10);
        printf("[MANUAL] retry SR=0x%02X\r\n", (unsigned)getSn_SR(0));
    }
}

/* SCLK/MOSI 电平测试：PB13/PB15 改推挽输出，高/低各 8s（SPI2 接法专用） */
void W5500_SclkMosiTest(void)
{
    GPIO_InitTypeDef g = {0};
    uint32_t t0;

    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    g.Pin = GPIO_PIN_13;
    HAL_GPIO_Init(GPIOB, &g);

    printf("[SCLK] PB13 = HIGH 3.3V, 8s. Measure module SCLK pin.\r\n");
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 8000u) { }

    printf("[SCLK] PB13 = LOW 0V, 8s. Measure again.\r\n");
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 8000u) { }

    g.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &g);

    printf("[MOSI] PB15 = HIGH 3.3V, 8s. Measure module MOSI pin.\r\n");
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 8000u) { }

    printf("[MOSI] PB15 = LOW 0V, 8s. Measure again.\r\n");
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 8000u) { }

    g.Pin       = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &g);

    printf("[SCLK/MOSI] done\r\n");
}

/* ★ 软件位翻转读 VERSIONR：PB12/13/14/15 手动打时序，绕开硬件 SPI，区分外设配置还是接线问题 */
void W5500_BitBangTest(void)
{
    GPIO_InitTypeDef g = {0};
    uint8_t i, bit, val, rx = 0u;
    volatile uint32_t dd;
    const uint8_t tx[3] = {0x00u, 0x39u, 0x04u};   /* 0x04 = 读 Block 0（VERSIONR）；早先误写成 0x0C，会跑到 socket0 的块 */

    g.Pin   = GPIO_PIN_13 | GPIO_PIN_15 | GPIO_PIN_12;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    g.Pin  = GPIO_PIN_14;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &g);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    for (dd = 0u; dd < 50u; dd++) { }

    for (i = 0u; i < 3u; i++)
    {
        val = tx[i];
        for (bit = 0u; bit < 8u; bit++)
        {
            if ((val & 0x80u) != 0u) { HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET); }
            else                     { HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET); }
            for (dd = 0u; dd < 20u; dd++) { }

            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
            for (dd = 0u; dd < 20u; dd++) { }
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
            for (dd = 0u; dd < 20u; dd++) { }

            val <<= 1;
        }
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
    for (bit = 0u; bit < 8u; bit++)
    {
        for (dd = 0u; dd < 20u; dd++) { }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
        for (dd = 0u; dd < 20u; dd++) { }

        rx <<= 1;
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_SET) { rx |= 1u; }

        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        for (dd = 0u; dd < 20u; dd++) { }
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

    printf("[BITBANG] VERSIONR = 0x%02X (want 0x04)\r\n", (unsigned)rx);

    g.Pin       = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &g);
}

/* CS 驱动测试：PB12 推挽输出，高/低各 10s，量模块 SCS 引脚 */
void W5500_CsDriveTest(void)
{
    GPIO_InitTypeDef g = {0};
    uint32_t t0;

    g.Pin   = GPIO_PIN_12;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    printf("[CS] PB12 = HIGH 3.3V, 10s. Measure module SCS pin.\r\n");
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 10000u) { }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    printf("[CS] PB12 = LOW 0V, 10s. Measure again.\r\n");
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 10000u) { }

    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

    printf("[CS] done\r\n");
}

void W5500_PinDriveTest(void)
{
    GPIO_InitTypeDef g = {0};
    uint32_t t0;

    g.Pin   = GPIO_PIN_14;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
    printf("[DRIVE] PB14 = HIGH 3.3V, 10s. Measure module MISO pin now.\r\n");
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 10000u) { }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
    printf("[DRIVE] PB14 = LOW 0V, 10s. Measure again.\r\n");
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 10000u) { }

    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &g);

    printf("[DRIVE] done, PB14 back to SPI mode\r\n");
}

void W5500_PinDiag(void)
{
    GPIO_InitTypeDef g = {0};
    uint32_t moder, pupdr, afr1;

    moder = GPIOB->MODER;
    pupdr = GPIOB->PUPDR;
    afr1  = GPIOB->AFR[1];
    printf("[PIN] SPI mode: MODER14=%lu PUPDR14=%lu AF14=%lu\r\n",
           (unsigned)((moder >> 28) & 3u),
           (unsigned)((pupdr >> 28) & 3u),
           (unsigned)((afr1 >> 24) & 0xFu));

    g.Pin   = GPIO_PIN_14;
    g.Mode  = GPIO_MODE_INPUT;
    g.Speed = GPIO_SPEED_FREQ_HIGH;

    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_Delay(1);
    printf("[PIN] pull-up   = %u\r\n", (unsigned)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14));

    g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_Delay(1);
    printf("[PIN] pull-down = %u\r\n", (unsigned)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14));

    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_Delay(1);
    printf("[PIN] no-pull   = %u\r\n", (unsigned)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14));

    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &g);
}

void W5500_RwTest(void)
{
    uint16_t wr = 0x1234u;
    uint16_t rd;

    setRTR(wr);
    rd = getRTR();

    if (rd == wr)
    {
        printf("[RW] write 0x%04X -> read 0x%04X  PASS\r\n",
               (unsigned)wr, (unsigned)rd);
    }
    else
    {
        printf("[RW] write 0x%04X -> read 0x%04X  FAIL\r\n",
               (unsigned)wr, (unsigned)rd);
    }

    setRTR(0x07D0u);
}

uint8_t W5500_PortTest(void)
{
    uint8_t ver;

    ver = W5500_PortReadVersion();

    printf("[W5500] VERSIONR = 0x%02X (want 0x%02X) step=%u\r\n",
                  (unsigned)ver, (unsigned)W5500_VERSION_VAL,
                  (unsigned)s_init_step);

    if (ver == W5500_VERSION_VAL)
    {
        printf("[W5500] SPI path OK\r\n");
        return 1u;
    }

    printf("[W5500] FAIL - check wiring: SCLK/MISO/MOSI/CS/RST and 3.3V\r\n");
    return 0u;
}

/*==============================================================================
 *  Register-level forensics (2026-11-22)
 *
 *  Purpose: split "Sn_CR=OPEN has no effect" into observable layers.
 *  Instead of guessing a cause and patching, dump every relevant register
 *  before/after each step and let the data say which layer is broken.
 *
 *  Block select (BSB): 0=common regs, 1=socket0 regs,
 *                      2=socket0 TX SRAM, 3=socket0 RX SRAM.
 *  All traffic uses the vendor-style FDM1 byte frames that the logic
 *  analyser already verified (addr_h, addr_l, ctrl, data).
 *
 *  Halts at the end so the main loop does not flood the serial log.
 *  To resume: replace W5500_ForensicsTest() in main.c with Net_TcpInit().
 *============================================================================*/

static uint16_t Fx_R16(uint16_t addr, uint8_t blk)
{
    uint16_t hi = (uint16_t)W5500_FdmRead(addr, blk);
    uint16_t lo = (uint16_t)W5500_FdmRead((uint16_t)(addr + 1u), blk);
    return (uint16_t)((hi << 8) | lo);
}

static void Fx_W16(uint16_t addr, uint8_t blk, uint16_t v)
{
    W5500_FdmWrite(addr, blk, (uint8_t)(v >> 8));
    W5500_FdmWrite((uint16_t)(addr + 1u), blk, (uint8_t)(v & 0xFFu));
}

static void Fx_Common(const char *tag)
{
    printf("[FX] COMMON %s: MR=%02X IR=%02X IMR=%02X SIR=%02X SIMR=%02X PHY=%02X VER=%02X RTR=%04X RCR=%02X\r\n",
           tag,
           (unsigned)W5500_FdmRead(0x0000u, 0u),
           (unsigned)W5500_FdmRead(0x0015u, 0u),
           (unsigned)W5500_FdmRead(0x0016u, 0u),
           (unsigned)W5500_FdmRead(0x0017u, 0u),
           (unsigned)W5500_FdmRead(0x0018u, 0u),
           (unsigned)W5500_FdmRead(0x002Eu, 0u),
           (unsigned)W5500_FdmRead(0x0039u, 0u),
           (unsigned)Fx_R16(0x0019u, 0u),
           (unsigned)W5500_FdmRead(0x001Bu, 0u));
}

static void Fx_Socket(const char *tag)
{
    printf("[FX] S0 %s: MR=%02X CR=%02X IR=%02X SR=%02X PORT=%04X MSSR=%04X TOS=%02X TTL=%02X\r\n",
           tag,
           (unsigned)W5500_FdmRead(0x0000u, 1u),
           (unsigned)W5500_FdmRead(0x0001u, 1u),
           (unsigned)W5500_FdmRead(0x0002u, 1u),
           (unsigned)W5500_FdmRead(0x0003u, 1u),
           (unsigned)Fx_R16(0x0004u, 1u),
           (unsigned)Fx_R16(0x0012u, 1u),
           (unsigned)W5500_FdmRead(0x0015u, 1u),
           (unsigned)W5500_FdmRead(0x0016u, 1u));
    printf("[FX] S0BUF %s: TXBUF=%02X RXBUF=%02X TX_FSR=%04X TX_RD=%04X TX_WR=%04X RX_RSR=%04X RX_RD=%04X RX_WR=%04X IMR=%02X\r\n",
           tag,
           (unsigned)W5500_FdmRead(0x001Fu, 1u),
           (unsigned)W5500_FdmRead(0x001Eu, 1u),
           (unsigned)Fx_R16(0x0020u, 1u),
           (unsigned)Fx_R16(0x0022u, 1u),
           (unsigned)Fx_R16(0x0024u, 1u),
           (unsigned)Fx_R16(0x0026u, 1u),
           (unsigned)Fx_R16(0x0028u, 1u),
           (unsigned)Fx_R16(0x002Au, 1u),
           (unsigned)W5500_FdmRead(0x002Cu, 1u));
}

static void Fx_Sram(void)
{
    static const uint16_t a[3] = {0x0000u, 0x0001u, 0x07FFu};
    static const uint8_t  v[3] = {0xA5u, 0x5Au, 0x3Cu};
    uint8_t i, r;

    for (i = 0u; i < 3u; i++)
    {
        W5500_FdmWrite(a[i], 2u, v[i]);
        r = W5500_FdmRead(a[i], 2u);
        printf("[FX] SRAM TX[%04X] w=%02X r=%02X %s\r\n",
               (unsigned)a[i], (unsigned)v[i], (unsigned)r,
               (r == v[i]) ? "OK" : "**FAIL**");
    }
    for (i = 0u; i < 3u; i++)
    {
        W5500_FdmWrite(a[i], 3u, v[i]);
        r = W5500_FdmRead(a[i], 3u);
        printf("[FX] SRAM RX[%04X] w=%02X r=%02X %s\r\n",
               (unsigned)a[i], (unsigned)v[i], (unsigned)r,
               (r == v[i]) ? "OK" : "**FAIL**");
    }
}

/*============================================================================
 * ROUND-2 DECISION MATRIX helpers (2026-11-22)
 *
 * Why these exist: the first forensics pass only ever issued OPEN on
 * socket 0, in TCP mode, at ONE SPI clock.  Two variables were never swept:
 *   (a) which socket / which protocol mode, and
 *   (b) SCLK frequency.  This board runs SPI2 at PCLK1/64 = 0.656 MHz while
 *       the NiRen vendor F103 example runs SPI1 at 72/2 = 36 MHz (55x).
 * If ANY socket other than 0 opens, no hardware replacement is needed.
 * If a faster SCLK makes OPEN work, the "dead chip" conclusion is wrong.
 *============================================================================*/
static void Fx_TryOpen(uint8_t sn, uint8_t mr, const char *tag)
{
    uint8_t blk = (uint8_t)(1u + 4u * sn);
    uint8_t sr;

    W5500_FdmWrite(0x0001u, blk, 0x10u);   /* CLOSE first */
    HAL_Delay(2u);
    W5500_FdmWrite(0x0000u, blk, mr);      /* Sn_MR */
    W5500_FdmWrite(0x0004u, blk, 0x13u);  /* Sn_PORT = 5000 */
    W5500_FdmWrite(0x0005u, blk, 0x88u);
    W5500_FdmWrite(0x0001u, blk, 0x01u);  /* OPEN */
    HAL_Delay(10u);

    sr = W5500_FdmRead(0x0003u, blk);
    printf("[DEC] %s S%u MR=%02X -> SR=%02X CR=%02X IR=%02X MRrd=%02X\r\n",
           tag, (unsigned)sn, (unsigned)mr, (unsigned)sr,
           (unsigned)W5500_FdmRead(0x0001u, blk),
           (unsigned)W5500_FdmRead(0x0002u, blk),
           (unsigned)W5500_FdmRead(0x0000u, blk));
}

static void Fx_SpiDiv(uint32_t br, const char *tag)
{
    /* Change only CR1.BR[2:0] in place.  Do NOT call HAL_SPI_Init() again:
     * it would re-run GPIO/Msp init and disturb the bus state. */
    __HAL_SPI_DISABLE(&s_hspi2);
    SPI2->CR1 = (SPI2->CR1 & ~0x38u) | (br & 0x38u);
    __HAL_SPI_ENABLE(&s_hspi2);
    HAL_Delay(2u);
    printf("[DEC] -- SPI %s BR=%u VER=%02X --\r\n",
           tag, (unsigned)((SPI2->CR1 >> 3) & 0x07u),
           (unsigned)W5500_FdmRead(0x0039u, 0u));
}

/* One quiet CLOSE -> configure -> OPEN cycle, returns resulting Sn_SR.
 * No printf inside, so a 32-attempt retry sweep stays readable. */
static uint8_t Fx_OpenOnce(uint8_t sn)
{
    uint8_t blk = (uint8_t)(1u + 4u * sn);

    W5500_FdmWrite(0x0001u, blk, 0x10u);
    HAL_Delay(1u);
    W5500_FdmWrite(0x0000u, blk, 0x01u);
    W5500_FdmWrite(0x0004u, blk, 0x13u);
    W5500_FdmWrite(0x0005u, blk, 0x88u);
    W5500_FdmWrite(0x0001u, blk, 0x01u);
    HAL_Delay(3u);
    return W5500_FdmRead(0x0003u, blk);
}

void W5500_ForensicsTest(void)
{
    static const uint16_t waits[5] = {1u, 5u, 50u, 200u, 500u};
    uint8_t i;

    HAL_Delay(1500u);   /* let PHY link settle before touching sockets */

    printf("\r\n[FX] ===== W5500 REGISTER FORENSICS =====\r\n");

    Fx_Common("boot");
    Fx_Socket("boot");
    Fx_Sram();

    /* STEP 1: clear stale socket interrupt flags */
    W5500_FdmWrite(0x0002u, 1u, 0xFFu);
    printf("[FX] STEP1 Sn_IR=FF -> rd=%02X\r\n",
           (unsigned)W5500_FdmRead(0x0002u, 1u));

    /* STEP 2: probe a plain 16-bit socket register write path */
    Fx_W16(0x0024u, 1u, 0x1234u);
    printf("[FX] STEP2 Sn_TX_WR=1234 -> rd=%04X (want 1234)\r\n",
           (unsigned)Fx_R16(0x0024u, 1u));

    /* STEP 3..5: rebuild every OPEN prerequisite, read back each one */
    W5500_FdmWrite(0x0000u, 1u, 0x01u);
    printf("[FX] STEP3 Sn_MR=01 -> rd=%02X\r\n",
           (unsigned)W5500_FdmRead(0x0000u, 1u));

    Fx_W16(0x0004u, 1u, 5000u);
    printf("[FX] STEP4 Sn_PORT=1388 -> rd=%04X\r\n",
           (unsigned)Fx_R16(0x0004u, 1u));

    Fx_W16(0x0012u, 1u, 1460u);   /* real Sn_MSSR is 0x0012, NOT 0x001C */
    printf("[FX] STEP5 Sn_MSSR@0012=05B4 -> rd=%04X\r\n",
           (unsigned)Fx_R16(0x0012u, 1u));

    Fx_Socket("pre-OPEN");

    /* STEP 6: OPEN, then sample SR as fast as SPI allows (no delay) */
    W5500_FdmWrite(0x0001u, 1u, 0x01u);
    printf("[FX] STEP6 OPEN sent, immediate SR x16: ");
    for (i = 0u; i < 16u; i++)
    {
        printf("%02X ", (unsigned)W5500_FdmRead(0x0003u, 1u));
    }
    printf("\r\n");
    printf("[FX] STEP6b CR=%02X IR=%02X TX_FSR=%04X RX_RSR=%04X\r\n",
           (unsigned)W5500_FdmRead(0x0001u, 1u),
           (unsigned)W5500_FdmRead(0x0002u, 1u),
           (unsigned)Fx_R16(0x0020u, 1u),
           (unsigned)Fx_R16(0x0026u, 1u));

    for (i = 0u; i < 5u; i++)
    {
        HAL_Delay(waits[i]);
        printf("[FX] t+%ums SR=%02X IR=%02X TX_FSR=%04X RX_RSR=%04X MR0=%02X\r\n",
               (unsigned)waits[i],
               (unsigned)W5500_FdmRead(0x0003u, 1u),
               (unsigned)W5500_FdmRead(0x0002u, 1u),
               (unsigned)Fx_R16(0x0020u, 1u),
               (unsigned)Fx_R16(0x0026u, 1u),
               (unsigned)W5500_FdmRead(0x0000u, 0u));
    }

    Fx_Socket("post-OPEN");
    Fx_Common("post-OPEN");

    /* STEP 7: control - does the chip consume an ILLEGAL command byte? */
    W5500_FdmWrite(0x0001u, 1u, 0xFFu);
    printf("[FX] STEP7 CR=FF -> immediate CR=%02X SR=%02X\r\n",
           (unsigned)W5500_FdmRead(0x0001u, 1u),
           (unsigned)W5500_FdmRead(0x0003u, 1u));
    HAL_Delay(5u);
    printf("[FX] STEP7b after 5ms CR=%02X SR=%02X\r\n",
           (unsigned)W5500_FdmRead(0x0001u, 1u),
           (unsigned)W5500_FdmRead(0x0003u, 1u));

    /*========================================================================
     * ROUND 2: the missing decision experiments
     *========================================================================*/
    printf("\r\n[DEC] ===== ROUND 2: SOCKET / MODE / SCLK SWEEP =====\r\n");

    /* A) Every socket's buffer allocation.  OPEN is silently ignored when
     *    Sn_TXBUF_SIZE or Sn_RXBUF_SIZE reads back as 0. */
    printf("[DEC] BUFCFG ");
    for (i = 0u; i < 8u; i++)
    {
        printf("S%u=%02X/%02X ", (unsigned)i,
               (unsigned)W5500_FdmRead(0x001Fu, (uint8_t)(1u + 4u*i)),
               (unsigned)W5500_FdmRead(0x001Eu, (uint8_t)(1u + 4u*i)));
    }
    printf("\r\n");

    /* B) All 8 sockets, TCP, at the current (slow) SCLK */
    for (i = 0u; i < 8u; i++)
    {
        Fx_TryOpen(i, 0x01u, "TCPslow");
    }

    /* C) Different protocol modes on socket 0 */
    Fx_TryOpen(0u, 0x02u, "UDPslow");
    Fx_TryOpen(0u, 0x04u, "MACRAWslow");

    /* D) SCLK sweep.  PCLK1=42MHz: /16 /8 /4 /2 = 2.625/5.25/10.5/21 MHz */
    Fx_SpiDiv(SPI_BAUDRATEPRESCALER_16, "2.625MHz");
    Fx_TryOpen(0u, 0x01u, "TCP-16");
    Fx_SpiDiv(SPI_BAUDRATEPRESCALER_8, "5.25MHz");
    Fx_TryOpen(0u, 0x01u, "TCP-8");
    Fx_SpiDiv(SPI_BAUDRATEPRESCALER_4, "10.5MHz");
    Fx_TryOpen(0u, 0x01u, "TCP-4");
    Fx_SpiDiv(SPI_BAUDRATEPRESCALER_2, "21MHz");
    Fx_TryOpen(0u, 0x01u, "TCP-2");

    /* E) Re-scan all sockets at the fastest stable speed */
    for (i = 0u; i < 8u; i++)
    {
        Fx_TryOpen(i, 0x01u, "TCPfast");
    }

    /* F) Put the bus back before halting */
    Fx_SpiDiv(SPI_BAUDRATEPRESCALER_64, "back-0.656MHz");

    /* G) Causality control + practical recovery.
     *    G0 re-applies the SAME /64 divider (same DISABLE/ENABLE sequence)
     *       to prove the CR1 rewrite itself is not what "wakes" the chip.
     *    G1 switches to /2 and retries OPEN up to 32 times.
     *    G2 tries LISTEN on whichever socket reached SOCK_INIT.          */
    {
        uint8_t n, sr, hitSn;

        Fx_SpiDiv(SPI_BAUDRATEPRESCALER_64, "G0-same-0.656MHz");
        sr = 0u;
        for (n = 0u; n < 32u; n++)
        {
            sr = Fx_OpenOnce((uint8_t)(n % 8u));
            if (sr != 0x00u) { break; }
        }
        printf("[DEC] G0 /64 control: SR=%02X after %u tries\r\n",
               (unsigned)sr, (unsigned)((sr != 0u) ? (n + 1u) : 32u));

        Fx_SpiDiv(SPI_BAUDRATEPRESCALER_2, "G1-21MHz");
        sr = 0u;
        hitSn = 0xFFu;
        for (n = 0u; n < 32u; n++)
        {
            hitSn = (uint8_t)(n % 8u);
            sr = Fx_OpenOnce(hitSn);
            if (sr != 0x00u) { break; }
        }
        printf("[DEC] G1 /2 retries: SR=%02X on S%u after %u tries\r\n",
               (unsigned)sr, (unsigned)hitSn, (unsigned)((n < 32u) ? (n + 1u) : 32u));

        if (sr == 0x13u)
        {
            uint8_t blk = (uint8_t)(1u + 4u * hitSn);
            W5500_FdmWrite(0x0001u, blk, 0x02u);   /* LISTEN */
            HAL_Delay(10u);
            printf("[DEC] G2 LISTEN on S%u -> SR=%02X (want 14)\r\n",
                   (unsigned)hitSn,
                   (unsigned)W5500_FdmRead(0x0003u, blk));
        }
        else
        {
            printf("[DEC] G2 no SOCK_INIT reached, LISTEN skipped\r\n");
        }
    }

    printf("[DEC] ===== ROUND 2 DONE =====\r\n");

    printf("[FX] ===== DONE - halting. Restore Net_TcpInit() in main.c =====\r\n");
    for (;;) { }
}
