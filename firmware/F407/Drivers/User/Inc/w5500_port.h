#ifndef __W5500_PORT_H
#define __W5500_PORT_H

/*==============================================================================
 *  W5500 移植层的对外接口（F407 + ioLibrary_Driver）
 *
 * ★ 做什么
 *    声明 ioLibrary 接入所需的入口：一次初始化、注册 4 组回调、硬复位、版本校验
 *    总线与引脚的选择放在 .c 里由 W5500_USE_SPI1 决定，本文件不重复定义，免得两处打架
 *
 * ★ 引脚（2026-11-25 现状：W5500_USE_SPI1 = 1，走 SPI1）
 *    SCK  = PA5    SPI1_SCK   (AF5)
 *    MISO = PA6    SPI1_MISO  (AF5)
 *    MOSI = PA7    SPI1_MOSI  (AF5)
 *    CS   = PA4    GPIO 输出
 *    RST  = PB10   GPIO 输出
 *    INT  = 不接（用轮询，省一根线）
 *
 *    切回 SPI2 只需把 .c 里的 W5500_USE_SPI1 改成 0，那套接线是：
 *    PB13/PB14/PB15 三根 SPI，PB12 当 CS，RST 仍是 PB10
 *
 * ★ 影响什么
 *    SPI1 占用 PA4~PA7 与 PB10；和 SPI2 那套（PB12~PB15）互斥，只能二选一
 *    走 SPI1 时 PB12~PB15 空了出来，2026-11-24 已把 CAN2 放到 PB12/PB13（AF9）
 *
 * ★ 怎么验证
 *    W5500_PortTest() 返回 1，串口打印 VERSIONR = 0x04
 *    失败时用 W5500_PortLastStep() 看停在第几步，再判断是 SPI 通路还是 CS/RST
 *============================================================================*/

#include <stdint.h>

/* ★ W5500 版本寄存器地址（Block 0 的 VERSIONR） */
#define W5500_VERSIONR      0x0039u
#define W5500_VERSION_VAL   0x04u

/* ★ 初始化总入口：配 GPIO/SPI + 注册 4 组回调 + 硬复位 + wizchip_initialize
 *   返回 0 = 成功，负数 = 失败；失败后用 W5500_PortLastStep() 定位停在哪一步
 */
int8_t W5500_PortInit(void);

/* ★ 初始化停在第几步：1=GPIO 2=SPI 3=复位 4=wizchip 5=版本 */
uint8_t W5500_PortLastStep(void);

/* ★ 读一次版本寄存器并返回读到的字节；0x04 表示芯片在线 */
uint8_t W5500_PortReadVersion(void);

/* ★ 抓包用：每 10ms 对 socket0 发一次 OPEN，进去不返回（调试专用，正式固件别调用） */
void W5500_OpenBurstTest(void);

void W5500_VendorExactTest(void);

void W5500_FdmSocketTest(void);

void W5500_ManualSocketTest(void);

void W5500_SclkMosiTest(void);

void W5500_BitBangTest(void);

void W5500_CsDriveTest(void);

void W5500_PinDriveTest(void);

void W5500_PinDiag(void);

void W5500_RwTest(void);

void W5500_DumpRegs(void);

uint8_t W5500_PortTest(void);

/* Register-level forensics: dump common/socket/SRAM registers step by step.
 * Halts at the end - replace it with Net_TcpInit() in main.c to resume. */
void W5500_ForensicsTest(void);

/* ★ 网络初始化：写 MAC/IP/掩码/网关，再读回 PHY 状态；返回 1 = 链路已连上 */
uint8_t W5500_NetInit(void);

/* ★ 2026-11-30 加：读回静态网络参数（Web 只读显示用）
 * 做什么：把 s_netinfo 里的 MAC / IP / 掩码 / 网关拷到调用方缓冲。
 * 为什么不在 web_srv.c 里再写一份：IP 只允许有一个来源，两处写死必然漂移。
 * 影响什么：只读；某个指针为 0 时跳过对应项，MAC 拷 6 字节、其余拷 4 字节。
 * 怎么验证：页面显示的地址应与本机 ping 的 192.168.1.100 一致。
 */
void W5500_GetNetInfo(uint8_t *mac, uint8_t *ip, uint8_t *sn, uint8_t *gw);

/* ★ PHY 链路状态；1 = 网线插着且对端有响应 */
uint8_t W5500_LinkUp(void);

/* ★ SPI 收发统计：ok = 成功次数，err = 失败次数 */
extern volatile uint32_t g_spi_ok_cnt;
extern volatile uint32_t g_spi_err_cnt;

/* ★ 自愈（2026-11-30 加）
 *
 * 做什么：W5500_HealthPoll 在主循环里定期看芯片；命中检测条件时 W5500_Recover
 *   做"长复位 + PHY 复位 + 全量重初始化 + 五个服务重开"。
 *
 * 为什么不能只重走 W5500_PortInit：两次失效时 ST-Link 复位 MCU 后固件重跑
 *   PortInit（RST 拉低 50 ms）仍然救不回来，所以恢复把 RST 拉到 200 ms，
 *   并额外做一次 PHYCFGR.bit7 的 PHY 复位。
 *
 * 影响什么：每次恢复阻塞约 1~2 s，断掉所有连接；计数在 g_w5500_health 里。
 *
 * 怎么验证：WDRST 主动跑一次；TCPD 的 rc/rf/rl/lnk/sfc/cnd 可对账；
 *   用 SWD 读 g_w5500_health，可在网络全死时看到最后一拍健康状态。
 *============================================================================*/
typedef struct
{
    uint32_t tick;              /* 最近一次 HealthPoll 的时间戳 */
    uint32_t recover_cnt;       /* 恢复成功次数 */
    uint32_t recover_fail;      /* 恢复失败次数 */
    uint32_t recover_last_ms;   /* 最近一次恢复开始时间 */
    uint32_t sock_fail_streak;  /* socket()/listen() 连续失败次数 */
    uint32_t timeout_edges;     /* Sn_IR TIMEOUT 上升沿累计 */
    uint32_t cond_last;         /* 最近一次触发条件：1=A(链路) 2=B(socket) */
    uint32_t link_down_ms;      /* 本次 link 连续为 0 的起点，0=当前正常 */
    uint8_t  ver;               /* 最近一次读到的 VERSIONR */
    uint8_t  link;              /* 最近一次 PHYCFGR.LINK */
    uint8_t  ver_ok;            /* 1 = VERSIONR 读到 0x04 */
    uint8_t  reserved;
} W5500_Health_t;

extern volatile W5500_Health_t g_w5500_health;

/* 原始计数（TCPD 直接读；健康快照里有同样一份） */
extern volatile uint32_t g_w5500_recover_cnt;
extern volatile uint32_t g_w5500_recover_fail;
extern volatile uint32_t g_w5500_recover_last_ms;
extern volatile uint32_t g_w5500_recover_streak;
extern volatile uint32_t g_w5500_sock_fail_streak;

/* 跑一次完整恢复；0=成功，-1=有步骤失败（看 WDRST S 的 step） */
int8_t W5500_Recover(void);

/* 主循环定期调用；内部 100 ms 自限速 */
void W5500_HealthPoll(void);

/* 把最近一次恢复的分步结果格式化成一行，给 WDRST S 用 */
uint16_t W5500_FormatLastRecover(char *out, uint16_t cap);

/* 各服务重开 socket 时回报结果，用于检测条件 B */
void W5500_ReportSockFail(void);
void W5500_ReportSockOk(void);

#endif /* __W5500_PORT_H */
