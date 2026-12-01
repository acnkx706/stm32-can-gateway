#ifndef __TOF_H
#define __TOF_H

/*==============================================================================
 *  ToF 激光测距模块（上海菊辉，Modbus RTU 从站）—— USART3 主站驱动
 *
 *  ★ 做什么
 *    · Tof_Init   配 USART3（PB10=TX / PB11=RX，AF7，9600 8N1），懒初始化
 *    · Tof_Poll   非阻塞状态机：空闲 → 发请求 → 等回包 → 校验 → 回空闲
 *    · 周期轮询寄存器 3~7（距离 / 可信度 / 设置可信度 / 阈值 / 有效标志），
 *      开机第一轮先读寄存器 0（版本号），成功一次之后只读 3~7
 *    · Tof_Result 返回最近一次采样结果；Tof_GetStats 返回计数器
 *
 *  ★ 为什么不做成阻塞式
 *    9600 下一问一答约 24 ms（8 字节请求 8.3 ms + 15 字节应答 15.6 ms，
 *    按 10 bit/字节算），直接阻塞会把 CAN 转发和 TCP 命令一起卡住。
 *    状态机每圈只做"查一次就走"，单次占用主循环微秒级。
 *
 *  ★ 影响什么
 *    占 PB10 / PB11 和 USART3；USART3 的中断在 tof.c 里自己接管，
 *    不经过 HAL 的 IT 状态机，也不碰 link_esp.c 已有的 HAL 回调。
 *
 *  ★ 怎么验证
 *    · TOF 命令：dist 应在 50~4000 之间，age 小于 TOF_FRESH_MS 说明刚采到
 *    · 用手指挡在探头前，dist 应变小；移开恢复
 *    · 拔掉模块 100 ms 后 to 计数开始涨，连续 5 次后 p 变成 5000
 *============================================================================*/

#include <stdint.h>

/* ★ 参数去处（2026-11-30）
 * 从站地址、寄存器、周期、三个超时、退避已经抽进 tof.c 的 s_mb；
 * 下面的 #define 只作为 s_mb 的初值保留，运行期不再直接读。
 * TOF_BAUD 例外：它由串口层在 tof_hw_config 里直接读，属于端口参数。
 */

/* ★ 协议常量（来源：ToF 模块的 Modbus RTU 手册） */
#define TOF_ADDR            1u      /* 出厂从站地址；广播 247 只用于改地址，日常禁用 */
#define TOF_BAUD            9600u   /* v1.04 起固定不可改 */

/* ★ 寄存器布局（模块专有，不放进 Mbm_Slave_t）
 *
 * 版本号 0 只在开机读一次，最多试 TOF_VER_TRIES 次；之后固定读距离块。
 * 距离块 5 个寄存器：3 距离、4 可信度、5 设置可信度、6 阈值、7 有效标志。
 * 偏移是相对块首的字节偏移，块首换到别的地址时解析不用跟着改。
 * 来源：ToF 模块的 Modbus RTU 手册，保持寄存器 3~7。
 */
#define TOF_VER_REG         0u
#define TOF_VER_CNT         1u
#define TOF_DIST_REG        3u
#define TOF_DIST_CNT        5u
#define TOF_OFS_DIST        0u
#define TOF_OFS_CONF        2u
#define TOF_OFS_VALID       8u

/* ★ 轮询周期
 *
 * 做什么：定成 200 ms（5 Hz）。
 * 为什么不是文档说的 33~50 ms：实测两种节奏都是 100% 正确（2026-11-30 扫频：
 *   30/60/100/150/200 ms 各 40 次全过），40 ms 拿不到任何额外信息，因为
 *   · 模块刷新率固定 30 Hz（33 ms），采得更密只是重复读同一个数
 *   · 屏幕判新鲜度用 TOF_FRESH_MS = 300 ms，200 ms 周期最坏 age = 225 ms，够
 *   · 设备表 1500 ms 才判离线，200 ms 已经快 7 倍
 * 影响什么：每 200 ms 一次 24 ms 的事务，占总线约 12%，主循环每次几微秒。
 * 怎么验证：TOF 的 age 应稳定小于 300；DEV 里 TOF-1 的速率应为 5.0/s。
 */
#define TOF_POLL_MS         200u

/* ★ 两个超时，缺一不可
 * · TOF_GAP_MS：已经收到字节之后，连续这么多毫秒没有新字节就认为这一帧到此为止。
 *   9600 下一个字节 1.04 ms，3.5 个字符的帧间隔只要 3.65 ms；取 20 ms 是给
 *   模块内部处理留余量。没有它，一个只收到一半的坏帧要白等到 100 ms。
 * · TOF_REQ_TIMEOUT_MS：从发送完成算起的绝对上限，防止一个字节都没回来时卡住。
 *   实测一问一答 22~23 ms（2026-11-30 第一步探测，3 次 n=7 dt=22~23 ms）。
 */
#define TOF_GAP_MS          20u
#define TOF_REQ_TIMEOUT_MS  100u

/* ★ 发送完成超时
 * · 8 字节请求在 9600、8N1 下要 8.33 ms（10 bit/字节 × 8 ÷ 9600 算得），
 *   所以这个数必须明显大于 8.33；30 ms 是它约 3.6 倍
 * · 它的作用只是"串口中断挂死时别把状态机锁住"，不是正常路径
 */
#define TOF_TX_TIMEOUT_MS   30u

/* ★ 掉线退避
 * · 连续失败 TOF_FAIL_BACKOFF 次之后，改成每 TOF_BACKOFF_MS 重试一次
 * · 否则模块一直不在线时会每秒白跑几十次空转
 * · 为什么是 2000 而不是 5000：烧录或 SWD 之后模块会有一小段不响应期
 *   （2026-11-30 实测），退避短一点能更快走回正常节奏；代价只是掉线时
 *   每 2 秒多发一帧、每秒多约 8 字节的请求
 */
#define TOF_FAIL_BACKOFF    5u
#define TOF_BACKOFF_MS      2000u

/* ★ 读版本最多试几次
 * · 开机第一轮读寄存器 0；连试 3 次不成说明模块可能不在线，
 *   就先去读距离（距离才是主数据），别把轮询卡在读版本上
 */
#define TOF_VER_TRIES       3u

/* ★ 屏幕端判"数据还新鲜"的阈值
 * · 用法：HAL_GetTick() - Tof_Result()->last_ok_tick > TOF_FRESH_MS 就显示 "---"
 * · 200 ms 周期下一次事务约 24 ms，最坏 age = 224 ms，留 76 ms 余量
 * · 300 ms 也能容忍"偶尔漏一帧"（漏一帧 age 约 424 ms > 300，会闪一下 "---"，
 *   这是想要的：连续漏帧就该显示不新鲜）
 * · 这个值只在显示层用，不影响轮询本身
 */
#define TOF_FRESH_MS        300u

/* ★ 缓冲区尺寸
 * · 5 寄存器应答最长 15 字节；24 给将来多读几个寄存器留余量
 * · 环形缓冲 64 字节，足够装下两整帧，主循环晚来几毫秒也不会丢
 */
#define TOF_FRAME_MAX       24u
#define TOF_RING_LEN        64u

/* ★ err 字段取值 */
#define TOF_ERR_NONE        0u
#define TOF_ERR_TIMEOUT     1u   /* 100 ms 内没凑够一帧 */
#define TOF_ERR_CRC         2u   /* 帧长对了但 CRC 不过 */
#define TOF_ERR_FORMAT      3u   /* 从站地址/功能码/字节数不对 */
#define TOF_ERR_INIT        4u   /* USART3 初始化失败 */

/* ★ 状态机状态 */
#define TOF_ST_IDLE         0u
#define TOF_ST_TX           1u
#define TOF_ST_WAIT         2u

/* ★ 最近一次采样结果（屏幕端只读这里，不许在主循环里现发帧）
 *
 * 为什么要把 last_ok_tick 单独拿出来
 *   只有"上一次采样成功的时刻"能让屏幕区分"模块掉线"和"刚采到但值没变"。
 *   否则屏幕只能盯 dist 有没有变化来猜，那是启发式，不是证据；
 *   而屏幕上一直挂着一个旧数字，比显示 "---" 更糟。
 *
 * last_ok_tick 只在 CRC 通过且格式正确时刷新，失败一律不动。
 */
typedef struct
{
    uint16_t n;             /* 最近一帧收到几个字节 */
    uint8_t  raw[TOF_FRAME_MAX]; /* 最近一帧原样字节，诊断用 */
    uint8_t  crc_ok;        /* 1 = 末两字节与 CRC16/Modbus 计算结果一致 */
    uint8_t  modbus_ok;     /* 1 = 地址 1、功能码 03、字节数对、CRC 通过 */
    uint8_t  err;           /* TOF_ERR_xxx，0 = 最近一次正常 */
    uint16_t dist_mm;       /* 寄存器 3：实时距离，单位 mm */
    uint16_t conf;          /* 寄存器 4：当前可信度 0~100 */
    uint8_t  valid;         /* 寄存器 7：有效标志 0/1 */
    uint16_t ver;           /* 寄存器 0：版本号，例如 101 表示 V1.01 */
    uint16_t dt_ms;         /* 最近一次事务耗时（开始到校验完） */
    uint32_t last_ok_tick;  /* ★ 最近一次成功采样的 HAL_GetTick，失败不更新 */
} Tof_Probe_t;

/* ★ 计数器（诊断与浸泡用） */
typedef struct
{
    uint32_t req;           /* 发出去的请求数 */
    uint32_t ok;            /* 成功（CRC + 格式都对） */
    uint32_t crc_err;       /* CRC 错 */
    uint32_t timeout;       /* 超时 */
    uint32_t bad_len;       /* 帧头/字节数不对 */
    uint32_t drop;          /* 环形缓冲满丢掉的字节 */
    uint32_t ore;           /* 硬件溢出次数 */
    uint16_t consec_fail;   /* 连续失败次数，成功清零 */
    uint8_t  state;         /* TOF_ST_xxx */
    uint8_t  last_err;      /* TOF_ERR_xxx */
    uint32_t period_ms;     /* 当前轮询周期（退避后是 5000） */
    uint32_t want_ms;       /* 配置的轮询周期，退避时也不变，供 TOFP 读回 */

    /* 2026-11-30 加：查"开机几次之后永久静默"用的 TX 侧计数
     * · txq：已经写进 DR 的字节数（每写一个 +1）
     * · txd：一次发送序列真正走完的次数（TXEIE 被关掉的那一刻 +1）
     * · isr：USART3 中断进入次数 —— 它停住就说明中断源没了，
     *        这一条比 ore 有用：ISR 不跑的时候 ORE 也永远是 0
     * · hw_*：Tof_GetStats() 那一刻的寄存器快照（引脚与串口配置有没有被改掉）
     */
    uint32_t txq;
    uint32_t txd;
    uint32_t isr;
    uint32_t hw_moder;      /* GPIOB->MODER */
    uint32_t hw_afr1;       /* GPIOB->AFR[1]（PB8~PB15 的复用号） */
    uint32_t hw_cr1;        /* USART3->CR1 */
    uint32_t hw_sr;         /* USART3->SR */
} Tof_Stats_t;

/* 配 USART3（懒初始化，可重复调用） */
void Tof_Init(void);

/* 主循环每圈调一次：状态机推进，不阻塞 */
void Tof_Poll(void);

/* 改轮询周期（毫秒），返回实际生效值
 * 为什么留这个口：模块到底能吃多快的节奏是实测出来的，不是文档说了算；
 * 有了它，找临界节奏不用每次改常量重烧。取值钳在 20~5000。 */
uint16_t Tof_SetPeriod(uint16_t ms);

/* 回一行当前主站从站描述（MB 命令用，只读，不阻塞） */
uint16_t Tof_ReportSlave(char *out, uint16_t max);

/* 取最近一次采样结果（只读） */
const Tof_Probe_t *Tof_Result(void);

/* 取计数器（只读） */
const Tof_Stats_t *Tof_GetStats(void);

/* CRC16/Modbus：poly 0xA001（反向表示），初值 0xFFFF，低字节在前
 * 自测向量（与协议文档第五节的实测字节一一对应）：
 *   "01 03 00 03 00 01" => 0x0A74（线上 74 0A）
 *   "01 03 00 00 00 01" => 0x0A84（线上 84 0A）
 *   "01 03 00 03 00 05" => 0xC975（线上 75 C9）
 *   "01 03 02 00 65"    => 0x6F78（线上 78 6F）
 */
uint16_t Tof_Crc16(const uint8_t *p, uint16_t len);

#endif /* __TOF_H */
