/**
  ******************************************************************************
  * @file    can_gw_prof.h
  * @brief   OTA 转发耗时探针：把主循环、命令通道、ISO-TP 转发各段耗时累加
  ******************************************************************************
  * 做了什么
  *   用 DWT 周期计数器（168 MHz，1 周期 = 5.95 ns）给四处打点：
  *   主循环一圈、一次网络轮询、一次 ISO-TP 转发、一次装邮箱。
  *   另外还量三段间隔：记录仪回包、PC 空档、整块周期。
  *
  * 为什么需要
  *   "65 ms 花在软件上" 是从总时间减掉擦除/校验/等流控倒推出来的，
  *   没有一处是直接量到的。先量后改，否则不知道改哪一条才有用。
  *
  * 影响什么
  *   只读计数器和累加，不改任何判断。每个打点约 6 个周期，
  *   主循环一圈 168000 周期，占比 0.004% 量级。
  *   RAM 多占约 200 字节，ZI 段 88064 字节，占 0.2%。
  *
  * 怎么验证
  *   TCP 发 QTR 清零，跑一次 OTA，再发 QT 读回各段毫秒数；
  *   各段时间之和应能对上总耗时，对不上说明漏量了某一段。
  *
  * 数据来源
  *   2026-11-28 首次接入，读数见 docs/06-故障案例.md
  ******************************************************************************
  */

#ifndef CAN_GW_PROF_H
#define CAN_GW_PROF_H

#include <stdint.h>

/* ★ 读数换算：主频 168 MHz，一毫秒 = 168000 周期
 * · 不写成常量，因为 SystemClock_Config 才是唯一权威，Prof_Init 里问 HAL
 */
extern volatile uint32_t g_pf_mhz;

/* ★ 主循环
 * · loop_cyc / loop_n 得出"一圈平均多少毫秒"，loop_max 是最坏一圈
 * · sleep_cyc 是圈末 HAL_Delay(1u) 真实睡掉的时间，用来验证"至少 1 ms"这个猜测
 */
extern volatile uint64_t g_pf_loop_cyc;
extern volatile uint32_t g_pf_loop_max;
extern volatile uint32_t g_pf_loop_n;
extern volatile uint64_t g_pf_sleep_cyc;
extern volatile uint32_t g_pf_sleep_max;

/* ★ 命令通道（net_tcp.c 的 Net_TcpPoll 与 Fwd_Exec）
 * · tcp_cyc 是进函数到返回的总时间，tcp_rx 是这一轮从 socket 读出的字节数
 * · cmd_n 是执行过的命令条数，poll_cmd_max 是"一轮最多处理了几条命令"
 */
extern volatile uint64_t g_pf_tcp_cyc;
extern volatile uint32_t g_pf_tcp_max;
extern volatile uint32_t g_pf_tcp_n;
extern volatile uint32_t g_pf_tcp_rx;
extern volatile uint32_t g_pf_tcp_rx_max;
extern volatile uint32_t g_pf_cmd_n;
extern volatile uint32_t g_pf_poll_cmd_max;

/* ★ CAN 发帧（Fwd_Exec 的 CAN 分支 + CanGw_SendStd）
 * · send_cyc 含"邮箱满就等 1 ms 再试"的时间，mb_retry 是撞上邮箱满的次数
 * · 这一项是唯一在命令路径上主动 sleep 的地方，必须单独算清楚
 * · ss_* 是 CanGw_SendStd 本体的耗时：ss_n 次里 ss_fail 次撞上邮箱满
 */
extern volatile uint64_t g_pf_send_cyc;
extern volatile uint32_t g_pf_send_max;
extern volatile uint32_t g_pf_mb_retry;
extern volatile uint64_t g_pf_mb_cyc;
extern volatile uint32_t g_pf_mb_max;
extern volatile uint64_t g_pf_ss_cyc;
extern volatile uint32_t g_pf_ss_max;
extern volatile uint32_t g_pf_ss_n;
extern volatile uint32_t g_pf_ss_fail;

/* ★ ISO-TP 转发（CanGw_FwdIsoTp 与 CanGw_WaitFc）
 * · fwd 是整函数耗时，含等流控；fcw 单独把等待流控抠出来
 * · 两者之差就是转发本身的软件开销
 */
extern volatile uint64_t g_pf_fwd_cyc;
extern volatile uint32_t g_pf_fwd_max;
extern volatile uint32_t g_pf_fwd_n;
extern volatile uint64_t g_pf_fcw_cyc;
extern volatile uint32_t g_pf_fcw_max;
extern volatile uint32_t g_pf_fcw_n;

/* ★ 一段传输的三个间隔（都按"每块一次"计）
 * · rec：最后一个连续帧装进邮箱 到 记录仪回 0x76 落地，是记录仪自己的处理时间
 * · gap：0x76 落地 到 下一个首帧被处理，这段时间网关是闲的，属于 PC 侧空档
 * · blk：首帧 到 下一个首帧，就是"每块墙钟"
 */
extern volatile uint64_t g_pf_rec_cyc;
extern volatile uint32_t g_pf_rec_max;
extern volatile uint32_t g_pf_rec_n;
extern volatile uint64_t g_pf_gap_cyc;
extern volatile uint32_t g_pf_gap_max;
extern volatile uint32_t g_pf_gap_n;
extern volatile uint64_t g_pf_blk_cyc;
extern volatile uint32_t g_pf_blk_max;
extern volatile uint32_t g_pf_blk_n;

/* ★ 打点接口
 * · Prof_Init 必须在第一个 CAN 中断之前调，否则 CYCCNT 恒为 0
 * · Prof_LoopEnter 放主循环第一句；Prof_LoopSleep 在 HAL_Delay 之后调
 * · Prof_Reset 由 QTR 命令调用，把上面所有计数清零
 */
void     Prof_Init(void);
void     Prof_LoopEnter(void);
void     Prof_LoopSleep(uint32_t cyc);
void     Prof_Reset(void);
uint32_t Prof_CycToUs(uint32_t cyc);

/* ★ 取当前周期数。写成宏是为了让调用处看不出 DWT 的存在 */
#define PROF_NOW()          (DWT->CYCCNT)

/*==============================================================================
 *  ★ 2026-11-30 加：主循环分段计时（task-30）
 *
 *  ★ 做了什么
 *    给主循环里每一段调用前后各打一个 DWT 周期戳，累计每段的
 *    总耗时 / 最大单次 / 调用次数。读数走 QT 旁边新加的 QTS 命令。
 *
 *  ★ 为什么需要
 *    2026-11-30 实测主循环一圈 16.4 ms，其中 vTaskDelay 只占 1.79 ms，
 *    剩下约 14 ms 不知道落在哪一段。没有分段账就只能猜。
 *
 *  ★ 影响什么
 *    每段 2 次 DWT 读加 3 条累加，14 段合计每圈约 28 次读、150 个周期
 *    （0.9 us），相对 16 ms 是 0.006%。只加计时，不改任何调用顺序。
 *
 *  ★ 怎么验证
 *    QTR 清零后空转 30 秒，QTS 三页的"总毫秒/圈数"之和应接近 QT 的 loop 均值；
 *    加计时前后 QT 的 loop 平均值差应小于 0.1%。
 *============================================================================*/

/* ★ 槽位编号。顺序就是主循环里的调用顺序，别重排，否则和历史数据对不上 */
enum
{
    PF_S_LINK = 0,      /* Link_Poll                     每圈 */
    PF_S_TOF,           /* Tof_Poll                      每圈 */
    PF_S_LVGL,          /* lv_timer_handler + Ui_Update  5 ms 节拍 */
    PF_S_CANP1,         /* CanGw_Poll 第一次             5 ms 节拍 */
    PF_S_APPSYN,        /* App_SyncFromCan               5 ms 节拍 */
    PF_S_MBPUSH,        /* Modbus_PushData               5 ms 节拍 */
    PF_S_TCP,           /* Net_TcpPoll                   每圈 */
    PF_S_MBTCP,         /* Modbus_TcpPoll                每圈 */
    PF_S_WEB,           /* Web_SrvPoll                   每圈 */
    PF_S_UP,            /* Net_UpPoll                    抢到 fs 锁才跑 */
    PF_S_GWDEV,         /* GwDev_Poll                    每圈 */
    PF_S_TMSYN,         /* CanGw_TimeSyncPoll            每圈 */
    PF_S_CANP2,         /* CanGw_Poll 第二次             每圈 */
    PF_S_PR1S,          /* 每秒两段 printf               1 次/秒 */
    PF_S_NUM
};

extern volatile uint64_t g_pf_seg_cyc[PF_S_NUM];   /* 累计周期 */
extern volatile uint32_t g_pf_seg_max[PF_S_NUM];   /* 单次最长，周期 */
extern volatile uint32_t g_pf_seg_n[PF_S_NUM];     /* 调用次数 */
extern const char *const g_pf_seg_name[PF_S_NUM];  /* QTS 打印用的短名 */

/* ★ 分段打点。调用处固定写三行：
 *      PF_SEG_BEG();
 *      Xxx_Poll();
 *      PF_SEG_END(PF_S_XXX);
 *   _pf_t 是调用处函数里的局部变量，主循环开头声明一次就够。
 */
#define PF_SEG_BEG()        (_pf_t = PROF_NOW())
#define PF_SEG_END(slot)                                    \
    do {                                                    \
        uint32_t _d = PROF_NOW() - _pf_t;                   \
        g_pf_seg_cyc[(slot)] += (uint64_t)_d;               \
        if (_d > g_pf_seg_max[(slot)])                      \
        {                                                   \
            g_pf_seg_max[(slot)] = _d;                      \
        }                                                   \
        g_pf_seg_n[(slot)]++;                               \
    } while (0)
#endif /* CAN_GW_PROF_H */
