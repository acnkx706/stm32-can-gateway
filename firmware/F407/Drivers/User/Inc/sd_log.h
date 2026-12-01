#ifndef __SD_LOG_H
#define __SD_LOG_H

#include "stm32f4xx_hal.h"

/*==============================================================================
 *  SD 镜像账本：把 CAN 上的记录仪数据落成 CSV 文件
 *
 *  做了什么
 *    接收记录仪的 0x101 到 0x105 五帧，拼成与记录仪卡上格式相同的一行，
 *    攒够十行写一次 SD 卡，存在 0:\REC\ 目录里。
 *
 *  为什么
 *    网络不可靠时数据要有地方待着。F407 的 RAM 断电就丢，
 *    而记录仪那张卡是原始账本、按三天滚动删，不能当作上行缓冲。
 *
 *  影响什么
 *    只在收到 0x105 那一帧时判定"一行结束"，五帧必须各来一次。
 *    缺帧或重复都整行丢弃，宁可少写也不写错。
 *
 *  怎么验证
 *    结果全放进全局 g_sdlog，本板无板载串口，用 ST-Link 读：
 *    ST-LINK_CLI -c SWD HOTPLUG -r8 <地址> <字节数>
 *    拔卡插电脑应看到 0:\REC\GW0001.CSV 且列数与记录仪一致。
 *============================================================================*/

/*==============================================================================
 *  一行数据的字段快照
 *
 *  做什么
 *    中断里只把 CAN 帧解成这些字段，拼文本留到主循环。
 *
 *  为什么从 sd_log.c 挪到这里
 *    P0 的点表种子 gw_pt_seed.c 要用 offsetof(SdRow_t, 成员) 把
 *    “哪个通道写进哪一列”写成常量表。字段名、类型、顺序一字未改。
 *
 *  影响什么
 *    布局不变（4 个 32 位 + 12 个 16 位，共 40 字节），sd_log.c 内用法不变。
 *============================================================================*/
typedef struct
{
    uint32_t seq;
    uint32_t tick;
    uint32_t press10;   /* 0.1 Pa，等于 CAN 上的 Pa 乘 10 */
    uint32_t rtc;
    int16_t  ax;
    int16_t  ay;
    int16_t  az;
    int16_t  gx;
    int16_t  gy;
    int16_t  gz;
    int16_t  temp_ds;
    int16_t  temp_chip;
    uint16_t humi;
    uint16_t light;
    uint16_t vbat;
    uint16_t sonar;
} SdRow_t;

/*==============================================================================
 *  统计计数（全局，供 ST-Link 直接读）
 *
 *  为什么单独立一个结构体
 *    出问题时要能一眼分清是"没有数据"还是"数据被丢了"，
 *    所以正常行、坏行、溢出分别计数，不合并成一个。
 *============================================================================*/
typedef struct
{
    uint32_t row_ok;        /* 凑齐五帧并成功排进队列的行数 */
    uint32_t row_bad;       /* 五帧不齐、被整行丢弃的次数 */
    uint32_t row_overrun;   /* 队列满、丢掉最旧一行的次数 */
    uint32_t flush_ok;      /* 成功写卡的次数 */
    uint32_t flush_err;     /* 写卡失败的次数（含重试） */
    uint32_t loss_write;    /* 三次连击仍失败、整批被丢掉的批数 */
    uint32_t remount_cnt;   /* 卸载重挂次数 */
    uint32_t bytes_total;   /* 累计写进卡的字节数 */
    uint16_t file_no;       /* 当前文件号，对应 GW<file_no>.CSV */
    uint8_t  mounted;       /* 1 = 文件系统挂载成功 */
    uint8_t  last_fr;       /* 最近一次 FatFs 返回码 */
    uint8_t  stage;         /* 初始化停在哪个阶段 */
    uint8_t  flush_stage;   /* 落盘失败在哪一步：1=写头 2=f_write 3=f_sync 4=重连 */
    uint8_t  pad;
    uint8_t  pad2[2];
    uint32_t last_hal_err;  /* 失败那一刻 uSdHandle.ErrorCode，HAL 每次调用开头会清零 */
    uint32_t last_sta;      /* 失败那一刻 SDIO->STA，用来判断是哪个标志触发的 */
    uint32_t max_write_ms;  /* f_write 单次最长耗时（关中断期间），毫秒 */
    uint32_t max_sync_ms;   /* f_sync  单次最长耗时（关中断期间），毫秒 */
    uint32_t sum_write_ms;  /* f_write 累计耗时 */
    uint32_t sum_sync_ms;   /* f_sync  累计耗时 */
    uint32_t flush_cnt_crit;/* 带关中断落盘的次数，用来算平均 */
    uint32_t selfcheck_ok;  /* 写完立刻回读，逐字节一致的次数 */
    uint32_t selfcheck_err; /* 回读不一致的次数 —— 出现就说明写路径坏了 */
    uint32_t selfcheck_first;/* 第一次不一致发生在第几个字节 */
    uint32_t selfcheck_len;  /* 那一次比对的长度 */
    uint32_t selfcheck_exp;  /* 内存里那一个字节应该是多少 */
    uint32_t selfcheck_got;  /* 卡上读回来的是多少 */
    uint32_t selfcheck_badn; /* 那一次比对里有多少字节不同 */

    /* 2026-11-27 加：selfheal 的计数，追加在末尾。
     * 为什么放最后：前面各字段的偏移不能变，
     * ST-Link 按偏移读的老脚本要照旧能用。 */
    uint32_t heal_cnt;       /* 截掉残行的次数，每次修复 +1 */
    uint32_t heal_cut;       /* 累计截掉的字节数 */
    uint32_t heal_lines;     /* 累计丢弃的行数，含最后一个半行碎片 */
    uint32_t heal_last_cut;  /* 最近一次截掉多少字节 */
} SdLogStat_t;

extern SdLogStat_t g_sdlog;

/*==============================================================================
 *  对外接口
 *============================================================================*/

/* 上电调用一次：挂载、建 REC 目录、找文件号、打开文件 */
void SdLog_Init(void);

/* 每收到一帧 CAN 调用（中断上下文）：只搬字段和计数，不做费时操作 */
void SdLog_OnFrame(uint32_t id, const uint8_t *d, uint8_t dlc);

/* 主循环调用：取一行、拼文本、够十行就落盘 */
void SdLog_Poll(void);

/* 立即把缓冲里的内容写进卡，返回 1 表示成功 */
uint8_t SdLog_Flush(void);

#endif /* __SD_LOG_H */
