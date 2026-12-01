#ifndef __NET_UP_H
#define __NET_UP_H

#include "stm32f4xx_hal.h"

/*==============================================================================
 *  补传通道：把 SD 卡上的 REC 账本经以太网送给对端（PC 假云端 / ESP32）
 *
 *  做了什么
 *    在 W5500 的 socket 7 上开 TCP 服务端（:5001），按
 *    补传协议 v1（见 docs/01-架构与数据流.md 第 7.1 节）应答对端的 U 请求，一块一块把
 *    GWnnnn.CSV 送出去；对端回 ok 才推进游标，整个文件确认完才迁到 0:\OK\。
 *
 *  为什么自己做而不复用 net_tcp.c
 *    5000 端口那个是"命令通道"（PING / Q / CAN 转发），一问一答、几十字节；
 *    这里要吐 512 字节一块、还要读卡、写游标、改名，语义完全不同。
 *    混在一个 socket 里会让命令通道的响应被文件传输拖住。
 *
 *  影响什么
 *    占 socket 7。每块读卡 512 字节约 2 ms，比一次落盘（十几毫秒）便宜。
 *    对端没连时不占任何时间，只有一次寄存器查询。
 *
 *  怎么验证
 *    PC 侧：按补传协议实现一个 sink 客户端（本仓库未附带）
 *    板侧看 g_up：conn_cnt 涨 1、blk_ack 涨、file_done 涨、blk_skip 应恒 0。
 *============================================================================*/

/* 对端连的服务端口 */
#define NET_UP_PORT     5001u

/*==============================================================================
 *  统计（全局，供 ST-Link 热插拔读）
 *
 *  为什么单独立一个结构体
 *    补传是"慢慢发生"的事，出错时侯现场可能已经过了一小时，
 *    只有把每次连接、每块、每次重试都记下来，事后才分得清是链路问题还是卡的问题。
 *
 *  字段偏移（改了要同步 soak 脚本）
 *    0  conn_cnt     4  blk_sent      8  blk_ack     12  blk_retry
 *   16  blk_skip    20  file_done    24  cur_no(u16) 26  pad
 *   28  cur_off     32  kept_total   36  dropped_total
 *============================================================================*/
typedef struct
{
    uint32_t conn_cnt;       /* 对端连上来的次数 */
    uint32_t blk_sent;       /* 发出去的块数 */
    uint32_t blk_ack;        /* 被确认的块数 */
    uint32_t blk_retry;      /* 收到 retry 的次数 */
    uint32_t blk_skip;       /* 同一块连续 5 次失败后跳过的次数，非 0 要人看卡 */
    uint32_t file_done;      /* 整文件确认后迁到 OK 的个数 */
    uint16_t cur_no;         /* 当前游标里的文件号 */
    uint16_t pad;
    uint32_t cur_off;        /* 当前游标里的偏移 */
    uint32_t kept_total;     /* 累计上云行数（对端算的） */
    uint32_t dropped_total;  /* 累计被行 CRC 过滤掉的行数 */

    /* 2026-11-27 加：诊断字段。
     * 为什么需要：本板没有板载串口，printf 看不到，
     * 端口没起来时只能靠"停在哪一步"来判断，不能猜。 */
    uint32_t poll_cnt;       /* 进过多少次轮询；恒 0 = 这个函数根本没被调用 */
    uint32_t last_sr;        /* 最近一次读到的 socket 7 状态 */
    uint32_t stage;          /* 0=没初始化 1=初始化完成 2=socket() 开成功 3=listen 成功 */
    uint32_t max_blk_us;     /* 单块"读卡+编码+发送"最长耗时，DWT 测，微秒 */
    uint32_t lseek_cnt;      /* 真正调用 f_lseek 的次数（顺序读应该很少） */
} NetUpStat_t;

extern NetUpStat_t g_up;

/* 上电调用一次：建 OK / UP 目录、读游标 */
void Net_UpInit(void);

/* 主循环调用：查一次 socket、处理一行命令，不阻塞 */
void Net_UpPoll(void);

/* ★ 只重开 socket 7（2026-11-30 加，自愈用）
 *   不重跑 Net_UpInit（那会建目录、读游标、碰 FatFs），只清连接状态 */
int8_t Net_UpReopen(void);

#endif /* __NET_UP_H */
