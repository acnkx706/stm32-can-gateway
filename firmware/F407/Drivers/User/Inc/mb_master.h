#ifndef __MB_MASTER_H
#define __MB_MASTER_H

/*==============================================================================
 *  Modbus 主站：单从站、单寄存器块的轮询描述
 *
 *  做了什么
 *    把"读哪台从站、哪段寄存器、多久读一次、超时和退避怎么算"
 *    收进一个结构体。主站状态机只认这个结构体，不认具体设备。
 *
 *  本阶段只加类型，不加 .c
 *    Keil 工程文件被外部工具改过时，新增 .c 必须同步改 uvprojx，
 *    否则不参与编译。所以 ②-a 只新增这个头文件，报告函数暂时放在 tof.c 里。
 *
 *  影响什么
 *    只有类型定义，不占 RAM；实例由使用方定义在各自的 .c 里。
 *
 *  怎么验证
 *    tof.c 的 s_mb 每个字段应能逐项对上抽取前的 #define。
 *============================================================================*/

#include <stdint.h>

/* ★ 功能码：本结构只描述读寄存器类事务 */
#define MBM_FC_READ_HOLDING  0x03u
#define MBM_FC_READ_INPUT    0x04u

/* ★ 应答数据字节数：功能码 03/04 固定为 2 乘寄存器数量 */
#define MBM_DATA_BYTES(p)    ((uint8_t)(2u * (p)->cnt))

/* ★ 单从站描述
 *
 * 字段含义
 *    addr/fc/reg/cnt 决定"读什么"；poll_ms 和三个超时决定"多久读、等多久"；
 *    fail_backoff/backoff_ms 决定"连续失败后怎么退"。
 * 边界
 *    cnt 最大 125（Modbus 协议上限），应答帧长 = 3 + 2*cnt + 2。
 *    接收窗口必须不小于 2*cnt+5：tof.c 的 TOF_FRAME_MAX 是 24，
 *    所以 cnt 最大 9；当前 cnt=5 时帧长 15，余 9 字节。
 *
 *    帧长超窗的后果
 *      cnt 超过 9 时帧长超过 24，状态机会停在窗口满，最后按超时收场（to 涨）。
 *
 *    本结构不描述解析语义：哪个寄存器是什么量，由使用方按自己的寄存器表解释。
 */
typedef struct
{
    uint8_t  addr;              /* 从站地址 1~247，247 是广播，日常读写不用 */
    uint8_t  fc;                /* 功能码，目前只支持 03/04 */
    uint16_t reg;               /* 起始寄存器地址 */
    uint16_t cnt;               /* 寄存器数量，应答数据字节数 = 2*cnt */

    uint16_t poll_ms;           /* 正常轮询周期，按"开始到开始"算 */
    uint16_t tx_timeout_ms;     /* 请求发送完成超时 */
    uint16_t gap_ms;            /* 帧内字节间隔超时 */
    uint16_t resp_timeout_ms;   /* 发送完成后的绝对响应超时 */

    uint16_t fail_backoff;      /* 连续失败多少次进入退避 */
    uint16_t backoff_ms;        /* 退避期间的重试周期 */
} Mbm_Slave_t;

#endif /* __MB_MASTER_H */
