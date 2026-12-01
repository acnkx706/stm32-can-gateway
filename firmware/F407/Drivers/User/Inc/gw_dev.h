#ifndef __GW_DEV_H
#define __GW_DEV_H

#include <stdint.h>

/*==============================================================================
 *  网关的「设备表」——网关接入了谁、它能不能记录、记录了多少
 *
 *  做了什么
 *    维护一张最多 GW_DEV_MAX 个槽位的表，每台挂在 CAN 上的设备占一格。
 *    收到帧就按 ID 段认出是哪台设备，记下"最后收帧时刻"和"收了多少"；
 *    主循环里定期判断在线/离线，界面上只是把这张表画出来。
 *
 *  为什么网关必须有自己的设备表
 *    改造前网关的数据结构直接叫 temp_ds / humi / press —— 那是记录仪的字段名，
 *    等于网关只是"记录仪的数据借住的地方"，看不出它自己是个网关。
 *    有了这张表，网关认识的是"设备 / 通道 / 计数"，而"温度叫什么"这种知识
 *    属于设备描述，不属于网关。以后接第二类设备只需要在描述表里加一行。
 *
 *  影响什么
 *    收帧路径上多一次 ID 比较和几个赋值（放主循环，不是中断）；
 *    不碰 sd_log 的攒行逻辑，也不碰 uplink，所以那两条已验证的路径不受影响。
 *
 *  怎么验证
 *    两台设备都在线时 GwDev_OnlineCount() == 2；
 *    拔掉节点的线，1.5 秒后它变 GW_DEV_LOST（界面变灰），再 2 秒槽位清空。
 *============================================================================*/

/* 设备类型：只用来查描述表，不参与数据解析 */
#define GW_DEV_TYPE_NONE      0u
#define GW_DEV_TYPE_RECORDER  1u   /* 记录仪（板 #1）：0x101 ~ 0x105 */
#define GW_DEV_TYPE_NODE      2u   /* F103 传感器节点（板 #2）：0x1A1 ~ 0x1B2 */
#define GW_DEV_TYPE_UNKNOWN   0xFFu/* 在总线上说话、但不认识它是谁 */

/* 2026-11-30 加：ToF 激光测距模组（USART3 Modbus RTU 主站读过来的第三方设备）。
 * 它不在 CAN 总线上，所以 id_lo/id_hi 用 GW_DEV_NO_CAN_ID 占位，
 * Gw_DescOfId 会跳过这一行，任何 CAN 帧都不会被认成它。 */
#define GW_DEV_TYPE_TOF       3u
#define GW_DEV_NO_CAN_ID      0x7FFFu

/* 2026-11-27 加：设备自描述帧（帧格式见 docs/03-协议-Modbus与点表.md）
 * 为什么要有：原来的做法是网关里写死 ID 段，加一台设备就得重编译烧录。
 *   CANopen 用的是"设备自己带描述、主站去读"（对象 0x1000/0x1018），这里取它的思想，
 *   但压成一个 8 字节单帧，不做 SDO 分段，也不做 LSS 动态分配（对 2~3 台设备过重）。 */
#define GW_DEVINFO_ID         0x090u
#define GW_DEVINFO_ACK_ID     0x091u
#define GW_DEVINFO_MAGIC      0xA5u   /* ACK 首字节，防止把别的东西当真 */

/* 能力位图（DEVINFO 的 byte6） */
#define GW_CAP_TEMP       0x01u
#define GW_CAP_HUMI       0x02u
#define GW_CAP_PRESS      0x04u
#define GW_CAP_ACCEL      0x08u
#define GW_CAP_GYRO       0x10u
#define GW_CAP_LIGHT      0x20u
#define GW_CAP_DIST       0x40u
#define GW_CAP_VBAT       0x80u

/* 槽位状态 */
#define GW_DEV_EMPTY   0u          /* 空 */
#define GW_DEV_ONLINE  1u          /* 在线 */
#define GW_DEV_LOST    2u          /* 刚断：先变灰，GW_DEV_LOST_MS 之后才清空 */

/* 最多同时跟踪几台设备。
 * 2026-11-27 从 2 改成 4：现在陌生设备也会登记（UNKNOWN），
 * 只有 2 个槽的话，一台不认识的东西就可能把正常设备挤掉。
 * 界面 240x240 只画得下 2 张卡，多出来的先在表里待着、暂不显示。 */
#define GW_DEV_MAX         4u

/* 多久没收到该设备的帧就判离线。
 * 记录仪 10 行/秒、节点 1~2 次/秒，1.5 秒对两者都够宽松 */
#define GW_DEV_TIMEOUT_MS  1500u

/* 判离线后变灰保留多久再清空槽位。
 * 为什么要留一会儿：直接消失看不出"它刚才还在、是被拔了"，容易当成界面抽风 */
#define GW_DEV_LOST_MS     2000u

typedef struct
{
    uint8_t  used;         /* 1 = 这个槽位被某台设备占用 */
    uint8_t  type;         /* GW_DEV_TYPE_xxx，不认识的就是 UNKNOWN */
    uint8_t  state;        /* GW_DEV_ONLINE / GW_DEV_LOST */
    uint8_t  dev_class;    /* DEVINFO 里带来的类别 */
    uint16_t id_lo;        /* 该设备的 CAN ID 下界（含） */
    uint16_t id_hi;        /* 上界（含） */
    uint32_t last_tick;    /* 最后一次收到它帧的时刻 */
    uint32_t lost_tick;    /* 被判离线的那一刻 */
    uint32_t frame_cnt;    /* 累计收到多少帧 */
    uint32_t unit_cnt;     /* 记录仪 = 攒成多少行；节点 = 多少次采样 */
    uint32_t rate_x10;     /* 最近一秒的速率 x10（10.0/s 存成 100） */

    /* 2026-11-27 加：下面这三项来自 DEVINFO，或者由 ID 段兜底生成。
     * 为什么名字要存成字符串而不是查表：陌生设备的名字是"UNK@7A1"这种
     * 运行时才知道的东西，查表查不出来。 */
    uint8_t  caps_bits;    /* 能力位图，GW_CAP_xxx */
    uint8_t  has_info;     /* 1 = 收到过 DEVINFO，名字/能力以设备自报为准 */
    char     name[12];     /* 显示用名字 */

    /* 2026-11-30 加：第三方设备的最新读数。
     * · ToF 存实时距离（mm）；CAN 设备不用这个字段，恒为 0
     * · 为什么不再开一张"值表"：屏幕和设备表本来就按槽位画，多一张表就多一处对不齐 */
    uint16_t value;
    uint8_t  val_cap;      /* 2026-11-30 加：value 是哪一位能力（GW_CAP_xxx），0 = 没有值 */
} GwDev_t;

/* 设备表本体，故意不用 static：
 * 本板没有板载串口，界面又是给现场看的，调试时只能用 ST-Link 热插拔读 RAM。
 * 读法：从 map 取 g_gwdev 地址，-r8 <addr> 0x60 就是两个槽位。 */
extern GwDev_t g_gwdev[GW_DEV_MAX];

/* 上电清空整张表 */
void GwDev_Init(void);

/* 每收到一帧 CAN 调一次（主循环里，不是中断）：认设备、打点 */
void GwDev_OnFrame(uint16_t id);

/* 收到 0x090 DEVINFO 时调（由 GwDev_OnFrame 内部转发，外部不用直接调） */
void GwDev_OnDevInfo(const uint8_t *d, uint8_t dlc);

/* 2026-11-30 加：ToF 采到一次距离时调（由 tof.c 在 CRC 通过之后调）
 * 为什么单独开一个口：GwDev_OnFrame 是按 CAN ID 段认设备的，ToF 没有 CAN ID。
 * 第一次调用会占用一个空槽，名字/能力取种子里 GW_DEV_TYPE_TOF 那一行。 */
void GwDev_OnTof(uint16_t dist_mm);

/* 把能力位图转成一句短文字，返回静态字符串。
 * 位图最大 8 个词，屏上放不下全称，所以用 T/H/P/ACC/GYRO/LUX/DIST/VBAT 这种缩写。 */
const char *GwDev_CapsText(uint8_t caps_bits);

/* 2026-11-30 加：把 value 按能力位格式化成一句短文字，单位由能力位决定。
 * 返回静态缓冲指针，调用方不许保存；没有主值时返回空串。
 * 换一种设备只要它自报能力位，界面不用改 —— 这是本次唯一的"格式规矩"。 */
const char *GwDev_ValueText(const GwDev_t *d);

/* 主循环调用：判在线/离线、算速率、同步计数 */
void GwDev_Poll(void);

/* 非空槽位数（含刚断的），界面按这个决定画几张卡 */
uint8_t GwDev_Count(void);

/* 在线槽位数（不含刚断的） */
uint8_t GwDev_OnlineCount(void);

/* 取槽位，越界返回 NULL */
const GwDev_t *GwDev_Get(uint8_t idx);

/* 描述表查询：名字 / 它能记录什么 / 计数单位 */
const char *GwDev_Name(uint8_t type);
const char *GwDev_Caps(uint8_t type);
const char *GwDev_Unit(uint8_t type);

#endif /* __GW_DEV_H */
