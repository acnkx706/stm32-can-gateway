#include "gw_dev.h"
#include "can_gw.h"
#include "sd_log.h"
#include "gw_pt_seed.h"
#include "stm32f4xx_hal.h"

#include <string.h>
#include <stdio.h>

/* 设备描述表已移到 gw_pt_seed.c 的 g_pt_dev_seed[]（P0，2026-11-28）。
 * 为什么搬：D 记录要能被 pt_export.py 导出成 DEV.TXT，常量只留一份。 */

/* 类别 -> 默认能力位图：直接查设备种子表，不再单独维护一份 switch */
static uint8_t Gw_CapsOfClass(uint8_t dev_class)
{
    uint8_t i;

    for (i = 0u; i < g_pt_dev_seed_n; i++)
    {
        if (g_pt_dev_seed[i].type == dev_class)
        {
            return g_pt_dev_seed[i].caps_bits;
        }
    }
    return 0u;
}

#define GW_DESC_N   g_pt_dev_seed_n

/* 设备表本体（见头文件里为什么不用 static） */
GwDev_t g_gwdev[GW_DEV_MAX];
#define s_dev  g_gwdev

/* 速率统计用：每秒采一次上次的计数 */
static uint32_t s_rate_tick;
static uint32_t s_rate_last[GW_DEV_MAX];

/* 查描述表，找不到返回 NULL */
static const PtDevSeed_t *Gw_DescOf(uint8_t type)
{
    uint8_t i;

    for (i = 0u; i < g_pt_dev_seed_n; i++)
    {
        if (g_pt_dev_seed[i].type == type)
        {
            return &g_pt_dev_seed[i];
        }
    }
    return NULL;
}

/* 按 CAN ID 找描述表项 */
static const PtDevSeed_t *Gw_DescOfId(uint16_t id)
{
    uint8_t i;

    for (i = 0u; i < g_pt_dev_seed_n; i++)
    {
        /* 2026-11-30 加：ToF 不在这条 CAN 总线上，ID 段是占位值，
         * 不能让任何一帧 CAN 被认成它 */
        if (g_pt_dev_seed[i].id_lo == GW_DEV_NO_CAN_ID)
        {
            continue;
        }

        if ((id >= g_pt_dev_seed[i].id_lo) && (id <= g_pt_dev_seed[i].id_hi))
        {
            return &g_pt_dev_seed[i];
        }
    }
    return NULL;
}

/* 在表里找该类型的槽位；没有就占一个空槽（顺序 = 第一次出现的顺序） */
/* 2026-11-28 改：先按 ID 段找槽，再按类型找
 *
 * 做什么
 *   收到一帧先看哪个槽的 ID 段包含它；没有就占空槽；
 *   空槽也没有，才退回按类型找，而且只认已经离线的槽。
 *
 * 为什么
 *   原来第一步就按 type 找。type 是设备类别，不是设备本身，
 *   所以第二台同类设备永远抢不到自己的槽，两台的帧会合到一行里。
 *
 * 影响什么
 *   同一台设备换 ID 段时，若还有空槽会多占一格，旧槽 2 秒后自己清掉。
 *
 * 怎么验证
 *   总线上同时有两台类别 2 的设备，g_gwdev 里应各占一格、id 段不同。
 */
static GwDev_t *Gw_SlotFor(uint8_t type, const PtDevSeed_t *desc, uint16_t frame_id)
{
    uint8_t i;

    /* ① ID 段包含这一帧：它是这台设备的槽 */
    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        if ((s_dev[i].used != 0u) &&
            (s_dev[i].id_lo <= frame_id) && (frame_id <= s_dev[i].id_hi))
        {
            return &s_dev[i];
        }
    }

    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        if (s_dev[i].used == 0u)
        {
            memset(&s_dev[i], 0, sizeof(GwDev_t));
            s_dev[i].used      = 1u;
            s_dev[i].type      = type;
            s_dev[i].state     = GW_DEV_ONLINE;
            s_dev[i].id_lo     = desc->id_lo;
            s_dev[i].id_hi     = desc->id_hi;
            s_dev[i].caps_bits = desc->caps_bits;
            (void)strncpy(s_dev[i].name, desc->name, sizeof(s_dev[i].name) - 1u);
            return &s_dev[i];
        }
    }

    /* ③ 表满了：只复用已经离线的同类槽，不挤在线设备 */
    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        if ((s_dev[i].used != 0u) && (s_dev[i].type == type) &&
            (s_dev[i].state != GW_DEV_ONLINE))
        {
            s_dev[i].id_lo = desc->id_lo;
            s_dev[i].id_hi = desc->id_hi;
            s_dev[i].state = GW_DEV_ONLINE;
            return &s_dev[i];
        }
    }

    return NULL;                   /* 表满了：多出来的设备不显示，不报错 */
}

/*==============================================================================
 *  登记一台"不认识"的设备
 *
 *  做什么
 *    在总线上看到某个陌生 ID 段在发数据时，占一个槽位，名字写成 "UNK@xxx"。
 *
 *  为什么必须登记
 *    改之前 Gw_DescOfId() 返回 NULL 就直接 return，等于"陌生人在敲门当没听见"。
 *    现场插一台第三方设备，屏幕上一个字都不会变，人会以为是网关坏了。
 *    现在至少能看见"有个东西在用 ID 0x7A1 说话"。
 *
 *  影响什么
 *    每台陌生设备占一个槽位（共 GW_DEV_MAX 个），不影响已知设备。
 *============================================================================*/
static GwDev_t *Gw_SlotForUnknown(uint16_t id)
{
    uint8_t i;

    /* 2026-11-28 改：不再限定"必须是 UNKNOWN 类型的槽"
     *
     * 为什么
     *   一台表外设备先发 0x090 自述，槽的类型会被写成它自报的类别（比如节点），
     *   之后它的数据帧走不到 Gw_SlotFor，只能走这里；限定 UNKNOWN 类型的话
     *   匹配不上，会再建一个同 ID 段的新槽 —— 界面上同一台设备出现两行。
     *
     * 影响什么
     *   表外设备的数据帧会并回它自述时那一格；已在下表里的设备不受影响，
     *   因为它们的 ID 在进入本函数之前就被 Gw_DescOfId 认走了。 */
    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        if ((s_dev[i].used != 0u) &&
            (id >= s_dev[i].id_lo) && (id <= s_dev[i].id_hi))
        {
            return &s_dev[i];      /* 这台设备之前见过 */
        }
    }

    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        if (s_dev[i].used == 0u)
        {
            memset(&s_dev[i], 0, sizeof(GwDev_t));
            s_dev[i].used      = 1u;
            s_dev[i].type      = GW_DEV_TYPE_UNKNOWN;
            s_dev[i].state     = GW_DEV_ONLINE;
            s_dev[i].id_lo     = id;
            s_dev[i].id_hi     = id;      /* 先按单 ID 记，DEVINFO 来了再改 */
            s_dev[i].caps_bits = 0u;
            (void)snprintf(s_dev[i].name, sizeof(s_dev[i].name), "UNK@%03X",
                           (unsigned)id);
            return &s_dev[i];
        }
    }

    return NULL;
}

void GwDev_Init(void)
{
    memset(s_dev, 0, sizeof(s_dev));
    memset(s_rate_last, 0, sizeof(s_rate_last));
    s_rate_tick = HAL_GetTick();
}

/*==============================================================================
 *  收到一帧：认出是哪台设备，给它打一次点
 *
 *  做了什么
 *    按 ID 段查描述表，找到（或占用）槽位，更新"最后收帧时刻"和帧计数；
 *    如果它之前是"刚断"状态，重新拉回在线。
 *
 *  为什么这里不做数据解析
 *    解析是 can_gw.c 的事，这里只回答"谁还活着"。
 *    把两件事混在一起，就等于设备表又耦合回记录仪的字段了。
 *============================================================================*/
void GwDev_OnFrame(uint16_t id)
{
    const PtDevSeed_t *desc;
    GwDev_t           *d;

    /* 设备自描述帧自己处理，不当成数据帧 */
    if (id == GW_DEVINFO_ID)
    {
        return;                    /* 真正的解析在 GwDev_OnDevInfo，由上层分开调 */
    }

    desc = Gw_DescOfId(id);
    if (desc == NULL)
    {
        /* 2026-11-27 改：陌生 ID 不再静默丢弃，登记成 UNKNOWN。
         * 为什么：现场插一台第三方设备，原来的行为是屏幕毫无反应，
         *   人根本分不清"它没发数据"和"网关不认识它"。 */
        d = Gw_SlotForUnknown(id);
        if (d == NULL)
        {
            return;                /* 表满了，真的没地方了 */
        }
        /* 落到下面统一打点 */
    }
    else
    {
        d = Gw_SlotFor(desc->type, desc, id);
        if (d == NULL)
        {
            return;
        }
    }

    d->last_tick = HAL_GetTick();
    d->frame_cnt++;

    /* 刚断的设备又说话了：拉回在线，并把"变灰"清掉 */
    if (d->state != GW_DEV_ONLINE)
    {
        d->state = GW_DEV_ONLINE;
        s_rate_last[d - s_dev] = d->unit_cnt;
    }
}

/*==============================================================================
 *  收到设备自描述帧（0x090）：按设备自己的说法登记
 *
 *  做什么
 *    解析 DEVINFO 的 8 个字节，找到对应槽位（优先复用已经登记过的），
 *    把 name / caps / id 段全部改成设备自报的值，然后回一帧 ACK。
 *
 *  为什么向"设备自报"让步
 *    硬编码表是"网关以为它是谁"，DEVINFO 是"它自己说它是谁"。
 *    以后加第三、第四台设备，只要它发这一帧，网关一行代码都不用改 ——
 *    这正是 CANopen 用对象 0x1000 的思路，只是压成了一帧。
 *
 *  影响什么
 *    只改设备表，不碰数据路径。表满了就忽略，不覆盖已知设备。
 *
 *  怎么验证
 *    g_gwdev 里被登记的那一槽 has_info=1，name 与设备自报的类别一致；
 *    设备侧收到 0x091（MAGIC=0xA5）后会停止密集重发。
 *============================================================================*/
void GwDev_OnDevInfo(const uint8_t *d, uint8_t dlc)
{
    uint8_t            cls;
    uint16_t           id_lo;
    uint16_t           id_hi;
    uint8_t            caps;
    uint8_t            i;
    const PtDevSeed_t *desc;
    GwDev_t           *slot = NULL;
    uint8_t            ack[8];

    if ((d == NULL) || (dlc < 8u))
    {
        return;
    }

    cls   = d[0];
    id_lo = (uint16_t)((uint16_t)d[2] | ((uint16_t)(d[3] & 0x07u) << 8));
    id_hi = (uint16_t)((uint16_t)d[4] | ((uint16_t)(d[5] & 0x07u) << 8));
    caps  = d[6];

    if (id_lo > id_hi)                 /* 容错：上界写反了就换回来 */
    {
        uint16_t t = id_lo;
        id_lo = id_hi;
        id_hi = t;
    }
    if (caps == 0u)                    /* 设备偷懒没填能力：按类别给默认 */
    {
        caps = Gw_CapsOfClass(cls);
    }

    desc = Gw_DescOf(cls);             /* 已知类别才有描述 */

    /* ① 先找 ID 段有重叠的槽（可能刚被数据帧登记成老设备或 UNKNOWN） */
    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        if ((s_dev[i].used != 0u) &&
            (s_dev[i].id_lo <= id_hi) && (id_lo <= s_dev[i].id_hi))
        {
            slot = &s_dev[i];
            break;
        }
    }

    /* ② 没有重叠就找同类别的槽（设备改过 ID 段的情形）
     *
     * 2026-11-28 加：只认已经离线的槽。
     * 为什么：槽还在线说明那台设备自己还在说话，这时来的就是第二台同类设备，
     * 得给它新槽；不加这个条件，第二台会把第一台挤掉，界面上只剩一行。
     * 影响什么：设备在线时换 ID 段会短暂多出一行，旧槽 2 秒后自己清掉。 */
    if ((slot == NULL) && (desc != NULL))
    {
        for (i = 0u; i < GW_DEV_MAX; i++)
        {
            if ((s_dev[i].used != 0u) && (s_dev[i].type == desc->type) &&
                (s_dev[i].state != GW_DEV_ONLINE))
            {
                slot = &s_dev[i];
                break;
            }
        }
    }

    /* ③ 还没有就占一个空槽，优先占 UNKNOWN 的（陌生升级成已知） */
    if (slot == NULL)
    {
        for (i = 0u; i < GW_DEV_MAX; i++)
        {
            if ((s_dev[i].used != 0u) && (s_dev[i].type == GW_DEV_TYPE_UNKNOWN))
            {
                slot = &s_dev[i];
                break;
            }
        }
    }
    if (slot == NULL)
    {
        for (i = 0u; i < GW_DEV_MAX; i++)
        {
            if (s_dev[i].used == 0u)
            {
                slot = &s_dev[i];
                break;
            }
        }
    }
    if (slot == NULL)
    {
        return;                        /* 表满：宁可忽略新设备，不挤掉已知的 */
    }

    /* 登记设备自报的信息 */
    slot->used      = 1u;
    slot->type      = (desc != NULL) ? desc->type : GW_DEV_TYPE_UNKNOWN;
    slot->dev_class = cls;
    slot->id_lo     = id_lo;
    slot->id_hi     = id_hi;
    slot->caps_bits = caps;
    slot->has_info  = 1u;
    slot->state     = GW_DEV_ONLINE;
    slot->last_tick = HAL_GetTick();

    if (desc != NULL)
    {
        (void)strncpy(slot->name, desc->name, sizeof(slot->name) - 1u);
        slot->name[sizeof(slot->name) - 1u] = '\0';
    }
    else
    {
        /* 不认识的类别：至少把类别号显示出来，别假装认识 */
        (void)snprintf(slot->name, sizeof(slot->name), "CLS%u", (unsigned)cls);
    }

    /* 回 ACK：设备收到就会停止密集重发，改 60 秒心跳
     *
     * 2026-11-27 加：把设备自己的 ID 段下界一起带回去。
     * 为什么：只带类别的话，同类两台设备会互相认领对方的确认，
     * 后上电的那台会误以为已经登记，直接跳过密集阶段。
     * 设备侧回比 d[3]/d[4] 和本机 id_lo，不同就不算确认。 */
    (void)memset(ack, 0, sizeof(ack));
    ack[0] = GW_DEVINFO_MAGIC;
    ack[1] = cls;
    ack[2] = 60u;                      /* 建议心跳周期（秒） */
    ack[3] = (uint8_t)(id_lo & 0xFFu); /* 回带 ID 段下界，低 8 位 */
    ack[4] = (uint8_t)((id_lo >> 8) & 0x07u);
    (void)CanGw_SendStd(GW_DEVINFO_ACK_ID, ack, 8u);
}

/*==============================================================================
 *  登记 / 刷新一台 ToF（2026-11-30 加，task-23 第三步）
 *
 *  做了什么
 *    按设备类别在表里找 TOF 的槽；没有就占一个空槽，
 *    名字与能力取种子里 GW_DEV_TYPE_TOF 那一行，
 *    然后刷新在线时刻、帧数、采样数、最新距离。
 *
 *  为什么不用 GwDev_OnFrame
 *    那个口是按 CAN ID 段认设备的，ToF 挂在 USART3 上，没有 CAN ID。
 *    硬塞一个假 ID，陌生设备那条判断也会跟着乱。
 *
 *  影响什么
 *    多占一个槽位（共 GW_DEV_MAX 个）。模块掉线 1.5 秒后变 LST，
 *    再过 2 秒槽位被 GwDev_Poll 清掉；模块回来会重新占一格。
 *
 *  怎么验证
 *    TCP 发 DEV：多出一行 TOF-1，末段 mm= 是实时距离。
 *    拔掉模块 1.5 秒后该行变 LST，再过 2 秒变 EMPTY。
 *============================================================================*/

void GwDev_OnTof(uint16_t dist_mm)
{
    const PtDevSeed_t *desc;
    GwDev_t *d = NULL;
    uint32_t now = HAL_GetTick();
    uint8_t  i;

    desc = Gw_DescOf(GW_DEV_TYPE_TOF);

    /* ① 已经有 TOF 的槽：直接刷 */
    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        if ((s_dev[i].used != 0u) && (s_dev[i].type == GW_DEV_TYPE_TOF))
        {
            d = &s_dev[i];
            break;
        }
    }

    /* ② 没有：占一个空槽，名字和能力从种子里取 */
    if (d == NULL)
    {
        for (i = 0u; i < GW_DEV_MAX; i++)
        {
            if (s_dev[i].used == 0u)
            {
                d = &s_dev[i];
                break;
            }
        }

        if ((d == NULL) || (desc == NULL))
        {
            return;                 /* 表满或种子里没这一行：不显示，不报错 */
        }

        (void)memset(d, 0, sizeof(GwDev_t));
        d->used      = 1u;
        d->type      = GW_DEV_TYPE_TOF;
        d->dev_class = GW_DEV_TYPE_TOF;
        d->id_lo     = (uint16_t)GW_DEV_NO_CAN_ID;
        d->id_hi     = (uint16_t)GW_DEV_NO_CAN_ID;
        d->caps_bits = desc->caps_bits;
        (void)strncpy(d->name, desc->name, sizeof(d->name) - 1u);
    }

    d->state     = GW_DEV_ONLINE;
    d->last_tick = now;
    d->frame_cnt++;
    d->unit_cnt++;
    d->value     = dist_mm;
    d->val_cap   = GW_CAP_DIST;      /* 2026-11-30 加：告诉界面这个数是距离 */
}
/*==============================================================================
 *  能力位图 → 一句短文字
 *
 *  做什么
 *    把 GW_CAP_xxx 拼成 "T/H/P/ACC/GYRO/LUX/DIST/VBAT" 这样的串。
 *
 *  为什么用缩写
 *    240 像素宽的屏，"TEMP/HUMI/PRESS/ACCEL/GYRO/LIGHT/DIST/VBAT" 一行放不下。
 *
 *  为什么用双缓冲
 *    界面可能在同一轮里要显示两台设备的文字。只用一个 static 缓冲的话，
 *    第二次调用会把第一次的结果覆盖掉（如果调用方保存了指针就会显示错）。
 *============================================================================*/
const char *GwDev_CapsText(uint8_t caps_bits)
{
    /* 2026-11-27 修：26 太小装不下 8 项全开时的
     * "T/H/P/ACC/GYRO/LUX/DIST/VBAT"（27 字符），最后一项会被截掉。 */
    static char s_buf[2][36];
    static uint8_t s_turn;
    char *b;
    uint8_t n = 0u;

    b = s_buf[s_turn & 1u];
    s_turn++;

    if (caps_bits == 0u)
    {
        (void)strcpy(b, "-");
        return b;
    }

#define GW_PUT_CAP(bit, txt)                                  \
    do {                                                      \
        if ((caps_bits & (bit)) != 0u)                        \
        {                                                     \
            if (n != 0u) { b[n++] = '/'; }                    \
            (void)strcpy(&b[n], (txt));                       \
            n += (uint8_t)(sizeof(txt) - 1u);                 \
            if (n >= 32u) { break; }                          \
        }                                                     \
    } while (0)

    GW_PUT_CAP(GW_CAP_TEMP,  "T");
    GW_PUT_CAP(GW_CAP_HUMI,  "H");
    GW_PUT_CAP(GW_CAP_PRESS, "P");
    GW_PUT_CAP(GW_CAP_ACCEL, "ACC");
    GW_PUT_CAP(GW_CAP_GYRO,  "GYRO");
    GW_PUT_CAP(GW_CAP_LIGHT, "LUX");
    GW_PUT_CAP(GW_CAP_DIST,  "DIST");
    GW_PUT_CAP(GW_CAP_VBAT,  "VBAT");

#undef GW_PUT_CAP

    if (n == 0u)
    {
        (void)strcpy(b, "?");
    }
    b[n] = '\0';
    return b;
}

/*==============================================================================
 *  设备主值 → 一句短文字（2026-11-30 加）
 *
 *  做什么
 *    按 val_cap（能力位）决定单位和格式，把 GwDev_t.value 转成屏上一行字。
 *    DIST=mm/m、TEMP=0.1℃、HUMI=0.1%RH、PRESS=Pa→hPa、VBAT=mV→V、LIGHT=lux。
 *
 *  为什么按能力位而不是设备名
 *    用户要求"别的 Modbus 模块也好，CAN 模块接上来也能显示它的数据"。
 *    设备名是身份，能力位才说明"这个数是什么"；界面不需要认识具体设备。
 *
 *  影响什么
 *    双缓冲 static（照抄 GwDev_CapsText），同一轮显示多台设备不会互相覆盖。
 *    val_cap=0 / ACCEL / GYRO 返回空串，调用方原样显示计数。
 *    小数用整数拆（LV_SPRINTF_USE_FLOAT=0，不许 %f）。
 *
 *  怎么验证
 *    ToF 在线时 DEV 的 mm= 与屏幕第三行一致；拔掉模块后第三行不再显示旧距离。
 *============================================================================*/
const char *GwDev_ValueText(const GwDev_t *d)
{
    static char s_buf[2][24];
    static uint8_t s_turn;
    char *b;

    b = s_buf[s_turn & 1u];
    s_turn++;
    b[0] = '\0';

    if ((d == NULL) || (d->val_cap == 0u))
    {
        return b;
    }

    switch (d->val_cap)
    {
    case GW_CAP_DIST:
        if (d->value < 1000u)
        {
            (void)snprintf(b, sizeof(s_buf[0]), "%u mm", (unsigned)d->value);
        }
        else
        {
            (void)snprintf(b, sizeof(s_buf[0]), "%u.%02u m",
                           (unsigned)(d->value / 1000u),
                           (unsigned)((d->value % 1000u) / 10u));
        }
        break;

    case GW_CAP_TEMP:
        (void)snprintf(b, sizeof(s_buf[0]), "%u.%u C",
                       (unsigned)(d->value / 10u),
                       (unsigned)(d->value % 10u));
        break;

    case GW_CAP_HUMI:
        (void)snprintf(b, sizeof(s_buf[0]), "%u.%u %%",
                       (unsigned)(d->value / 10u),
                       (unsigned)(d->value % 10u));
        break;

    case GW_CAP_PRESS:
        (void)snprintf(b, sizeof(s_buf[0]), "%u hPa",
                       (unsigned)(d->value / 100u));
        break;

    case GW_CAP_VBAT:
        (void)snprintf(b, sizeof(s_buf[0]), "%u.%02u V",
                       (unsigned)(d->value / 1000u),
                       (unsigned)((d->value % 1000u) / 10u));
        break;

    case GW_CAP_LIGHT:
        (void)snprintf(b, sizeof(s_buf[0]), "%u lx", (unsigned)d->value);
        break;

    default:
        /* GW_CAP_ACCEL / GW_CAP_GYRO：没有单一主值，留空 */
        break;
    }

    return b;
}

/*==============================================================================
 *  主循环轮询：判在线/离线、算速率、同步"记录了多少"
 *
 *  做了什么
 *    1) 在线设备超时 → 变"刚断"并记下时刻
 *    2) "刚断"超过 2 秒 → 清空槽位（界面就不画它了）
 *    3) 每秒算一次每台设备的速率
 *    4) 记录仪的 unit_cnt 跟 g_sdlog.row_ok 走（那是"攒成多少行"的真值）
 *
 *  为什么记录仪的计数取 g_sdlog 而不是自己数帧
 *    一行要五帧齐才算，帧计数除 5 会在丢帧时算错。
 *    sd_log 那边已经在 0x105 到达时做了"五帧各一次"的判定，直接用它的结果最准。
 *============================================================================*/
void GwDev_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t  i;

    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        GwDev_t *d = &s_dev[i];

        if (d->used == 0u)
        {
            continue;
        }

        /* 记录仪的行数跟 sd_log 走，那是真值 */
        if (d->type == GW_DEV_TYPE_RECORDER)
        {
            d->unit_cnt = g_sdlog.row_ok;
        }

        if (d->state == GW_DEV_ONLINE)
        {
            if ((now - d->last_tick) > GW_DEV_TIMEOUT_MS)
            {
                d->state     = GW_DEV_LOST;
                d->lost_tick = now;
                d->rate_x10  = 0u;   /* 断了就别再显示旧速率 */
            }
        }
        else /* GW_DEV_LOST */
        {
            if ((now - d->lost_tick) > GW_DEV_LOST_MS)
            {
                memset(d, 0, sizeof(GwDev_t));   /* 槽位腾出来 */
            }
        }
    }

    /* 每秒更新一次速率：这段时间新增了多少个单位 */
    if ((now - s_rate_tick) >= 1000u)
    {
        s_rate_tick = now;

        for (i = 0u; i < GW_DEV_MAX; i++)
        {
            GwDev_t *d = &s_dev[i];

            if ((d->used == 0u) || (d->state != GW_DEV_ONLINE))
            {
                s_rate_last[i] = (d->used != 0u) ? d->unit_cnt : 0u;
                continue;
            }

            /* 节点自己数帧，记录仪用行数（上面已经同步过） */
            if (d->type == GW_DEV_TYPE_NODE)
            {
                d->unit_cnt = d->frame_cnt;
            }

            if (d->unit_cnt >= s_rate_last[i])
            {
                d->rate_x10 = (d->unit_cnt - s_rate_last[i]) * 10u;
            }
            else
            {
                d->rate_x10 = 0u;    /* 计数倒退（复位了），这秒不显示速率 */
            }
            s_rate_last[i] = d->unit_cnt;
        }
    }
}

uint8_t GwDev_Count(void)
{
    uint8_t i;
    uint8_t n = 0u;

    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        if (s_dev[i].used != 0u)
        {
            n++;
        }
    }
    return n;
}

uint8_t GwDev_OnlineCount(void)
{
    uint8_t i;
    uint8_t n = 0u;

    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        if ((s_dev[i].used != 0u) && (s_dev[i].state == GW_DEV_ONLINE))
        {
            n++;
        }
    }
    return n;
}

const GwDev_t *GwDev_Get(uint8_t idx)
{
    if (idx >= GW_DEV_MAX)
    {
        return NULL;
    }
    return &s_dev[idx];
}

const char *GwDev_Name(uint8_t type)
{
    const PtDevSeed_t *d = Gw_DescOf(type);

    return (d != NULL) ? d->name : "?";
}

const char *GwDev_Caps(uint8_t type)
{
    const PtDevSeed_t *d = Gw_DescOf(type);

    return (d != NULL) ? d->caps : "";
}

const char *GwDev_Unit(uint8_t type)
{
    const PtDevSeed_t *d = Gw_DescOf(type);

    return (d != NULL) ? d->unit : "";
}
