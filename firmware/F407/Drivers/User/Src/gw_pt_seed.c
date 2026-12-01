#include "gw_pt_seed.h"

#include "can_gw.h"
#include "sd_log.h"
#include "modbus_tcp.h"
#include "gw_dev.h"

#include <stddef.h>

/*==============================================================================
 *  点表种子表本体
 *
 *  做了什么
 *    四张表把原来散在 sd_log.c / can_gw.c / modbus_tcp.c / gw_dev.c 里的
 *    “ID - 字节 - 字段 - 出口”关系集中到这里，全部 const，落 .rodata。
 *
 *  为什么集中到一处
 *    P0 的目标是让 PC 能从同一份常量生成 DEV.TXT，而不是手写一份去猜。
 *    四份硬编码各写各的，就会出现“代码改了、文档没改”的漂移。
 *
 *  影响什么
 *    只读数据，不占 RAM。四个业务文件按表执行，值、顺序、字节与改前相同。
 *============================================================================*/

/* ---- 设备：来源 gw_dev.c s_desc[]（2026-11-28 前的硬编码） ---------- */
const PtDevSeed_t g_pt_dev_seed[] =
{
    { GW_DEV_TYPE_RECORDER, 0x101u, 0x105u, "RECORDER", "T/H/P IMU LIGHT",
      "rows", (uint8_t)(GW_CAP_TEMP | GW_CAP_HUMI | GW_CAP_PRESS |
                        GW_CAP_ACCEL | GW_CAP_GYRO | GW_CAP_LIGHT |
                        GW_CAP_DIST | GW_CAP_VBAT), 100u },

    /* ID 段含心跳 0x1A1：节点只发心跳、传感器没接时也要能认出来（2026-11-27 修） */
    { GW_DEV_TYPE_NODE,     0x1A1u, 0x1B2u, "NODE-2", "BEAM/IR PROXIMITY",
      "samples", (uint8_t)GW_CAP_DIST, 300u },

    /* 2026-11-30 加：ToF 激光测距模组（task-23 第三步）
     * · 它不在 CAN 总线上，ID 段用 GW_DEV_NO_CAN_ID 占位，Gw_DescOfId 会跳过
     * · hz_x10 填 250：状态机按 40 ms 一轮轮询，就是 25.0 Hz
     * · 能力位给 GW_CAP_DIST，屏幕的 CapsText 会显示 DIST */
    { GW_DEV_TYPE_TOF,     GW_DEV_NO_CAN_ID, GW_DEV_NO_CAN_ID, "TOF-1", "LASER DIST",
      "samples", (uint8_t)GW_CAP_DIST, 250u },
};
const uint8_t g_pt_dev_seed_n = (uint8_t)(sizeof(g_pt_dev_seed) / sizeof(g_pt_dev_seed[0]));

/* ---- 通道：来源 sd_log.c 五个 case 与 can_gw.c 解码分支 ------------
 *  顺序按 CAN ID 升序、帧内偏移升序；同一帧的通道必须连续。
 *  cap 为 0 的是元数据（status / proto_ver / seq / rtc / tick），不进能力集合。
 *  sd_mul：只有 press 是 10，对应 sd_log.c 原来那句 press10 = raw * 10u。
 */
const PtChSeed_t g_pt_ch[] =
{
    /* 0x101 遥测：温度 / 湿度 / 气压，小端 */
    { "temp_ds",   "0.01C",   "温度",      0x101u,
      offsetof(CanGwData_t, temp_x100), offsetof(SdRow_t, temp_ds),
      1, 1, 0, 1, 0u, PT_ET_I16, PT_SDT_I16, GW_CAP_TEMP,  GW_DEV_TYPE_RECORDER },
    { "humi",      "0.1%RH",  "湿度",      0x101u,
      offsetof(CanGwData_t, humi_x10),  offsetof(SdRow_t, humi),
      1, 1, 0, 1, 2u, PT_ET_U16, PT_SDT_U16, GW_CAP_HUMI,  GW_DEV_TYPE_RECORDER },
    { "press_pa",  "Pa",      "气压",      0x101u,
      offsetof(CanGwData_t, press_pa),  offsetof(SdRow_t, press10),
      1, 1, 0, 10, 4u, PT_ET_U32, PT_SDT_U32, GW_CAP_PRESS, GW_DEV_TYPE_RECORDER },

    /* 0x102 状态心跳：seq / status / proto_ver / rtc */
    { "seq",       "-",       "帧序号",    0x102u,
      offsetof(CanGwData_t, seq),       offsetof(SdRow_t, seq),
      1, 1, 0, 1, 0u, PT_ET_U16, PT_SDT_U32, 0u,            GW_DEV_TYPE_RECORDER },
    { "status",    "-",       "状态位",    0x102u,
      offsetof(CanGwData_t, status),    PT_SD_OFF_NONE,
      1, 1, 0, 1, 2u, PT_ET_U8,  PT_SDT_U16, 0u,            GW_DEV_TYPE_RECORDER },
    { "proto_ver", "-",       "帧布局版本", 0x102u,
      offsetof(CanGwData_t, proto_ver), PT_SD_OFF_NONE,
      1, 1, 0, 1, 3u, PT_ET_U8,  PT_SDT_U16, 0u,            GW_DEV_TYPE_RECORDER },
    { "rtc",       "s",       "Unix 秒",   0x102u,
      offsetof(CanGwData_t, rtc),       offsetof(SdRow_t, rtc),
      1, 1, 0, 1, 4u, PT_ET_U32, PT_SDT_U32, 0u,            GW_DEV_TYPE_RECORDER },

    /* 0x103 扩展帧：加速度三轴同帧 + 电池 */
    { "ax",        "LSB",     "加速度 X",  0x103u,
      offsetof(CanGwData_t, ax),        offsetof(SdRow_t, ax),
      1, 1, 0, 1, 0u, PT_ET_I16, PT_SDT_I16, GW_CAP_ACCEL, GW_DEV_TYPE_RECORDER },
    { "ay",        "LSB",     "加速度 Y",  0x103u,
      offsetof(CanGwData_t, ay),        offsetof(SdRow_t, ay),
      1, 1, 0, 1, 2u, PT_ET_I16, PT_SDT_I16, GW_CAP_ACCEL, GW_DEV_TYPE_RECORDER },
    { "az",        "LSB",     "加速度 Z",  0x103u,
      offsetof(CanGwData_t, az),        offsetof(SdRow_t, az),
      1, 1, 0, 1, 4u, PT_ET_I16, PT_SDT_I16, GW_CAP_ACCEL, GW_DEV_TYPE_RECORDER },
    { "vbat",      "mV",      "电池电压",  0x103u,
      offsetof(CanGwData_t, vbat_mv),   offsetof(SdRow_t, vbat),
      1, 1, 0, 1, 6u, PT_ET_U16, PT_SDT_U16, GW_CAP_VBAT,  GW_DEV_TYPE_RECORDER },

    /* 0x104 扩展帧：角速度三轴同帧 + 光照 */
    { "gx",        "0.1dps",  "角速度 X",  0x104u,
      offsetof(CanGwData_t, gx),        offsetof(SdRow_t, gx),
      1, 1, 0, 1, 0u, PT_ET_I16, PT_SDT_I16, GW_CAP_GYRO,  GW_DEV_TYPE_RECORDER },
    { "gy",        "0.1dps",  "角速度 Y",  0x104u,
      offsetof(CanGwData_t, gy),        offsetof(SdRow_t, gy),
      1, 1, 0, 1, 2u, PT_ET_I16, PT_SDT_I16, GW_CAP_GYRO,  GW_DEV_TYPE_RECORDER },
    { "gz",        "0.1dps",  "角速度 Z",  0x104u,
      offsetof(CanGwData_t, gz),        offsetof(SdRow_t, gz),
      1, 1, 0, 1, 4u, PT_ET_I16, PT_SDT_I16, GW_CAP_GYRO,  GW_DEV_TYPE_RECORDER },
    { "light",     "ADC",     "光照",      0x104u,
      offsetof(CanGwData_t, light),     offsetof(SdRow_t, light),
      1, 1, 0, 1, 6u, PT_ET_U16, PT_SDT_U16, GW_CAP_LIGHT, GW_DEV_TYPE_RECORDER },

    /* 0x105 行尾帧：芯片温度 / 距离 / 记录仪 tick */
    { "temp_chip", "0.01C",   "芯片温度",  0x105u,
      offsetof(CanGwData_t, temp_chip), offsetof(SdRow_t, temp_chip),
      1, 1, 0, 1, 0u, PT_ET_I16, PT_SDT_I16, GW_CAP_TEMP,  GW_DEV_TYPE_RECORDER },
    { "sonar",     "mm",      "距离",      0x105u,
      offsetof(CanGwData_t, sonar_mm),  offsetof(SdRow_t, sonar),
      1, 1, 0, 1, 2u, PT_ET_U16, PT_SDT_U16, GW_CAP_DIST,  GW_DEV_TYPE_RECORDER },
    { "rec_tick",  "ms",      "设备 tick", 0x105u,
      offsetof(CanGwData_t, rec_tick),  offsetof(SdRow_t, tick),
      1, 1, 0, 1, 4u, PT_ET_U32, PT_SDT_U32, 0u,            GW_DEV_TYPE_RECORDER },
};
const uint8_t g_pt_ch_n = (uint8_t)(sizeof(g_pt_ch) / sizeof(g_pt_ch[0]));

/* ---- 帧：来源 can_gw.c 的 if/else 链与 sd_log.c 的五个 case ---------
 *  cnt_idx 与 sd_log.c 的 s_cnt[5] 一一对应，0x105 用它判“五帧各一次”。
 *  cnt_off / stamp_off 是帧级副作用写回 s_data 的成员。
 */
const PtFrameSeed_t g_pt_frame[] =
{
    { 0x101u, 8u,  0u, 3u, PT_ROLE_DATA,   0u, 0u,
      (uint16_t)offsetof(CanGwData_t, frames),       (uint16_t)offsetof(CanGwData_t, last_tick) },
    { 0x102u, 8u,  3u, 4u, PT_ROLE_META,   0u, 1u,
      (uint16_t)offsetof(CanGwData_t, stat_frames),  PT_SD_OFF_NONE },
    { 0x103u, 8u,  7u, 4u, PT_ROLE_DATA,   1u, 2u,
      (uint16_t)offsetof(CanGwData_t, extra_frames), PT_SD_OFF_NONE },
    { 0x104u, 8u, 11u, 4u, PT_ROLE_DATA,   1u, 3u,
      (uint16_t)offsetof(CanGwData_t, extra2_frames),PT_SD_OFF_NONE },
    { 0x105u, 8u, 15u, 3u, PT_ROLE_ROWEND, 1u, 4u,
      (uint16_t)offsetof(CanGwData_t, extra3_frames),PT_SD_OFF_NONE },
};
const uint8_t g_pt_frame_n = (uint8_t)(sizeof(g_pt_frame) / sizeof(g_pt_frame[0]));

/* ---- Modbus 寄存器：来源 modbus_tcp.c 的 24 个 case -----------------
 *  下标就是地址，稠密覆盖 0~23；参数区 4~9 只写 PT_MBS_PARAM。
 *  32 位量拆成两条：addr 用 HI 先出高字，下一个地址用 LO（与改前一致）。
 */
const PtMbSeed_t g_pt_mb_reg[] =
{
    /* 0~3 测量值 */
    { PT_MBS_SDATA,   PT_MBO_I16,    (uint16_t)offsetof(Modbus_Data_t, temp_x100), "温度(记录仪)" },
    { PT_MBS_SDATA,   PT_MBO_U16,    (uint16_t)offsetof(Modbus_Data_t, humi_x10),  "湿度(记录仪)" },
    { PT_MBS_SDATA,   PT_MBO_U32_HI, (uint16_t)offsetof(Modbus_Data_t, press_pa),  "气压 Pa 高字在前" },
    { PT_MBS_SDATA,   PT_MBO_U32_LO, (uint16_t)offsetof(Modbus_Data_t, press_pa),  "气压 Pa 低字" },

    /* 4~9 参数区（值在 s_hold[addr]） */
    { PT_MBS_PARAM,   0u,            0u, "参数 4" },
    { PT_MBS_PARAM,   0u,            0u, "参数 5" },
    { PT_MBS_PARAM,   0u,            0u, "参数 6" },
    { PT_MBS_PARAM,   0u,            0u, "参数 7" },
    { PT_MBS_PARAM,   0u,            0u, "参数 8" },
    { PT_MBS_PARAM,   0u,            0u, "参数 9" },

    /* 10~15 诊断区 */
    { PT_MBS_SDATA,   PT_MBO_U32_LO, (uint16_t)offsetof(Modbus_Data_t, i2c_rx),    "I2C 收" },
    { PT_MBS_BUILTIN, PT_MBB_STATUS, 0u, "Modbus 状态(Mb_Status)" },
    { PT_MBS_SDATA,   PT_MBO_U32_LO, (uint16_t)offsetof(Modbus_Data_t, i2c_err),   "I2C 错" },
    { PT_MBS_BUILTIN, PT_MBB_REQ,    0u, "请求数" },
    { PT_MBS_BUILTIN, PT_MBB_EXC,    0u, "异常数" },
    { PT_MBS_BUILTIN, PT_MBB_RXBYTES,0u, "收字节" },

    /* 16~23 扩展量 */
    { PT_MBS_SDATA,   PT_MBO_U16,    (uint16_t)offsetof(Modbus_Data_t, vbat_mv), "电池 mV" },
    { PT_MBS_SDATA,   PT_MBO_U16,    (uint16_t)offsetof(Modbus_Data_t, light),   "光照" },
    { PT_MBS_SDATA,   PT_MBO_I16,    (uint16_t)offsetof(Modbus_Data_t, ax),      "ax" },
    { PT_MBS_SDATA,   PT_MBO_I16,    (uint16_t)offsetof(Modbus_Data_t, ay),      "ay" },
    { PT_MBS_SDATA,   PT_MBO_I16,    (uint16_t)offsetof(Modbus_Data_t, az),      "az" },
    { PT_MBS_SDATA,   PT_MBO_I16,    (uint16_t)offsetof(Modbus_Data_t, gx),      "gx" },
    { PT_MBS_SDATA,   PT_MBO_I16,    (uint16_t)offsetof(Modbus_Data_t, gy),      "gy" },
    { PT_MBS_SDATA,   PT_MBO_I16,    (uint16_t)offsetof(Modbus_Data_t, gz),      "gz" },
};
const uint8_t g_pt_mb_reg_n = (uint8_t)(sizeof(g_pt_mb_reg) / sizeof(g_pt_mb_reg[0]));

/* ---- 可写参数区：地址 4~9，min=0 max=65535 等价于不校验 ------------- */
const PtParamSeed_t g_pt_param[] =
{
    { 4u, "param4", 0, 65535, 0, "-" },
    { 5u, "param5", 0, 65535, 0, "-" },
    { 6u, "param6", 0, 65535, 0, "-" },
    { 7u, "param7", 0, 65535, 0, "-" },
    { 8u, "param8", 0, 65535, 0, "-" },
    { 9u, "param9", 0, 65535, 0, "-" },
};
const uint8_t g_pt_param_n = (uint8_t)(sizeof(g_pt_param) / sizeof(g_pt_param[0]));

/*==============================================================================
 *  编译期自检
 *
 *  做什么
 *    表尺寸写错（多一行少一行）时这里直接编译不过，而不是等到上板后
 *    某个寄存器悄悄读 0。
 *============================================================================*/
typedef char PtSeedChCountCheck[(sizeof(g_pt_ch) / sizeof(g_pt_ch[0]) == 18u) ? 1 : -1];
typedef char PtSeedFrameCountCheck[(sizeof(g_pt_frame) / sizeof(g_pt_frame[0]) == 5u) ? 1 : -1];
typedef char PtSeedMbCountCheck[(sizeof(g_pt_mb_reg) / sizeof(g_pt_mb_reg[0]) == MODBUS_REG_COUNT) ? 1 : -1];
typedef char PtSeedParamCountCheck[(sizeof(g_pt_param) / sizeof(g_pt_param[0]) == 6u) ? 1 : -1];

/*==============================================================================
 *  通用取值与落值
 *
 *  做什么
 *    按通道种子里记的 type 从帧字节取整数，或按目标宽度写进结构体成员。
 *    各帧的字节偏移和符号扩展规则都在这里，业务文件不再各写一遍。
 *
 *  为什么用 int32 中转
 *    u32 的原始位模式必须先按无符号取出、再按 32 位整体存回，
 *    中间用 int32 不会丢位；有符号 16 位在这一步做符号扩展。
 *============================================================================*/
int32_t Pt_SeedExtract(const uint8_t *d, uint8_t off, uint8_t type)
{
    uint32_t u;

    switch (type)
    {
    case PT_ET_U8:
        return (int32_t)d[off];
    case PT_ET_I16:
        return (int32_t)(int16_t)((uint16_t)d[off] |
                                  ((uint16_t)d[off + 1u] << 8));
    case PT_ET_U16:
        return (int32_t)((uint16_t)d[off] |
                         ((uint16_t)d[off + 1u] << 8));
    case PT_ET_U32:
        u = (uint32_t)d[off] |
            ((uint32_t)d[off + 1u] << 8) |
            ((uint32_t)d[off + 2u] << 16) |
            ((uint32_t)d[off + 3u] << 24);
        return (int32_t)u;
    default:
        return 0;
    }
}

void Pt_SeedStoreSdata(void *dst, uint8_t type, int32_t v)
{
    switch (type)
    {
    case PT_ET_U8:
        *(uint8_t *)dst = (uint8_t)v;
        break;
    case PT_ET_I16:
        *(int16_t *)dst = (int16_t)v;
        break;
    case PT_ET_U16:
        *(uint16_t *)dst = (uint16_t)v;
        break;
    case PT_ET_U32:
        *(uint32_t *)dst = (uint32_t)v;
        break;
    default:
        break;
    }
}

void Pt_SeedStoreSd(void *dst, uint8_t sd_type, int32_t v, int16_t sd_mul)
{
    switch (sd_type)
    {
    case PT_SDT_I16:
        *(int16_t *)dst = (int16_t)v;
        break;
    case PT_SDT_U16:
        *(uint16_t *)dst = (uint16_t)v;
        break;
    default:
        /* 32 位列：先按无符号还原，再乘出口系数（press 的 10） */
        *(uint32_t *)dst = (uint32_t)v * (uint32_t)sd_mul;
        break;
    }
}

const PtFrameSeed_t *Pt_SeedFrameOf(uint16_t can_id)
{
    uint8_t i;

    for (i = 0u; i < g_pt_frame_n; i++)
    {
        if (g_pt_frame[i].can_id == can_id)
        {
            return &g_pt_frame[i];
        }
    }
    return NULL;
}
