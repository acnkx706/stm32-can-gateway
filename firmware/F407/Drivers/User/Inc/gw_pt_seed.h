#ifndef __GW_PT_SEED_H
#define __GW_PT_SEED_H

/*==============================================================================
 *  点表种子（P0）
 *
 *  做了什么
 *    把“哪台设备、哪个 CAN ID、哪个字节是什么”从四处业务代码里搬出来，
 *    集中成几张 const 表：设备、通道、帧、Modbus 寄存器、可写参数。
 *    运行期照旧查表执行，语义与搬之前逐字节相同。
 *
 *  为什么叫“种子”
 *    P0 只做常量表，不做 DEV.TXT 解析器（那是 P1）。这些表是将来
 *    文件缺失时回滚用的内置默认表，也是 PC 脚本导出 DEV.TXT 的唯一来源。
 *
 *  影响什么
 *    只新增 .rodata，不新增 RAM。sd_log / can_gw / modbus_tcp / gw_dev
 *    四处的执行路径改为查表，输出不变。
 *
 *  怎么验证
 *    编译 0 Error；点表校验脚本（未随仓库提供）比对 CSV 与 24 个寄存器；
 *    点表导出脚本（未随仓库提供）生成的 DEV.TXT 与示例语义一致。
 *============================================================================*/

#include <stdint.h>

/* ★ 帧内字节的解释方式（g_pt_ch[].type） */
#define PT_ET_U8    0u
#define PT_ET_I16   1u
#define PT_ET_U16   2u
#define PT_ET_U32   3u

/* ★ 写进 SdRow_t 时的目标宽度（g_pt_ch[].sd_type） */
#define PT_SDT_I16  0u
#define PT_SDT_U16  1u
#define PT_SDT_U32  2u

/* ★ 帧的 CSV 角色 */
#define PT_ROLE_DATA    0u
#define PT_ROLE_META    1u
#define PT_ROLE_ROWEND  2u

/* ★ g_pt_mb_reg[].src：这一寄存器的值从哪来 */
#define PT_MBS_HOLE     0u   /* 保留：地址没有映射，读回 0 */
#define PT_MBS_PARAM    1u   /* 参数区，读 s_hold[addr] */
#define PT_MBS_SDATA    2u   /* 实时镜像，按 op 从 s_data 取 */
#define PT_MBS_BUILTIN  3u   /* 内置计数/状态，按 op 选函数 */

/* ★ g_pt_mb_reg[].op：从 s_data 取 16 位的方式 */
#define PT_MBO_U16      0u
#define PT_MBO_I16      1u
#define PT_MBO_U32_LO   2u
#define PT_MBO_U32_HI   3u

/* ★ g_pt_mb_reg[].op：内置源的编号 */
#define PT_MBB_STATUS   0u   /* Mb_Status() */
#define PT_MBB_REQ      1u   /* g_mb_req_cnt */
#define PT_MBB_EXC      2u   /* g_mb_exc_cnt */
#define PT_MBB_RXBYTES  3u   /* g_mb_rx_bytes */

/* ★ 通道不写 CSV 时 sd_off 的哨兵值 */
#define PT_SD_OFF_NONE  0xFFFFu

/* ★ 设备种子：一行对应 DEV.TXT 的一条 D 记录 */
typedef struct
{
    uint8_t     type;        /* 设备类别，对应 DEVINFO 0x090 的 d[0] */
    uint16_t    id_lo;       /* 该设备 CAN ID 段下界（含） */
    uint16_t    id_hi;       /* 上界（含） */
    const char *name;        /* 显示名 */
    const char *caps;        /* 能力短文字，纯展示 */
    const char *unit;        /* 计数单位：rows / samples */
    uint8_t     caps_bits;   /* 自报 caps=0 时的默认能力位图 */
    uint16_t    hz_x10;      /* 帧率 x10，纯文档（导出 D 行用） */
} PtDevSeed_t;

/* ★ 通道种子：一帧里的一个字段，以及它在各出口的落点
 *  · s_off  / sd_off 都是 offsetof 常量，编译期算好，运行期不再查名字
 *  · mul / divv / bias 是通道级换算（canon），P0 全部是 1/1/0
 *  · sd_mul 是 CSV 出口再乘的值，只有 press 用 10（Pa 换成 0.1Pa）
 */
typedef struct
{
    const char *name;        /* 通道名，DEV.TXT C 行第 2 列 */
    const char *unit;        /* 纯文档，不参与换算 */
    const char *disp;        /* 纯文档 */
    uint16_t    can_id;
    uint16_t    s_off;       /* offsetof(CanGwData_t, 成员) */
    uint16_t    sd_off;      /* offsetof(SdRow_t, 成员)；PT_SD_OFF_NONE = 不进 CSV */
    int16_t     mul;
    int16_t     divv;
    int16_t     bias;
    int16_t     sd_mul;      /* CSV 出口缩放，默认 1 */
    uint8_t     off;         /* 帧内字节偏移 */
    uint8_t     type;        /* PT_ET_xxx */
    uint8_t     sd_type;     /* PT_SDT_xxx */
    uint8_t     cap;         /* 能力位；0 = 元数据 */
    uint8_t     dev;         /* 设备类别 */
} PtChSeed_t;

/* ★ 帧种子：一条 CAN ID 的声明
 *  · 同一帧的通道在 g_pt_ch[] 里必须连续，ch_first/ch_cnt 就是那段区间
 *  · cnt_off / stamp_off 是帧级副作用要写的 s_data 成员，0xFFFF = 不写
 */
typedef struct
{
    uint16_t    can_id;
    uint8_t     dlc;
    uint8_t     ch_first;
    uint8_t     ch_cnt;
    uint8_t     role;        /* PT_ROLE_xxx */
    uint8_t     gate_layout; /* 1 = 布局版本不符时整帧不解 */
    uint8_t     cnt_idx;     /* sd_log 的 s_cnt[] 下标 */
    uint16_t    cnt_off;     /* offsetof(CanGwData_t, 帧计数)；0xFFFF = 无 */
    uint16_t    stamp_off;   /* offsetof(CanGwData_t, 时间戳)；0xFFFF = 无 */
} PtFrameSeed_t;

/* ★ Modbus 寄存器种子：下标就是寄存器地址，24 项稠密覆盖 0~23 */
typedef struct
{
    uint8_t     src;         /* PT_MBS_xxx */
    uint8_t     op;          /* PT_MBO_xxx 或 PT_MBB_xxx */
    uint16_t    off;         /* offsetof(Modbus_Data_t, 成员)，PARAM/BUILTIN 不用 */
    const char *label;       /* DEV.TXT M 行的 label，纯文档 */
} PtMbSeed_t;

/* ★ 可写参数区种子：地址 4~9，对应 DEV.TXT 的 P 记录 */
typedef struct
{
    uint16_t    addr;
    const char *name;
    int32_t     min;
    int32_t     max;
    int32_t     dflt;
    const char *unit;
} PtParamSeed_t;

/* ★ 表本体（定义在 gw_pt_seed.c，全部 const，落 .rodata） */
extern const PtDevSeed_t   g_pt_dev_seed[];
extern const uint8_t       g_pt_dev_seed_n;
extern const PtChSeed_t    g_pt_ch[];
extern const uint8_t       g_pt_ch_n;
extern const PtFrameSeed_t g_pt_frame[];
extern const uint8_t       g_pt_frame_n;
extern const PtMbSeed_t    g_pt_mb_reg[];
extern const uint8_t       g_pt_mb_reg_n;
extern const PtParamSeed_t g_pt_param[];
extern const uint8_t       g_pt_param_n;

/* ★ 契约常量：DEV.TXT 的 G 行与加载期校验用 */
#define PT_G_VERSION     1u
#define PT_MAX_CH        24u    /* P1 解析器的静态池上限：18 通道 + 6 余量，来源：方案 2.1 */
#define PT_CSV_CONTRACT  "legacy17"
#define PT_MB_CONTRACT   "legacy24"
#define PT_CSV_COLS      16u

/* ★ 通用取值：按 type 从帧字节取一个整数（有符号按 int16 扩展） */
int32_t Pt_SeedExtract(const uint8_t *d, uint8_t off, uint8_t type);

/* ★ 通用落值：按 type 写进 s_data 的对应成员 */
void Pt_SeedStoreSdata(void *dst, uint8_t type, int32_t v);

/* ★ 通用落值：按 sd_type 写进 SdRow_t，U32 出口再乘 sd_mul */
void Pt_SeedStoreSd(void *dst, uint8_t sd_type, int32_t v, int16_t sd_mul);

/* ★ 按 CAN ID 找帧种子，没声明返回 NULL */
const PtFrameSeed_t *Pt_SeedFrameOf(uint16_t can_id);

#endif /* __GW_PT_SEED_H */
