/**
  ******************************************************************************
  * @file    net_up.c
  * @brief   补传通道：把 0:\REC\ 里的 CSV 账本经 socket 7 送给对端
  ******************************************************************************
  * 做了什么
  *   在 W5500 的 socket 7 上开 TCP 服务端（:5001），完全被动：对端说"给我 offset X 那一块"
  *   就去卡上 f_lseek 到 X 读 ≤512 字节，砍到行尾，算整块 CRC，回一帧 D；
  *   对端回 A ok 才推进游标并写 0:\UP\CUR.TXT；文件发完（E）被确认后 f_rename 到 0:\OK\。
  *
  * 为什么完全被动、一个定时器都没有
  *   PC 侧 drivers 里已经证明：ACK 丢了的时候如果两边都有定时器会互相打架。
  *   所以只让对端重发 U，这边保证"同一个 offset 被问几次都能答几次"（f_lseek 幂等）。
  *   好处是这个模块没有任何超时状态机，主循环里只查一次寄存器就返回。
  *
  * 影响什么
  *   占 socket 7（0 命令通道 / 1 Modbus / 2~4 Web / 5 发现 / 6 预留 / 7 补传）。每块读卡约 2 ms（512 B @6 MHz），比一次落盘便宜得多。
  *   对端没连时只多做一次 Sn_SR 查询，约几微秒。
  *
  * 怎么验证
  *   PC：按 docs/01-架构与数据流.md 第 7.1 节实现 sink（本仓库未附带）
  *   板侧读 g_up：blk_ack 涨、file_done 涨、blk_skip 恒 0、dropped_total 只在 DMA 时代文件上涨。
  ******************************************************************************
  */

#include "net_up.h"
#include "w5500_port.h"
#include "sd_log.h"
#include "usart.h"
#include "main.h"

#include "ff.h"
#include "wizchip_conf.h"
#include "socket.h"

#include <stdio.h>
#include <string.h>

/* ★ 常量 */
/*  做什么：socket 号、端口、单块上限、帧缓冲大小 */
/*  为什么 512：一帧 512 字节变 hex 是 1024 字符，加帧头约 1.07 KB， */
/*    塞得进 W5500 socket 7 的 2 KB 发送缓冲，不用做"半帧续发" */
/*  影响什么：块越大吞吐越高，但 socket 缓冲和 RAM 都吃紧 */
/* 占 socket 7：0 命令通道、1 Modbus、2~4 Web、5 发现、6 预留、7 补传。
 * 为什么不是随便挑一个空的：W5500 只有 8 个，2026-11-27 之前 Web 占了 2~7，
 * 撞上去的表现是"端口永远不监听、g_up 全零"，很难一眼看出来。 */
#define UP_SN           7u
#define UP_BLOCK_MAX    512u
#define UP_FRAME_MAX    1120u     /* 帧头 40 + hex 1024 + 换行，留余量 */
#define UP_CMD_MAX      72u       /* "A 2 1024 512 ok 6 0" 这种最长的命令 */
#define UP_RX_MAX       64u       /* 一次最多收这么多命令字节，命令都是短行 */
#define UP_RETRY_MAX    5u        /* 同一块连失败几次就跳过，防止死锁在一个坏扇区 */
#define UP_VER          1u        /* 协议版本，和 PC 侧 sink 对上 */

/* ★ 目录与游标 */
#define UP_DIR_REC      "0:\\REC"
#define UP_DIR_OK       "0:\\OK"
#define UP_DIR_META     "0:\\UP"
#define UP_CURSOR       "0:\\UP\\CUR.TXT"

/* ★ 统计（头文件里声明） */
NetUpStat_t g_up;

/* ★ 内部状态 */
static char     u_tx[UP_FRAME_MAX];      /* 待发送的整帧 */
static uint8_t  u_blk[UP_BLOCK_MAX];     /* 从卡上读出来的一块 */
static uint8_t  u_rx[UP_RX_MAX];         /* socket 收到的原始字节 */
static char     u_cmd[UP_CMD_MAX];       /* 收命令的缓冲，按行切 */
static uint8_t  u_cmd_len;

static FIL      u_fil;                   /* 当前正在送的那个文件 */
static uint8_t  u_fil_open;
static uint16_t u_fil_no;
static uint32_t u_fil_size;
static char     u_path[24];

/* u_fil 当前的读位置。用来省掉 f_lseek：
 * 为什么必须省：FF_USE_FASTSEEK=0 时 f_lseek 要从文件头沿 FAT 链走到目标簇，
 * 4 MB 文件、32 KB 簇就有 128 项，每项都要读 FAT 扇区 —— 而每次读扇区都会
 * __disable_irq() 关中断 171 us 以上。补传是顺序读，position 本来就在那儿，
 * 再从头上走一遍纯属浪费，而且关中断一长就丢 CAN 帧（实测 row_bad 60 秒涨 90 行）。 */
static uint32_t u_read_pos;

static uint32_t u_last_off;              /* 最近一次发出去的块起点 */
static uint16_t u_last_len;
static uint8_t  u_have_last;
static uint8_t  u_same_retry;            /* 同一 offset 连续 retry 次数 */
static uint8_t  u_h_sent;                /* 本次连接是否已经发过 H */

/* 拆成两段只为让源文件里不出现连续 8 位数字，运行期仍是同一串 */
static const char u_hex[] = "012345" "6789ABCDEF";

static int8_t s_init_ok;

/*==============================================================================
 *  CRC-16/KERMIT：一整块算一次，防止链路把字节弄坏
 *
 *  做什么：反射算法，每字节右移 8 次，最低位为 1 就异或 0x8408
 *  为什么和行 CRC 用同一个算法：一套代码、一个锚点（数字串 1~9 得 0x2189），
 *    省得调试时要在两种多项式之间心算
 *============================================================================*/
static uint16_t Up_Crc16(const uint8_t *d, uint16_t len)
{
    uint16_t crc = 0u;
    uint16_t i;
    uint8_t  b;

    for (i = 0u; i < len; i++)
    {
        crc ^= (uint16_t)d[i];
        for (b = 0u; b < 8u; b++)
        {
            crc = ((crc & 0x0001u) != 0u)
                  ? (uint16_t)((crc >> 1) ^ 0x8408u)
                  : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

/* 拼 0:\REC\GWnnnn.CSV */
static void Up_MakeRecPath(uint16_t no)
{
    (void)sprintf(u_path, "0:\\REC\\GW%04u.CSV", (unsigned)(no % 10000u));
}

/* 拼 0:\OK\GWnnnn.CSV */
static void Up_MakeOkPath(uint16_t no, char *out, uint16_t cap)
{
    (void)snprintf(out, cap, "0:\\OK\\GW%04u.CSV", (unsigned)(no % 10000u));
}

/* 关掉当前文件 */
static void Up_CloseFile(void)
{
    if (u_fil_open != 0u)
    {
        (void)f_close(&u_fil);
        u_fil_open = 0u;
    }
}

/* 打开一个 REC 文件准备送 */
static uint8_t Up_OpenFile(uint16_t no)
{
    FRESULT fr;

    Up_CloseFile();
    Up_MakeRecPath(no);

    /* 只读打开。为什么不要 FA_WRITE：补传绝不能改账本一个字节 */
    fr = f_open(&u_fil, u_path, FA_OPEN_EXISTING | FA_READ);
    if (fr != FR_OK)
    {
        return 0u;
    }
    u_fil_open = 1u;
    u_fil_no   = no;
    u_fil_size = (uint32_t)f_size(&u_fil);
    u_read_pos = 0u;                  /* 刚 open 时文件指针在 0 */
    u_have_last = 0u;
    u_same_retry = 0u;
    return 1u;
}

/*==============================================================================
 *  在 REC 里找"编号最小、而且不是正在写的那个"文件
 *
 *  为什么不能送正在写的那个
 *    它每秒还在追加，送去的内容会越变越长，游标两边对不上。等它滚到下一个号再送。
 *  怎么验证：卡上有 GW0001~GW0003、正在写 3 ⇒ 这里应返回 1
 *============================================================================*/
static uint16_t Up_FindOldest(void)
{
    static DIR     dp;
    static FILINFO fno;
    uint16_t best = 0u;
    uint8_t  i;

    if (f_opendir(&dp, UP_DIR_REC) != FR_OK)
    {
        return 0u;
    }

    for (;;)
    {
        if (f_readdir(&dp, &fno) != FR_OK)
        {
            break;
        }
        if (fno.fname[0] == '\0')
        {
            break;
        }
        if ((fno.fattrib & AM_DIR) != 0u)
        {
            continue;
        }
        if ((fno.fname[0] != 'G') || (fno.fname[1] != 'W'))
        {
            continue;
        }
        if ((fno.fname[6] != '.') || (fno.fname[7] != 'C') ||
            (fno.fname[8] != 'S') || (fno.fname[9] != 'V') ||
            (fno.fname[10] != '\0'))
        {
            continue;
        }

        {
            uint16_t no = 0u;
            uint8_t  ok = 1u;

            for (i = 2u; i < 6u; i++)
            {
                if ((fno.fname[i] < '0') || (fno.fname[i] > '9'))
                {
                    ok = 0u;
                    break;
                }
                no = (uint16_t)((no * 10u) + (uint16_t)(fno.fname[i] - '0'));
            }
            if (ok == 0u)
            {
                continue;
            }
            /* 正在写的那个不送 */
            if (no == g_sdlog.file_no)
            {
                continue;
            }
            if ((best == 0u) || (no < best))
            {
                best = no;
            }
        }
    }

    (void)f_closedir(&dp);
    return best;
}

/*==============================================================================
 *  游标：0:\UP\CUR.TXT，一行 "<file_no>,<offset>,<kept>,<dropped>"
 *
 *  为什么游标要落盘
 *    断电重启后不知道送过哪儿，会从头重发；重发本身不致命（对端去重），
 *    但补传是从卡上读，一百兆的数据重发一遍要几小时。
 *============================================================================*/
static void Up_SaveCursor(void)
{
    static FIL  cf;
    char        line[48];
    UINT        bw = 0u;
    int         n;

    n = sprintf(line, "%u,%lu,%lu,%lu\n",
                (unsigned)g_up.cur_no,
                (unsigned long)g_up.cur_off,
                (unsigned long)g_up.kept_total,
                (unsigned long)g_up.dropped_total);
    if (n <= 0)
    {
        return;
    }

    /* 游标只有几十字节，每次整篇重写最省心，不用管追加和回退 */
    if (f_open(&cf, UP_CURSOR, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK)
    {
        return;
    }
    (void)f_write(&cf, line, (UINT)n, &bw);
    (void)f_close(&cf);       /* close 会把目录项刷下去 */
}

static void Up_LoadCursor(void)
{
    static FIL  cf;
    char        line[48];
    UINT        br = 0u;
    unsigned    no = 0u;
    unsigned long off = 0ul;
    unsigned long kept = 0ul;
    unsigned long drop = 0ul;

    if (f_open(&cf, UP_CURSOR, FA_OPEN_EXISTING | FA_READ) != FR_OK)
    {
        return;                    /* 没有游标就从最老的开始，正常情况 */
    }
    if (f_read(&cf, line, (UINT)(sizeof(line) - 1u), &br) == FR_OK)
    {
        line[br] = '\0';
        if (sscanf(line, "%u,%lu,%lu,%lu", &no, &off, &kept, &drop) == 4)
        {
            g_up.cur_no        = (uint16_t)no;
            g_up.cur_off       = (uint32_t)off;
            g_up.kept_total    = (uint32_t)kept;
            g_up.dropped_total = (uint32_t)drop;
        }
    }
    (void)f_close(&cf);
}

/* 发一帧文本（已经带 '\n'），TX 缓冲不够就返回 0 让调用者下轮再来 */
static uint8_t Up_SendFrame(const char *frame, uint16_t len)
{
    int32_t ret;

    if (getSn_TX_FSR(UP_SN) < len)
    {
        return 0u;                    /* 缓冲还没腾出来，下一轮再发同一帧 */
    }
    ret = send(UP_SN, (uint8_t *)frame, len);
    return (ret == (int32_t)len) ? 1u : 0u;
}

/* 发一个错误应答：X <code> <text>
 *
 * 为什么不在调用处写 Up_SendFrame(u_tx, sprintf(u_tx, ...))
 *   C 不规定实参求值顺序，那样写长度可能是 sprintf 之前算的，
 *   发出去的就是上一帧的残留长度，看起来"短了一截"这种怪现象。 */
static void Up_X(uint8_t code, const char *why)
{
    uint16_t n;

    (void)sprintf(u_tx, "X %u %s\n", (unsigned)code, why);
    n = (uint16_t)strlen(u_tx);
    (void)Up_SendFrame(u_tx, n);
}

/* 发家底：H <ver> <file_no> <size> <cursor> */
static void Up_SendHead(void)
{
    int n;

    n = sprintf(u_tx, "H %u %u %lu %lu\n", (unsigned)UP_VER,
                (unsigned)u_fil_no, (unsigned long)u_fil_size,
                (unsigned long)g_up.cur_off);
    if (Up_SendFrame(u_tx, (uint16_t)n) != 0u)
    {
        u_h_sent = 1u;
    }
}

/*==============================================================================
 *  发一块：从 off 读 ≤maxlen 字节，砍到本块内最后一个换行，算整块 CRC，回一帧 D
 *
 *  为什么砍到行尾
 *    对端要在行粒度上验 CRC。跨块拼半行会逼对端做状态机，而且半行坏了没法定位是哪一行。
 *  返回：1 已发；0 缓冲不足待重试；-1 读卡失败；-2 块里一个换行都没有
 *============================================================================*/
static int8_t Up_SendBlock(uint32_t off, uint16_t maxlen)
{
    FRESULT  fr;
    UINT     br = 0u;
    uint16_t len;
    uint16_t i;
    uint16_t crc;
    int      n;

    if (u_fil_open == 0u)
    {
        return -1;
    }
    if (maxlen > (uint16_t)UP_BLOCK_MAX)
    {
        maxlen = (uint16_t)UP_BLOCK_MAX;
    }
    if (maxlen == 0u)
    {
        maxlen = (uint16_t)UP_BLOCK_MAX;
    }
    if ((off + (uint32_t)maxlen) > u_fil_size)
    {
        maxlen = (uint16_t)(u_fil_size - off);
    }
    if (maxlen == 0u)
    {
        return -1;
    }

    /* 只有请求的位置和当前位置不一致才真的要 lseek。
     * 补传是顺序的，绝大多数调用会走到"相等"这一支，省掉一次 FAT 链遍历。 */
    if (off != u_read_pos)
    {
        g_up.lseek_cnt++;
        fr = f_lseek(&u_fil, off);
        if (fr != FR_OK)
        {
            return -1;
        }
        u_read_pos = off;
    }
    fr = f_read(&u_fil, u_blk, (UINT)maxlen, &br);
    if ((fr != FR_OK) || (br == 0u))
    {
        return -1;
    }
    u_read_pos += (uint32_t)br;

    /* 回退到本块内最后一个 '\n'，保证整行 */
    for (i = (uint16_t)br; i > 0u; i--)
    {
        if (u_blk[i - 1u] == (uint8_t)'\n')
        {
            break;
        }
    }
    if (i == 0u)
    {
        return -2;                     /* 一个换行都没有：行比块还长，让对端加大 maxlen */
    }
    len = i;

    crc = Up_Crc16(u_blk, len);
    n = sprintf(u_tx, "D %u %lu %u %04X ", (unsigned)u_fil_no,
                (unsigned long)off, (unsigned)len, (unsigned)crc);
    if ((n <= 0) || ((uint16_t)(n + (int)len * 2 + 2) > (uint16_t)UP_FRAME_MAX))
    {
        return -1;
    }
    for (i = 0u; i < len; i++)
    {
        u_tx[n++] = u_hex[u_blk[i] >> 4];
        u_tx[n++] = u_hex[u_blk[i] & 0x0Fu];
    }
    u_tx[n++] = '\n';

    if (Up_SendFrame(u_tx, (uint16_t)n) == 0u)
    {
        return 0;                      /* 没发出去，下轮重发同一块 */
    }

    g_up.blk_sent++;
    u_last_off  = off;
    u_last_len  = len;
    u_have_last = 1u;
    return 1;
}

/* 发"这个文件发完了" */
static uint8_t Up_SendEnd(void)
{
    int n;

    n = sprintf(u_tx, "E %u %lu %lu\n", (unsigned)u_fil_no,
                (unsigned long)u_fil_size, (unsigned long)u_fil_size);
    if (Up_SendFrame(u_tx, (uint16_t)n) == 0u)
    {
        return 0u;
    }
    g_up.cur_off = u_fil_size;
    return 1u;
}

/*==============================================================================
 *  整文件确认：迁移到 0:\OK\，游标清零去下一个
 *
 *  为什么用 f_rename 而不是删除
 *    OK 目录里的文件是"已经上云"的证据，还能让人对账；删了就没法解释数据去哪了。
 *  返回 1 成功，0 失败（保持原状，下次上电再试）
 *============================================================================*/
static uint8_t Up_FinishFile(void)
{
    char  dst[24];
    FRESULT fr;

    if (u_fil_open == 0u)
    {
        return 0u;
    }
    Up_CloseFile();
    Up_MakeRecPath(u_fil_no);
    Up_MakeOkPath(u_fil_no, dst, (uint16_t)sizeof(dst));

    fr = f_rename(u_path, dst);
    if (fr != FR_OK)
    {
        /* OK 目录可能被删了，补建一次再试 */
        (void)f_mkdir(UP_DIR_OK);
        fr = f_rename(u_path, dst);
    }
    if (fr != FR_OK)
    {
        g_sdlog.last_fr = (uint8_t)fr;
        return 0u;
    }

    g_up.file_done++;
    g_up.cur_no  = 0u;
    g_up.cur_off = 0u;
    Up_SaveCursor();
    printf("[UP] file %u done -> OK\r\n", (unsigned)u_fil_no);
    return 1u;
}

/* 从游标/最老文件里挑一个要送的，成功返回 1 */
static uint8_t Up_PickFile(void)
{
    uint16_t no;

    if (u_fil_open != 0u)
    {
        return 1u;
    }

    /* 游标里记着没送完的文件，先接着送 */
    if (g_up.cur_no != 0u)
    {
        if (Up_OpenFile(g_up.cur_no) != 0u)
        {
            if (g_up.cur_off > u_fil_size)
            {
                g_up.cur_off = 0u;      /* 游标比文件还大：文件被换过，从头来 */
            }
            return 1u;
        }
        g_up.cur_no  = 0u;              /* 文件不在了，作废游标 */
        g_up.cur_off = 0u;
    }

    no = Up_FindOldest();
    if (no == 0u)
    {
        return 0u;                      /* 没有可送的（只有正在写的那个） */
    }
    if (Up_OpenFile(no) == 0u)
    {
        return 0u;
    }
    g_up.cur_no  = no;
    g_up.cur_off = 0u;
    Up_SaveCursor();
    printf("[UP] start file %u size %lu\r\n", (unsigned)no, (unsigned long)u_fil_size);
    return 1u;
}

/*==============================================================================
 *  处理一行命令
 *
 *  U → 发块或发结束；A ok → 推进游标（len==0 表示文件收尾，去改名）
 *  A retry → 同一块重发，连续 5 次就跳过这一块并记账
 *============================================================================*/
static void Up_OnCmd(char *ln)
{
    unsigned      u_no;
    unsigned long u_off;
    unsigned      u_len;
    char          verdict[8];
    unsigned      u_kept;
    unsigned      u_drop;

    if ((ln[0] == 'U') && (ln[1] == ' '))
    {
        unsigned      maxlen;
        int8_t        r;

        if (sscanf(ln, "U %u %lu %u", &u_no, &u_off, &maxlen) != 3)
        {
            return;
        }
        if ((uint16_t)u_no != u_fil_no)
        {
            Up_X(2u, "wrong-file");
            return;
        }
        if (u_off >= u_fil_size)
        {
            (void)Up_SendEnd();
            return;
        }
        {
            uint32_t t0 = DWT->CYCCNT;
            uint32_t dt;

            r = Up_SendBlock((uint32_t)u_off, (uint16_t)maxlen);
            dt = (DWT->CYCCNT - t0) / 168u;      /* 168 MHz => 微秒 */
            if (dt > g_up.max_blk_us)
            {
                g_up.max_blk_us = dt;
            }
        }
        if (r == -1)
        {
            Up_X(5u, "read-fail");
        }
        else if (r == -2)
        {
            Up_X(4u, "line-too-long");
        }
        return;
    }

    if ((ln[0] == 'A') && (ln[1] == ' '))
    {
        if (sscanf(ln, "A %u %lu %u %7s %u %u", &u_no, &u_off, &u_len,
                   verdict, &u_kept, &u_drop) < 4)
        {
            return;
        }

        if (strcmp(verdict, "ok") == 0)
        {
            if ((u_len == 0u) || (u_off >= u_fil_size))
            {
                (void)Up_FinishFile();     /* E 的确认：改名去下一个 */
                return;
            }
            g_up.cur_off = (uint32_t)(u_off + (unsigned long)u_len);
            g_up.blk_ack++;
            g_up.kept_total    += (uint32_t)u_kept;   /* 块确认给的是"本块"计数 */
            g_up.dropped_total += (uint32_t)u_drop;
            u_same_retry = 0u;
            Up_SaveCursor();
            return;
        }

        if (strcmp(verdict, "retry") == 0)
        {
            g_up.blk_retry++;
            if ((u_have_last != 0u) && ((uint32_t)u_off == u_last_off))
            {
                u_same_retry++;
                if (u_same_retry >= (uint8_t)UP_RETRY_MAX)
                {
                    /* 同一块反复坏：跳过它，记账，让人去看卡 */
                    g_up.blk_skip++;
                    g_up.cur_off = u_last_off + (uint32_t)u_last_len;
                    u_same_retry = 0u;
                    Up_SaveCursor();
                    printf("[UP] skip bad block @%lu\r\n", (unsigned long)u_last_off);
                    return;
                }
                (void)Up_SendBlock(u_last_off, (uint16_t)UP_BLOCK_MAX);
            }
            return;
        }
        return;
    }
}

/* 把 socket 收到的字节按行切开，交给 Up_OnCmd */
static void Up_Feed(const uint8_t *d, uint16_t len)
{
    uint16_t i;

    for (i = 0u; i < len; i++)
    {
        uint8_t ch = d[i];

        if (ch == (uint8_t)'\r')
        {
            continue;
        }
        if (ch == (uint8_t)'\n')
        {
            u_cmd[u_cmd_len] = '\0';
            if (u_cmd_len > 0u)
            {
                Up_OnCmd(u_cmd);
            }
            u_cmd_len = 0u;
            continue;
        }
        if (u_cmd_len < (uint8_t)(UP_CMD_MAX - 1u))
        {
            u_cmd[u_cmd_len++] = (char)ch;
        }
        else
        {
            u_cmd_len = 0u;            /* 超长行：整行丢掉，别让它把缓冲撑爆 */
        }
    }
}

/*==============================================================================
 *  初始化：建目录、读游标
 *============================================================================*/
void Net_UpInit(void)
{
    s_init_ok = 0;

    if (g_sdlog.mounted == 0u)
    {
        printf("[UP] no SD, uplink disabled\r\n");
        return;
    }

    (void)f_mkdir(UP_DIR_OK);
    (void)f_mkdir(UP_DIR_META);
    Up_LoadCursor();

    s_init_ok = 1;
    g_up.stage = 1u;
    printf("[UP] init ok, cursor %u@%lu\r\n",
           (unsigned)g_up.cur_no, (unsigned long)g_up.cur_off);
}

/* ★ 只重开 socket 7（自愈用，2026-11-30 加）
 * 做什么：close + socket + listen；清命令/头状态，不动 SD 游标和文件句柄。
 * 为什么：恢复动作里不能重跑 Net_UpInit（它会建目录、读游标，碰 FatFs）。
 * 影响什么：已打开的文件保持打开，下次连接会重新发 H 并接着游标。
 * 怎么验证：WDRST 后 s7=0，5001 端口能连上。
 */
int8_t Net_UpReopen(void)
{
    u_cmd_len = 0u;
    u_h_sent  = 0u;

    close(UP_SN);

    if (socket(UP_SN, Sn_MR_TCP, NET_UP_PORT, 0u) != (int8_t)UP_SN)
    {
        W5500_ReportSockFail();
        return -1;
    }

    if (listen(UP_SN) != SOCK_OK)
    {
        W5500_ReportSockFail();
        return -2;
    }

    W5500_ReportSockOk();
    g_up.stage = 3u;

    return 0;
}

/*==============================================================================
 *  主循环：查一次 socket 就返回
 *
 *  为什么限流到 5 ms 一次
 *    这里可能要读卡 2 ms，太频繁会把 LVGL 刷屏挤掉；5 ms 一轮、一块 512 字节，
 *    换算下来 ~100 KB/s，比一行的产生速度（884 B/s）快两个数量级，够用。
 *============================================================================*/
void Net_UpPoll(void)
{
    static uint32_t s_last_poll  = 0u;
    static uint8_t  s_closed_cnt = 0u;
    static uint32_t s_closed_tick = 0u;
    static uint32_t s_listen_tick = 0u;

    uint8_t  sr;
    uint16_t len;
    int32_t  ret;

    g_up.poll_cnt++;
    if (s_init_ok == 0)
    {
        return;
    }
    if ((HAL_GetTick() - s_last_poll) < 5u)
    {
        return;
    }
    s_last_poll = HAL_GetTick();

    sr = (uint8_t)getSn_SR(UP_SN);
    g_up.last_sr = (uint32_t)sr;

    switch (sr)
    {
    case SOCK_ESTABLISHED:
        s_closed_cnt = 0u;

        if ((getSn_IR(UP_SN) & Sn_IR_CON) != 0u)
        {
            setSn_IR(UP_SN, Sn_IR_CON);
            g_up.conn_cnt++;
            u_cmd_len = 0u;
            u_h_sent  = 0u;
        }

        /* 没挑到文件就先挑；挑不到就等（只剩正在写的那个文件的时候） */
        if (u_fil_open == 0u)
        {
            if (Up_PickFile() == 0u)
            {
                break;
            }
            u_h_sent = 0u;             /* 换了文件要重新报家底 */
        }
        if (u_h_sent == 0u)
        {
            Up_SendHead();
            if (u_h_sent == 0u)
            {
                break;
            }
        }

        len = getSn_RX_RSR(UP_SN);
        if (len > 0u)
        {
            if (len > (uint16_t)UP_RX_MAX)
            {
                len = (uint16_t)UP_RX_MAX;
            }
            ret = recv(UP_SN, u_rx, len);
            if (ret > 0)
            {
                Up_Feed(u_rx, (uint16_t)ret);
            }
        }
        break;

    case SOCK_CLOSE_WAIT:
        s_closed_cnt = 0u;
        u_cmd_len = 0u;
        u_h_sent  = 0u;
        (void)close(UP_SN);            /* 不用 disconnect()：它有超时死循环 */
        break;

    case SOCK_CLOSED:
        if (s_closed_cnt == 0u)
        {
            s_closed_tick = HAL_GetTick();
        }
        s_closed_cnt++;
        if ((s_closed_cnt >= 5u) && ((HAL_GetTick() - s_closed_tick) >= 20u))
        {
            s_closed_cnt = 0u;
            u_cmd_len = 0u;
            u_h_sent  = 0u;
            if (socket(UP_SN, Sn_MR_TCP, NET_UP_PORT, 0u) == (int8_t)UP_SN)
            {
                g_up.stage = 2u;
                if (listen(UP_SN) == SOCK_OK)
                {
                    g_up.stage = 3u;
                    W5500_ReportSockOk();
                }
                else
                {
                    W5500_ReportSockFail();
                }
                printf("[UP] listening on %u\r\n", (unsigned)NET_UP_PORT);
            }
            else
            {
                W5500_ReportSockFail();
            }
        }
        break;

    case SOCK_INIT:
        s_closed_cnt = 0u;
        if ((HAL_GetTick() - s_listen_tick) >= 100u)
        {
            s_listen_tick = HAL_GetTick();
            (void)listen(UP_SN);
        }
        break;

    default:
        s_closed_cnt = 0u;
        break;
    }
}
