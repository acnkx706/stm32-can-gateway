#include "sd_log.h"
#include "can_gw.h"
#include "gw_pt_seed.h"

#include "ff.h"
#include "ff_gen_drv.h"
#include "sd_diskio.h"
#include "sdio_sd.h"

/* uSdHandle 定义在 sdio_sd.c，没有 static。
 * 失败时把它的 ErrorCode 和 SDIO->STA 抄一份到 g_sdlog，
 * 因为 HAL 每次调用开头都会把 ErrorCode 清零，事后读不到。 */
extern SD_HandleTypeDef uSdHandle;

/*==============================================================================
 *  把 HAL 的失败原因抄下来
 *
 *  做什么
 *    ErrorCode 是位图，记的是"哪一类错误"；SDIO->STA 记的是"哪个硬件标志"。
 *
 *  为什么两个都要
 *    ErrorCode 告诉我们是不是 TXUNDERR / DCRCFAIL / DTIMEOUT；
 *    STA 告诉我们是哪一个在那一刻真的置位了，能互相印证。
 *============================================================================*/
static void Sd_SnapHalError(void)
{
    g_sdlog.last_hal_err = uSdHandle.ErrorCode;
    g_sdlog.last_sta     = uSdHandle.Instance->STA;
}

#include <stdio.h>
#include <string.h>

/*==============================================================================
 *  常量
 *============================================================================*/

#define DIR_REC            "0:\\REC"

#define SDLOG_ROWQ         32u     /* 行队列深度，一行 44 字节 ⇒ 1.4 KB。
                                    * 原来只有 4 深（400 毫秒），SD 写卡一卡就溢出；
                                    * 32 深等于 3.2 秒缓冲，足够吞下最坏的一次写卡。 */
#define SDLOG_FLUSH_ROWS   10u     /* 攒够十行（1 秒）写一次卡 */
#define SDLOG_LINE_MAX     128u    /* 一行最坏 124 字节，128 留余量 */
#define SDLOG_BUF_SIZE     (SDLOG_LINE_MAX * SDLOG_FLUSH_ROWS)
#define SDLOG_FILE_MAX     4194304u /* 单个文件 4 MB，满了换下一个号 */

/* 2026-11-30 加：回读自检的抽样间隔（每多少批做一次）
 * 做什么：把"写完立刻回读比对"从每批都做改成每 N 批做一次（第一批一定做）。
 * 为什么：这段每次落盘多一次 f_lseek+f_read，读 I/O 翻倍；而卡的时间大头
 *   是编程等待，抽样把这份额外开销降到 1/N，同时保留"写路径坏了"的证据链。
 * 影响什么：最坏晚 N 批才发现坏写；selfcheck_err / selfcheck_first 语义不变。
 * 怎么验证：selfcheck_ok 每 N 批涨一次，selfcheck_err 应为 0。N=1 等价于每批都查。
 */
#define SDLOG_SELFCHECK_EVERY  10u

/* selfheal（2026-11-27 加）：上电把断电留下的残行截掉。
 * 这三个数是和算法绑在一起的，改一个就要重新算一次能扫多大范围。 */
#define SDLOG_HEAL_CHUNK   256u    /* 反向找换行时一次读这么多字节 */
#define SDLOG_HEAL_LINE    320u    /* 单行按最多这么多字节算，超出就当坏行 */
#define SDLOG_HEAL_MAXBAD  200u    /* 最多往前剥多少行坏数据，防止病态文件拖住启动 */

/* 断电残行注入开关：只在验证 selfheal 时临时打开，平时必须保持注释状态。
 * 打开后上电会往当前文件尾硬写 37 字节半行，然后死循环停住，
 * 用来在真卡上制造"断电那一瞬间"的样子，验证 f_truncate 真的截掉了。 */
/* #define SDLOG_INJECT_TORN_TEST */

/* 列序必须与记录仪 User\freertos_demo.c 第 1011 行的格式串一致 */
#define SDLOG_COL_FMT      "%lu,%lu,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u"

/*==============================================================================
 *  全局统计
 *============================================================================*/

SdLogStat_t g_sdlog;

/* SdRow_t 已移到 sd_log.h：gw_pt_seed.c 要用它的成员偏移（P0，2026-11-28）。 */

/*==============================================================================
 *  中断与主循环共享的状态
 *
 *  为什么用单生产者单消费者环形队列
 *    中断只写 head 那一侧，主循环只写 tail 那一侧，谁也不改对方的指针，
 *    所以不需要关中断。前提是两边各自只有一个写者，这一点由调用时机保证。
 *============================================================================*/

static SdRow_t          s_q[SDLOG_ROWQ];
static volatile uint8_t s_q_head;
static volatile uint8_t s_q_tail;

/* 一组五帧各自的到达计数，只在中断里写 */
static volatile uint8_t s_cnt[5];

/* 当前正在攒的那一行 */
static SdRow_t s_cur;

/* 文本缓冲与文件对象 */
static char    s_buf[SDLOG_BUF_SIZE];
static char    s_check[SDLOG_BUF_SIZE];   /* 2026-11-27 加：回读比对用 */
static char    s_healbuf[SDLOG_HEAL_LINE];/* 2026-11-27 加：selfheal 反向扫尾部用 */

/* 2026-11-30 加：自检抽样倒数计数（0 = 这一批要做自检） */
static uint16_t s_sc_skip;

/* 2026-11-30 加：f_lseek 耗时统计（优化 2 的判据，单位微秒）
 * 由 Sd_SeekTimed() 维护，SDS 命令读出去；全是 uint32 累计量。 */
volatile uint32_t g_sd_seek_sum_us;
volatile uint32_t g_sd_seek_max_us;
volatile uint32_t g_sd_seek_cnt;
static uint16_t s_buf_len;
static uint8_t  s_buf_rows;
static uint32_t s_last_row_tick;
static uint32_t s_last_recover;
static uint8_t  s_retry;          /* 连续落盘失败次数 */

static FATFS    s_fs;
static FIL      s_fil;
static char     s_path[24];
static uint16_t s_file_no;
static uint8_t  s_file_open;
static uint32_t s_file_size;

/*==============================================================================
 *  CRC-16/KERMIT
 *
 *  做什么
 *    反射算法，每次右移一位，最低位为 1 就异或 0x8408。
 *
 *  为什么和记录仪用同一个算法
 *    两边的行要能互相校验。实现逐字对齐记录仪 Hardware\Crc16.c。
 *
 *  怎么验证
 *    输入数字串 1~9 应得 0x2189。接口文档里有完整锚点。
 *============================================================================*/
static uint16_t Sd_Crc16Kermit(const uint8_t *d, uint16_t len)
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

/*==============================================================================
 *  拼路径：0:\REC\GWnnnn.CSV
 *
 *  为什么用固定宽度四位数字
 *    FAT 是 8.3 短名，名字部分最多 8 个字符。GW 加四位数字正好六个，
 *    而且位数固定后目录按名字排序就是按时间排序，人眼和脚本都好用。
 *============================================================================*/
static void Sd_MakePath(uint16_t no)
{
    (void)sprintf(s_path, "0:\\REC\\GW%04u.CSV", (unsigned)(no % 10000u));
}

/*==============================================================================
 *  selfheal：上电把断电时写了半截的行截掉
 *
 *  做了什么
 *    从文件末尾往前找最后一个换行，再对这一行按行尾 CRC 复算，
 *    不通过就继续往前，直到找到一行完整的，把它后面的字节全部截掉。
 *
 *  为什么不能只砍到最后一个换行
 *    断电有两种样子。一种是最末尾几个字节根本没写，连换行一起没了，砍到换行就对了。
 *    另一种是换行写进去了、中间某个字节还是旧内容，这种行带着换行却是坏数据。
 *    只按换行截，坏行会被留下来，后面接上的行就永远粘在它后面。
 *
 *  影响什么
 *    只动 REC 里编号最大的那个文件，且只在上电和重挂载时跑。
 *    截断失败就保持原样，宁可多写几行，也不冒动数据的风险。
 *
 *  怎么验证
 *    g_sdlog.heal_cnt / heal_cut / heal_lines / heal_last_cut 记下修了多少。
 *    手工把卡上最新文件尾部截掉半行再上电，heal_last_cut 应等于截掉的字节数。
 *============================================================================*/

/* 从 pos 读 len 字节到 s_healbuf，返回实际读到的字节数。 */
static uint16_t Sd_HealRead(FSIZE_t pos, uint16_t len)
{
    UINT br = 0u;

    if (len > (uint16_t)SDLOG_HEAL_LINE)
    {
        len = (uint16_t)SDLOG_HEAL_LINE;
    }
    if (f_lseek(&s_fil, pos) != FR_OK)
    {
        return 0u;
    }
    if (f_read(&s_fil, s_healbuf, (UINT)len, &br) != FR_OK)
    {
        return 0u;
    }
    return (uint16_t)br;
}

/* 在 [0, end) 这段里找最后一个换行。找到返回 1，位置写进 *pos。
 * 为什么从后往前按块扫：文件可以到 4 MB，整个读进内存不现实。 */
static uint8_t Sd_HealLastNl(FSIZE_t end, FSIZE_t *pos)
{
    FSIZE_t  win_end = end;
    FSIZE_t  win_start;
    uint16_t len;
    uint16_t n;
    uint16_t i;

    while (win_end > 0u)
    {
        len = (uint16_t)SDLOG_HEAL_CHUNK;
        if (win_end < (FSIZE_t)len)
        {
            len = (uint16_t)win_end;
        }
        win_start = win_end - (FSIZE_t)len;

        n = Sd_HealRead(win_start, len);
        if (n == 0u)
        {
            return 0u;
        }
        for (i = n; i > 0u; i--)
        {
            if (s_healbuf[i - 1u] == '\n')
            {
                *pos = win_start + (FSIZE_t)(i - 1u);
                return 1u;
            }
        }
        win_end = win_start;
    }
    return 0u;
}

/* 校验一行：最后一段是十进制 CRC，前面是 16 列文本，重算 KERMIT 比对。
 * start 指向行首，len 不含行尾的 '\n'。通过返回 1。 */
static uint8_t Sd_HealLineOk(FSIZE_t start, uint16_t len)
{
    uint32_t crc_in = 0u;
    uint16_t n;
    uint16_t i;
    uint16_t comma;
    uint8_t  digits = 0u;

    if ((len == 0u) || (len > (uint16_t)SDLOG_HEAL_LINE))
    {
        return 0u;
    }
    if (Sd_HealRead(start, len) != len)
    {
        return 0u;
    }

    /* '\n' 已经在切行时去掉了，这里再把 '\r' 也去掉 */
    n = len;
    while ((n > 0u) &&
           ((s_healbuf[n - 1u] == '\r') || (s_healbuf[n - 1u] == '\n')))
    {
        n--;
    }

    /* 从后往前数是十进制数字，这一段就是 CRC 字段 */
    while (n > 0u)
    {
        char ch = s_healbuf[n - 1u];

        if ((ch < '0') || (ch > '9'))
        {
            break;
        }
        digits++;
        if (digits > 5u)
        {
            return 0u;
        }
        n--;
    }
    if ((digits == 0u) || (n == 0u) || (s_healbuf[n - 1u] != ','))
    {
        return 0u;
    }
    comma = (uint16_t)(n - 1u);

    for (i = n; i < len; i++)
    {
        char ch = s_healbuf[i];

        if ((ch >= '0') && (ch <= '9'))
        {
            crc_in = (crc_in * 10u) + (uint32_t)(ch - '0');
        }
        else
        {
            break;                    /* 数字后面只剩换行符，不属于 CRC */
        }
    }

    return (Sd_Crc16Kermit((const uint8_t *)s_healbuf, comma) == (uint16_t)crc_in)
           ? 1u : 0u;
}

/* 修复一个文件的尾部。成功返回 1，修复后的大小写进 *out_size。
 * 返回 0 表示文件打不开，调用者不能把这种情况当成"空文件"去重建。 */
static uint8_t Sd_HealTail(uint16_t no, uint32_t *out_size)
{
    FSIZE_t size;
    FSIZE_t cut;
    FSIZE_t nl;
    FSIZE_t prev;
    FSIZE_t line_start;
    uint16_t len;
    uint16_t bad  = 0u;
    uint8_t  frag = 0u;
    uint8_t  first = 1u;
    FRESULT  fr;

    *out_size = 0u;
    Sd_MakePath(no);

    fr = f_open(&s_fil, s_path, FA_OPEN_EXISTING | FA_READ | FA_WRITE);
    if (fr != FR_OK)
    {
        g_sdlog.last_fr = (uint8_t)fr;
        return 0u;
    }

    size = f_size(&s_fil);
    cut  = size;

    while (size > 0u)
    {
        if (Sd_HealLastNl(cut, &nl) == 0u)
        {
            cut  = 0u;                /* 整篇没有一个换行，一个字节都不可信 */
            frag = 1u;
            break;
        }
        /* 只有第一轮看到的才是文件真正的尾巴。
         * 后面几轮的 cut 已经被前一行"吃掉"，那时 nl+1 < cut 是正常的，
         * 再记一次就会把已经算过的坏行重复算成碎片。 */
        if ((first != 0u) && ((nl + 1u) < cut))
        {
            frag = 1u;                /* 换行后面还挂着半行，这就是断电那一刻写的 */
        }
        first = 0u;
        if (Sd_HealLastNl(nl, &prev) == 0u)
        {
            line_start = 0u;          /* 前面没有换行，这一行是表头 */
        }
        else
        {
            line_start = prev + 1u;
        }

        len = (uint16_t)(nl - line_start);
        if (line_start == 0u)
        {
            cut = nl + 1u;            /* 表头本身没有 CRC，走到这里就是最前面了 */
            break;
        }
        if (Sd_HealLineOk(line_start, len) != 0u)
        {
            cut = nl + 1u;            /* 这一行是好的，它后面的一律不要 */
            break;
        }

        bad++;
        cut = nl;                     /* 这行也不要了，接着往前看 */
        if (bad >= (uint16_t)SDLOG_HEAL_MAXBAD)
        {
            break;                    /* 坏行太多，停在最近一个换行处收手 */
        }
    }

    if (cut < size)
    {
        fr = f_lseek(&s_fil, cut);
        if (fr == FR_OK)
        {
            fr = f_truncate(&s_fil);
        }
        if (fr == FR_OK)
        {
            g_sdlog.heal_cnt++;
            g_sdlog.heal_last_cut = (uint32_t)(size - cut);
            g_sdlog.heal_cut     += (uint32_t)(size - cut);
            g_sdlog.heal_lines   += (uint32_t)(bad + ((frag != 0u) ? 1u : 0u));
        }
        else
        {
            /* 截断失败就照原样追加。宁可多写几行，也不能假装修好了。 */
            g_sdlog.last_fr = (uint8_t)fr;
            cut = size;
        }
    }

    (void)f_close(&s_fil);
    *out_size = (uint32_t)cut;
    return 1u;
}

/*==============================================================================
 *  扫 REC 目录，找已经存在的最大文件号
 *
 *  为什么上电要扫一遍
 *    重启后如果从头开始编号，会把上一轮的文件覆盖掉，那等于丢数据。
 *
 *  怎么验证
 *    连续上电三次，文件号应该递增而不是回到 1。
 *============================================================================*/
static uint16_t Sd_FindMaxNo(void)
{
    static DIR     dp;
    static FILINFO fno;
    uint16_t maxno = 0u;
    uint8_t  i;

    if (f_opendir(&dp, DIR_REC) != FR_OK)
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

        /* 名字必须是 GW + 四位数字 + .CSV */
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
            if ((ok != 0u) && (no > maxno))
            {
                maxno = no;
            }
        }
    }

    (void)f_closedir(&dp);
    return maxno;
}

/*==============================================================================
 *  写文件头
 *
 *  做什么
 *    新文件开头写一行列名，方便人眼和 PC 工具识别。
 *
 *  为什么和记录仪用同一套列名
 *    同一个解析器能吃两份文件，对比时不用换工具。
 *============================================================================*/
static uint8_t Sd_WriteHeader(void)
{
    static const char hdr[] =
        "seq,tick,press,rtc,ax,ay,az,gx,gy,gz,"
        "temp_ds,temp_chip,humi,light,vbat,sonar,crc\r\n";
    UINT    bw = 0u;
    FRESULT fr;

    fr = f_write(&s_fil, hdr, (UINT)(sizeof(hdr) - 1u), &bw);
    if ((fr != FR_OK) || (bw != (UINT)(sizeof(hdr) - 1u)))
    {
        g_sdlog.last_fr = (uint8_t)fr;
        return 0u;
    }

    fr = f_sync(&s_fil);
    if (fr != FR_OK)
    {
        g_sdlog.last_fr = (uint8_t)fr;
        return 0u;
    }

    s_file_size = 0u;
    return 1u;
}

/*==============================================================================
 *  打开（或新建）一个文件
 *
 *  做什么
 *    no 为 0 表示接着最大的那个文件往下写，否则新建一个。
 *
 *  为什么满了要换新文件而不是原地清空
 *    原地清空等于把可能还没上传的数据直接删掉。换新文件则旧的一直留着，
 *    等上传确认后才回收。
 *============================================================================*/
static uint8_t Sd_OpenFile(uint16_t no, uint8_t append)
{
    FRESULT fr;

    s_file_no = no;
    Sd_MakePath(no);

    if (append != 0u)
    {
        /* 2026-11-27 改：必须同时带 FA_READ。
         * 只写打开的文件上 f_read 会直接返回 FR_DENIED，
         * 写完回读校验就永远是失败的（实测 18/18 全错）。 */
        fr = f_open(&s_fil, s_path, FA_OPEN_EXISTING | FA_READ | FA_WRITE);
        if (fr != FR_OK)
        {
            g_sdlog.last_fr = (uint8_t)fr;
            return 0u;
        }
        /* 追加写：把写指针移到文件末尾 */
        fr = f_lseek(&s_fil, f_size(&s_fil));
        if (fr != FR_OK)
        {
            g_sdlog.last_fr = (uint8_t)fr;
            (void)f_close(&s_fil);
            return 0u;
        }
        s_file_size = (uint32_t)f_size(&s_fil);
        s_file_open = 1u;
        return 1u;
    }

    /* 同上：带上 FA_READ，回读校验才读得回来 */
    fr = f_open(&s_fil, s_path, FA_CREATE_ALWAYS | FA_READ | FA_WRITE);
    if (fr != FR_OK)
    {
        g_sdlog.last_fr = (uint8_t)fr;
        return 0u;
    }
    s_file_open = 1u;
    if (Sd_WriteHeader() == 0u)
    {
        (void)f_close(&s_fil);
        s_file_open = 0u;
        return 0u;
    }
    return 1u;
}

/*==============================================================================
 *  初始化
 *
 *  做什么
 *    挂载文件系统、建 REC 目录、找最大文件号、截掉断电残行、接着写或者换新文件。
 *
 *  为什么失败不阻塞主程序
 *    卡不在的时候设备还要继续干别的（CAN 路由、屏幕、以太网）。
 *    落盘失败只计数，不影响其它功能。
 *============================================================================*/
void SdLog_Init(void)
{
    static FILINFO fno;
    static char    drv[4];
    FRESULT  fr;
    uint16_t maxno;
    uint32_t keep;

    g_sdlog.stage = 1u;

    /* 2026-11-27 加：打开 DWT 周期计数器。
     * 为什么要它：SD 传输期间关中断，SysTick 也停，HAL_GetTick() 不走，
     * 用它测不出临界区长度。DWT 是硬件计数器，关中断照样走。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    (void)FATFS_LinkDriver(&SD_Driver, drv);

    fr = f_mount(&s_fs, "0:", 1);
    g_sdlog.last_fr = (uint8_t)fr;
    if (fr != FR_OK)
    {
        g_sdlog.mounted = 0u;
        g_sdlog.stage   = 2u;
        return;
    }
    g_sdlog.mounted = 1u;

    fr = f_mkdir(DIR_REC);
    if ((fr != FR_OK) && (fr != FR_EXIST))
    {
        g_sdlog.last_fr = (uint8_t)fr;
        g_sdlog.stage   = 3u;
        return;
    }

    maxno = Sd_FindMaxNo();

    if (maxno == 0u)
    {
        (void)Sd_OpenFile(1u, 0u);
    }
    else
    {
        Sd_MakePath(maxno);
        if ((f_stat(s_path, &fno) == FR_OK) &&
            ((uint32_t)fno.fsize < SDLOG_FILE_MAX))
        {
            /* 2026-11-27 加 selfheal：先截掉断电残行，再往后接。
             * 为什么必须先截：残行没有行尾，接上去就和下一行粘成一行，
             * 之后每一行的列数和 CRC 全歪，而所有计数器都是绿的。 */
            keep = (uint32_t)fno.fsize;
            if ((Sd_HealTail(maxno, &keep) != 0u) && (keep == 0u))
            {
                (void)Sd_OpenFile(maxno, 0u);              /* 全被截掉：重建表头 */
            }
            else
            {
                (void)Sd_OpenFile(maxno, 1u);              /* 没写满，接着写 */
            }
        }
        else
        {
            (void)Sd_OpenFile((uint16_t)(maxno + 1u), 0u); /* 写满了，换新号 */
        }
    }

#ifdef SDLOG_INJECT_TORN_TEST
    {
        UINT bw2 = 0u;
        static const char torn[] =
            "999999,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1";

        /* 36 字节，没有换行，正好是"断电时只写了半行"的样子 */
        (void)f_write(&s_fil, torn, (UINT)(sizeof(torn) - 1u), &bw2);
        (void)f_sync(&s_fil);
        (void)f_close(&s_fil);
        s_file_open = 0u;

        for (;;)
        {
            /* 停住，不再写任何东西，保证残行就留在文件尾巴上 */
        }
    }
#endif

    g_sdlog.file_no = s_file_no;
    g_sdlog.stage   = 0xEEu;
}

/*==============================================================================
 *  收到一帧：只搬字段和计数
 *
 *  做什么
 *    按 ID 把五帧各自的值存进 s_cur，收到 0x105 时判定一行是否完整。
 *
 *  为什么一行必须以 0x105 结束
 *    五帧独立发、路上可能丢，网关必须知道"哪一帧是这一行的最后一个"。
 *    记录仪按升序 ID 连发，0x105 是最大的，所以它就是天然的行尾标记。
 *
 *  为什么要检查"五帧各一次"
 *    少一帧会用到上一轮的旧值；多一帧说明上一轮的行尾丢了、边界已经错乱。
 *    两种情况都会拼出看着像真的、其实全歪的行。宁可不写，也不写错。
 *
 *  怎么验证
 *    g_sdlog.row_ok 每秒涨 10、row_bad 保持 0。故意拔一路线，row_bad 会涨。
 *============================================================================*/
void SdLog_OnFrame(uint32_t id, const uint8_t *d, uint8_t dlc)
{
    const PtFrameSeed_t *fr;
    uint8_t i;

    if ((d == NULL) || (dlc < 8u))
    {
        return;
    }

    /* ★ 2026-11-28 改：五个 case 换成查种子表
     * 做什么：按 CAN ID 找帧，再把该帧每个字段按通道种子写进 s_cur
     * 为什么：把“哪个字节是哪一列”集中到 gw_pt_seed.c，PC 侧才能从同一份常量导出 DEV.TXT
     * 影响什么：字段值、计数、攒行判定与改前逐字节相同；不在表里的 ID 直接返回
     * 怎么验证：pt_verify.py 拉卡上 CSV 逐行复算 CRC，并与基线比对 */
    fr = Pt_SeedFrameOf((uint16_t)id);
    if (fr == NULL)
    {
        return;
    }
    if (dlc < fr->dlc)
    {
        return;
    }

    s_cnt[fr->cnt_idx]++;

    for (i = 0u; i < fr->ch_cnt; i++)
    {
        const PtChSeed_t *ch = &g_pt_ch[fr->ch_first + i];

        if (ch->sd_off == PT_SD_OFF_NONE)
        {
            continue;
        }
        Pt_SeedStoreSd((uint8_t *)&s_cur + ch->sd_off, ch->sd_type,
                       Pt_SeedExtract(d, ch->off, ch->type), ch->sd_mul);
    }

    /* 行尾判定与改前同一段逻辑：五帧各一次才成行，多一次少一次都丢弃 */
    if (fr->role != PT_ROLE_ROWEND)
    {
        return;
    }

    if ((s_cnt[0] == 1u) && (s_cnt[1] == 1u) && (s_cnt[2] == 1u) &&
        (s_cnt[3] == 1u) && (s_cnt[4] == 1u))
    {
        uint8_t next = (uint8_t)(s_q_head + 1u);

        /* 必须是严格小于：差 ROWQ 时 head 和 tail 会落到同一个槽，
         * 那就是覆盖未读数据。容量按 ROWQ-1 算。 */
        if ((uint8_t)(next - s_q_tail) < SDLOG_ROWQ)
        {
            s_q[s_q_head % SDLOG_ROWQ] = s_cur;
            __DMB();
            s_q_head = next;
            g_sdlog.row_ok++;
        }
        else
        {
            g_sdlog.row_overrun++;
        }
    }
    else
    {
        g_sdlog.row_bad++;
    }

    for (i = 0u; i < 5u; i++)
    {
        s_cnt[i] = 0u;
    }
}

/*==============================================================================
 *  断链恢复：重新初始化 SD 卡
 *
 *  做了什么
 *    关文件、卸挂载、重跑一遍卡识别、重新挂载、接着写原来那个文件。
 *
 *  为什么必须自己做
 *    SDIO 一次传输出错之后，FatFs 和 HAL 两边都带着坏状态，
 *    之后每次写都直接失败，靠原样重试是恢复不了的。
 *    现场设备没人去按复位键，只能自己救自己。
 *
 *  怎么验证
 *    flush_err 涨一次之后 flush_ok 应该重新开始涨，卡上数据接着往下写。
 *============================================================================*/
static void Sd_Remount(void)
{
    if (s_file_open != 0u)
    {
        (void)f_close(&s_fil);
        s_file_open = 0u;
    }

    /* 只作废卷登记，不碰硬件。
     * 已经 f_sync 过的批都安全，最多丢最后没 sync 的那一批。
     * 这一招是照抄记录仪 task_sd.c 的 sd_unmount_force()。 */
    (void)f_mount(NULL, "0:", 0);

    g_sdlog.remount_cnt++;
    g_sdlog.mounted = 0u;
}

/*==============================================================================
 *  重新挂载（失败后由主循环反复尝试）
 *
 *  做了什么
 *    f_mount 到 "0:"，成功就建目录、重新打开原来的文件。
 *
 *  为什么重挂就够了，不用手动重跑 BSP_SD_Init
 *    f_mount 内部会调 disk_initialize，那里面就是 BSP_SD_Init()，
 *    卡识别和 HAL 状态机会一起重置。手动再调一次是重复劳动。
 *
 *  为什么要限流
 *    一次卡识别上百毫秒，每秒来一次会把主循环拖死。
 *============================================================================*/
static uint8_t Sd_MountTry(void)
{
    if ((HAL_GetTick() - s_last_recover) < 5000u)
    {
        return 0u;
    }
    s_last_recover = HAL_GetTick();

    if (f_mount(&s_fs, "0:", 1) != FR_OK)
    {
        g_sdlog.flush_stage = 5u;
        g_sdlog.mounted     = 0u;
        return 0u;
    }

    (void)f_mkdir(DIR_REC);
    g_sdlog.mounted = 1u;

    /* 重挂载也补一次 selfheal：卡被拔掉又插回时，写了一半的那行还在文件尾。
     * 不截就会把下一行接在残行后面，拼出一行永远过不了 CRC 的数据。 */
    {
        uint32_t keep32 = 0u;

        if ((Sd_HealTail(s_file_no, &keep32) != 0u) && (keep32 == 0u))
        {
            if (Sd_OpenFile(s_file_no, 0u) != 0u)
            {
                return 1u;            /* 截成空文件：按新文件重建表头 */
            }
        }
    }

    if (Sd_OpenFile(s_file_no, 1u) == 0u)
    {
        (void)Sd_OpenFile((uint16_t)(s_file_no + 1u), 0u);
    }
    return 1u;
}

/*==============================================================================
 *  ★ 带计时的 f_lseek
 *
 *  做什么：包一层 f_lseek，记累计耗时、最大耗时和调用次数。
 *
 *  为什么：FF_USE_FASTSEEK 光打开宏不会变快 —— 快路径要求 fp->cltbl 非空，
 *    而簇链映射表要应用自己给（4 MB 文件按 4 KB 簇约 4 KB RAM）。值不值，
 *    只看 f_lseek 的实际耗时：max < 1 ms 说明线性扫簇链不是瓶颈，映射表就不做。
 *
 *  影响什么：每次多读两次 DWT->CYCCNT（微秒级），不改 lseek 的行为。
 *
 *  怎么验证：SDS 回包里的 sk=<累计微秒>/<单次最大微秒>。
 *============================================================================*/

static FRESULT Sd_SeekTimed(FSIZE_t pos)
{
    uint32_t t0 = DWT->CYCCNT;
    FRESULT  fr = f_lseek(&s_fil, pos);
    uint32_t dt = (DWT->CYCCNT - t0) / 168u;   /* 168MHz ⇒ 微秒 */

    if (dt > g_sd_seek_max_us)
    {
        g_sd_seek_max_us = dt;
    }
    g_sd_seek_sum_us += dt;
    g_sd_seek_cnt++;

    return fr;
}
/*==============================================================================
 *  落盘
 *
 *  做什么
 *    把 s_buf 里攒的文本写进卡，并 f_sync 保证真的落下去。
 *
 *  为什么不是每行都写
 *    SD 写最坏 250 毫秒。10 Hz 每行一写等于把主循环占掉四分之一，
 *    而且每次都要同步，卡会累死。攒十行写一次正好是一秒一次。
 *============================================================================*/
uint8_t SdLog_Flush(void)
{
    UINT    bw = 0u;
    FRESULT fr;
    FSIZE_t pos;

    if (s_buf_len == 0u)
    {
        return 1u;
    }
    if (s_file_open == 0u)
    {
        /* 文件没打开就没法写。缓冲留着，等重挂把文件重新打开再写。 */
        g_sdlog.flush_stage = 4u;
        (void)Sd_MountTry();
        return 0u;
    }

    /* 记下这次写的起点。f_write 失败时我们不知道它到底写进去多少字节，
     * 不回退就重试会在半行处续写，写出"两行粘在一起"的坏行
     * （2026-11-27 在 0:\REC\GW0001.CSV 第 1890 行抓到过一次）。 */
    pos = f_tell(&s_fil);

    /* 2026-11-27 实验：SD 传输期间关中断。
     * 目的：确认 TX_UNDERRUN 是不是被中断抢占导致的。
     * 做法：f_write / f_sync 分开计时，最长一次也记下来，
     *   如果关中断确实把 flush_err 压到 0，说明根因就是抢占；
     *   同时用 max_write_ms / max_sync_ms 判断这个临界区到底能不能长期用。 */
    {
        uint32_t t0;
        uint32_t dt;

        t0 = DWT->CYCCNT;
        fr = f_write(&s_fil, s_buf, (UINT)s_buf_len, &bw);
        dt = (DWT->CYCCNT - t0) / 168u;   /* 168MHz ⇒ 微秒 */

        if (dt > g_sdlog.max_write_ms)
        {
            g_sdlog.max_write_ms = dt;
        }
        g_sdlog.sum_write_ms += dt;
    }
    if ((fr != FR_OK) || (bw != (UINT)s_buf_len))
    {
        (void)f_lseek(&s_fil, pos);     /* 退回去，这一块下次从头重写 */

        g_sdlog.last_fr     = (uint8_t)fr;
        g_sdlog.flush_stage = 2u;
        g_sdlog.flush_err++;
        Sd_SnapHalError();

        /* 一次瞬时错误不该赔上十行，先重试两次。
         * 三次都失败就认栽：丢掉这一批、记账、卸载等下一轮重挂。
         * 这套"连击计数 + 卸载 + 顶上重挂"是照抄记录仪 task_sd.c 的。 */
        if (++s_retry >= 3u)
        {
            s_retry    = 0u;
            s_buf_len  = 0u;
            s_buf_rows = 0u;
            g_sdlog.loss_write++;
            Sd_Remount();
        }
        return 0u;
    }

    {
        uint32_t t0;
        uint32_t dt;

        t0 = DWT->CYCCNT;
        fr = f_sync(&s_fil);
        dt = (DWT->CYCCNT - t0) / 168u;   /* 168MHz ⇒ 微秒 */

        if (dt > g_sdlog.max_sync_ms)
        {
            g_sdlog.max_sync_ms = dt;
        }
        g_sdlog.sum_sync_ms += dt;
        g_sdlog.flush_cnt_crit++;
    }

    if (fr != FR_OK)
    {
        /* f_write 返回成功不代表落盘，数据还在 FatFs 的扇区缓冲里。
         * sync 失败同样退回到起点重写：同一位置写同样的字节是幂等的。 */
        (void)f_lseek(&s_fil, pos);

        g_sdlog.last_fr     = (uint8_t)fr;
        g_sdlog.flush_stage = 3u;
        g_sdlog.flush_err++;
        Sd_SnapHalError();

        if (++s_retry >= 3u)
        {
            s_retry    = 0u;
            s_buf_len  = 0u;
            s_buf_rows = 0u;
            g_sdlog.loss_write++;
            Sd_Remount();
        }
        return 0u;
    }

    /* 2026-11-27 加：写完立刻回读，逐字节比对。
     * 做什么：把刚写的 s_buf_len 个字节再读回来，和内存里的原文比。
     * 为什么：卡上有 11% 的行少/多了一个逗号，而 flush_err 一直是 0 ——
     *   计数器只能证明"写了多少字节"，证明不了"写对了没有"。
     *   回读不一致 ⇒ 问题在写路径（DMA/FatFs）；回读一致 ⇒ 问题在卡或拔卡过程。
     * 影响什么：每次落盘多一次读，约 3 ms；查清楚后可以把这段关掉。
     * 怎么验证：selfcheck_err 应为 0；不为 0 时 selfcheck_first 指出第几个字节坏。
     */
    if (s_sc_skip == 0u)
    {
        UINT br2 = 0u;

        s_sc_skip = (uint16_t)(SDLOG_SELFCHECK_EVERY - 1u);   /* 之后跳过 N-1 批 */

        if ((Sd_SeekTimed(pos) == FR_OK) &&
            (f_read(&s_fil, s_check, (UINT)s_buf_len, &br2) == FR_OK) &&
            (br2 == (UINT)s_buf_len))
        {
            if (memcmp(s_buf, s_check, (size_t)s_buf_len) == 0u)
            {
                g_sdlog.selfcheck_ok++;
            }
            else
            {
                uint16_t k;

                uint16_t badn = 0u;

                g_sdlog.selfcheck_err++;
                g_sdlog.selfcheck_len = s_buf_len;
                for (k = 0u; k < s_buf_len; k++)
                {
                    if (s_buf[k] != s_check[k])
                    {
                        badn++;
                        if (g_sdlog.selfcheck_first == 0u)
                        {
                            g_sdlog.selfcheck_first = k;
                            g_sdlog.selfcheck_exp = (uint32_t)(uint8_t)s_buf[k];
                            g_sdlog.selfcheck_got = (uint32_t)(uint8_t)s_check[k];
                        }
                    }
                }
                g_sdlog.selfcheck_badn = badn;
            }
        }
        else
        {
            g_sdlog.selfcheck_err++;
        }

        (void)Sd_SeekTimed(f_size(&s_fil));      /* 读校验不改变写位置 */
    }
    else
    {
        s_sc_skip--;
    }

    s_retry = 0u;

    s_file_size += (uint32_t)bw;
    g_sdlog.bytes_total += (uint32_t)bw;
    g_sdlog.flush_ok++;

    s_buf_len  = 0u;
    s_buf_rows = 0u;

    /* 文件满了就换下一个号，旧文件留着等上传确认 */
    if (s_file_size >= SDLOG_FILE_MAX)
    {
        (void)f_close(&s_fil);
        s_file_open = 0u;
        (void)Sd_OpenFile((uint16_t)(s_file_no + 1u), 0u);
    }

    return 1u;
}

/*==============================================================================
 *  主循环调用：把队列里的行拼成文本
 *
 *  做什么
 *    每次取一行，拼成 17 列文本放进缓冲，够十行就落盘。
 *
 *  为什么这里不做任何等待
 *    主循环还要跑 LVGL 刷屏和 W5500 的 TCP 处理，
 *    这里一旦死等，屏幕就会卡住。落盘失败只计数，下十行接着试。
 *============================================================================*/
void SdLog_Poll(void)
{
    int      n;
    uint16_t crc;
    SdRow_t  row;

    if (s_q_tail == s_q_head)
    {
        /* 队列空了：攒不满十行的尾巴等半秒再写。
         * 不加这个半秒判断的话，主循环每毫秒进来一次，每行都会单独写一次卡，
         * 等于把 SD 写的最坏 250 毫秒摊到每一行上。 */
        if ((s_buf_rows != 0u) &&
            ((HAL_GetTick() - s_last_row_tick) >= 500u))
        {
            (void)SdLog_Flush();
        }
        return;
    }

    /* 缓冲里已经攒满十行却写不进去，就先别取新行：
     * 一直往满缓冲里塞会越界。行还留在队列里，等落盘恢复后再取。
     * 这里不计数：真正丢行是队列环形溢出，那个计在 SdLog_OnFrame 里。
     * （2026-11-27 修正：原先在这里加 row_overrun，结果把"这轮没取"也算成
     *   "丢了一行"，30 秒虚报 293 行，实际一行没丢。） */
    if ((s_buf_rows >= SDLOG_FLUSH_ROWS) && (SdLog_Flush() == 0u))
    {
        return;
    }

    row = s_q[s_q_tail % SDLOG_ROWQ];
    __DMB();
    s_q_tail++;
    s_last_row_tick = HAL_GetTick();

    n = sprintf(&s_buf[s_buf_len], SDLOG_COL_FMT,
                (unsigned long)row.seq,
                (unsigned long)row.tick,
                (unsigned long)row.press10,
                (unsigned long)row.rtc,
                (int)row.ax, (int)row.ay, (int)row.az,
                (int)row.gx, (int)row.gy, (int)row.gz,
                (int)row.temp_ds, (int)row.temp_chip,
                (unsigned)row.humi, (unsigned)row.light,
                (unsigned)row.vbat, (unsigned)row.sonar);

    crc = Sd_Crc16Kermit((const uint8_t *)&s_buf[s_buf_len], (uint16_t)n);
    n += sprintf(&s_buf[s_buf_len + n], ",%u\r\n", (unsigned)crc);

    s_buf_len = (uint16_t)(s_buf_len + (uint16_t)n);
    s_buf_rows++;
    g_sdlog.file_no = s_file_no;

    if ((s_buf_rows >= SDLOG_FLUSH_ROWS) ||
        ((uint16_t)(s_buf_len + SDLOG_LINE_MAX) > (uint16_t)SDLOG_BUF_SIZE))
    {
        (void)SdLog_Flush();
    }
}
