#include "gw_cfg.h"

#include <stddef.h>

#define CFG_READ_FAIL  0xFFFFu

/*==============================================================================
 *  配置文本行读取
 *
 *  做了什么
 *    逐字节 f_read，攒到换行为止；CR 直接丢弃，所以 CRLF 和裸 LF 都能读。
 *
 *  为什么逐字节读
 *    配置只在启动时读一次，文件几 KB，多几百微秒无所谓；
 *    换成整块缓存的版本要每个文件多一个静态缓冲和“上次剩余字节”状态，
 *    P0 先不背这个复杂度。
 *
 *  影响什么
 *    超过 cap 的行会一直吃到换行再返回失败，调用者能知道“这行太长”，
 *    不会拿到半行去解析。
 *============================================================================*/
uint16_t Cfg_ReadLine(FIL *fp, char *buf, uint16_t cap)
{
    UINT     br;
    uint16_t n = 0u;
    char     ch;

    if ((fp == NULL) || (buf == NULL) || (cap < 2u))
    {
        return CFG_READ_FAIL;
    }

    for (;;)
    {
        if ((f_read(fp, &ch, 1u, &br) != FR_OK) || (br != 1u))
        {
            /* EOF：这一行还没开始就是文件末；否则把最后一行交出去 */
            if (n == 0u)
            {
                return CFG_READ_FAIL;
            }
            break;
        }

        if (ch == '\n')
        {
            break;
        }
        if (ch == '\r')
        {
            continue;
        }

        if (n >= (uint16_t)(cap - 1u))
        {
            /* 这一行太长：吃到行尾，把整行丢掉，不返回截断内容 */
            while ((f_read(fp, &ch, 1u, &br) == FR_OK) && (br == 1u) &&
                   (ch != '\n'))
            {
            }
            return CFG_READ_FAIL;
        }

        buf[n] = ch;
        n++;
    }

    buf[n] = '\0';
    return n;
}
