#ifndef __GW_CFG_H
#define __GW_CFG_H

/*==============================================================================
 *  配置文本行读取（P0 只提供函数，尚未接入任何调用点）
 *
 *  做什么
 *    从已打开的 FatFs 文件里读一行，去掉 CR/LF，末尾补 NUL。
 *
 *  为什么自己写而不用 f_gets
 *    ffconf.h 里 FF_USE_STRFUNC = 0，FatFs 没有 f_gets/f_puts。
 *    将来 DEV.TXT 与 NET.TXT 都要按行解析，所以抽成一个公共函数，
 *    避免两处各写一套攒行代码。
 *
 *  影响什么
 *    P0 阶段没有任何调用者，只编进固件占几十字节 .text；
 *    不新增读卡路径，也不改变现有 CSV 读写。
 *
 *  怎么验证
 *    单独喂一个 CRLF 文本文件：应逐行返回，空行返回 0，EOF 返回 0xFFFF。
 *============================================================================*/

#include <stdint.h>
#include "ff.h"

/* ★ 读一行
 *  · 返回该行长度（不含 CR/LF），空行返回 0
 *  · 返回 0xFFFF 表示 EOF、读卡失败、参数非法或这一行超出 cap
 *  · cap 含结尾 NUL，至少为 2
 */
uint16_t Cfg_ReadLine(FIL *fp, char *buf, uint16_t cap);

#endif /* __GW_CFG_H */
