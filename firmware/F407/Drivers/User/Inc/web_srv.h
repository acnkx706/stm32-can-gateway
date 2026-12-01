#ifndef __WEB_SRV_H
#define __WEB_SRV_H

/*==============================================================================
 *  HTTP 服务器（W5500 socket 2~4，端口 80）
 *
 *  ★ 做什么
 *    在 TCP 之上实现一个最小 HTTP 服务器，浏览器访问能看六块只读页面：
 *    状态总览、网络、总线与协议、设备表、上行、诊断日志。
 *    首页是约 38 KB 的单文件 HTML，放 Flash 常量；数据走 /api/status 等
 *    JSON 接口，页面每秒刷新一次。
 *
 *  ★ 为什么不用 ioLibrary 自带的 httpServer
 *    那套库是给静态文件设计的：reg_httpServer_webContent() 在注册时就用
 *    strlen 把长度定死；而且内部用 malloc 分配文件名。
 *    本工程只读、没有 malloc 空间，自己写两百行反而更直接。
 *
 *  ★ 影响什么
 *    占 socket 2~4，三个 socket 各 2 KB 收发缓冲。
 *    大页面按 getSn_TX_FSR 分块发，正文不进 RAM；主循环不被阻塞。
 *
 *  ★ 怎么验证
 *    电脑浏览器打开 http://192.168.1.100/ ，六个标签页都能出数并每秒刷新；
 *    串口打印 "[WEB] GET /api/status" 和每次响应的字节数。
 *============================================================================*/

#include <stdint.h>

/* ★ HTTP 标准端口 */
#define WEB_SRV_PORT     80u

/* ★ 打开 socket 2~4 并在 80 端口监听
 *    返回 0 = 成功，-1 = socket 打开失败，-2 = listen 失败 */
int8_t Web_SrvInit(void);

/* ★ 只重开 socket 2~4（2026-11-30 加，自愈用）
 *   返回真正 listen 成功的个数（0~3），0 表示失败 */
int8_t Web_SrvReopen(void);

/* ★ 状态机轮询，必须由主循环定期调用
 *    内部自限速 2 ms，一次请求处理完就主动关连接 */
void Web_SrvPoll(void);

extern volatile uint32_t g_web_req_cnt;      /* 累计处理的请求数 */
extern volatile uint32_t g_web_rx_bytes;     /* 累计收到字节 */
extern volatile uint32_t g_web_tx_bytes;     /* 累计发出字节 */
extern volatile uint8_t  g_web_busy;         /* 1 = 正在发响应 */

#endif /* __WEB_SRV_H */
