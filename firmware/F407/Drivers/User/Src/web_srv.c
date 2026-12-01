/**
  ******************************************************************************
  * @file    web_srv.c
  * @brief   HTTP 服务器（W5500 socket 2~4，端口 80，页面存在 Flash 里）
  ******************************************************************************
  * ★ 做什么
  *   socket 2~4 同时监听 80 端口，可以同时服务三个浏览器连接。
  *   首页是约 38 KB 的单文件 HTML（HTML/CSS/JS 全内联），编译进 Flash 后
  *   分成 20 块；每次请求先发响应头，再按 W5500 的 2 KB 发送缓冲分块发正文。
  *   实时数值由页面脚本每秒到 /api/status 等只读接口取一次。
  *
  * ★ 为什么页面放 Flash 而不是每次拼
  *   拼一次要占几十 KB RAM，而整块板子只剩约 3.5 KB。页面本身不会变，
  *   放 Flash 后正文零 RAM 拷贝，改页面只要重新生成 web_page.c 再烧一次。
  *
  * ★ 影响什么
  *   占 socket 2~4（3 个），每个 2 KB 收发缓冲；正文分块发送，不阻塞主循环。
  *   一个 socket 只能扛一条连接，所以并发上限是 3。
  *
  * ★ 怎么验证
  *   浏览器打开 http://192.168.1.100/ 能看到六块页面并每秒刷新；
  *   GET / 的 Content-Length 等于 web_page.h 的 WEB_PAGE_LEN；
  *   串口打印 [WEB] sX page ... streaming 和 page body sent。
  ******************************************************************************
  */

#include <string.h>

#include "web_srv.h"
#include "w5500_port.h"
#include "usart.h"
#include "main.h"

/* 2026-11-30 加：/api/status 要报栈水位和堆余量，读的是 FreeRTOS 的运行期统计。
 * 这两个头只提供类型和 API 声明，不占 RAM，也不在 Web 路径里创建任何对象。 */
#include "FreeRTOS.h"
#include "task.h"
#include "modbus_tcp.h"
#include "net_tcp.h"        /* 2026-11-24：POST 认证要用 NET_TCP_TOKEN，2026-11-30 加 TRACE 只读接口 */

/* 2026-11-30 加：六块只读页面的数据来源，全部是现成模块的只读接口 */
#include "can_gw.h"
#include "gw_dev.h"
#include "net_up.h"
#include "link_esp.h"
#include "tof.h"
#include "web_page.h"

#include "wizchip_conf.h"
#include "socket.h"

/* ★ socket 分配（2026-11-30 改，W5500 只有 8 个，全占满）
 *   0 命令通道 5000、1 Modbus 502、2~4 HTTP 80、
 *   5 UDP 5002 发现应答（net_tcp.c 的 Net_DiscoveryPoll）、
 *   6 预留空闲，不许随便占（再加服务先看发现协议文档的 socket 预算一节）、
 *   7 上行补传 5001。
 * 为什么 HTTP 从 5 个降到 3 个：发现协议要一个 UDP socket，只能从 HTTP 里腾；
 *   3 个够一个浏览器刷新页面加一个 API 轮询，验收时按 3 个回归。
 * 怎么验证：/api/net 的 s[] 里 5 是 DISC、6 是 RESERVED；GET / 仍能取到 38459 字节。 */
#define WEB_SN_FIRST    2u
#define WEB_SN_COUNT    3u

/* ★ 轮询间隔，单位毫秒
 *    每毫秒只轮询一个 socket，三个轮流来，每个约 3 毫秒访问一次。
 *    这样 SPI 负载和 socket 数量无关，加 socket 不会加重总线压力 */
#define WEB_POLL_MS     1u

/* ★ 每个 socket 的请求缓冲
 *    Chrome 的 GET 请求带 User-Agent 和 Accept，大约 500 字节，
 *    留 512 勉强够，这里放到 640 保险 */
#define WEB_RX_BUF      640u

/* ★ 整帧发送缓冲，必须小于 socket 的 2 KB 发送缓冲 */
#define WEB_TX_BUF      2000u

/* ★ JSON 缓冲，一百来字节够用 */
/* ★ 2026-11-24 审计修：192 -> 320
 * · 今天补了 8 个 JSON 键（vb/lx/ax/ay/az/gx/gy/gz），按典型值已经 161 字节，
 *   只剩 31 字节余量；参数区写成 5 位数、计数再涨几位就顶爆
 * · 320 给到一倍余量，代价只有 128 字节 RAM
 */
#define WEB_JSON_BUF    320u

/* ★ 2026-11-30 加：大响应分块发送
 *
 * 为什么必须有
 *   W5500 每个 socket 的发送缓冲只有 2 KB，新首页约 38 KB，一次 send 不可能发完。
 *   web_srv.c 原来所有响应都压在 2 KB 以内，所以没暴露这个问题。
 *
 * 怎么分
 *   响应头一次发完（约 120 字节），正文每次最多 1 KB，从 Flash 直接 send；
 *   发到芯片缓冲满就等下一圈 Web_SrvPoll，绝不在这里死等。
 *
 * 数字来源
 *   2 KB 来自 W5500 默认 socket 缓冲配置；1 KB 是给它留一半余量的发送粒度。
 */
#define WEB_JSON_OFF        192u    /* s_tx 前 192 字节留给响应头 */
#define WEB_STREAM_CHUNK    1024u   /* 每次最多写进 W5500 的字节数 */
#define WEB_STREAM_TIMEOUT_MS 15000u /* 浏览器不读时最多占 socket 15 秒 */

/* ★ 型号与板卡名（版本号在 net_tcp.h，网页和发现应答共用一份）
 * 为什么版本不在这里：UDP 5002 发现应答也要报版本，两处各写一份必然漂移。
 * 构建日期用编译器内置的 __DATE__ / __TIME__，不手填。 */
#define GW_MODEL_NAME   "F407 Industrial CAN Gateway"
#define GW_BOARD_NAME   "STM32F407ZGT6"

/* ★ HTTP 状态行 */
#define WEB_HDR_OK      "HTTP/1.1 200 OK\r\n"
#define WEB_HDR_400     "HTTP/1.1 400 Bad Request\r\n"
#define WEB_HDR_404     "HTTP/1.1 404 Not Found\r\n"
#define WEB_HDR_500     "HTTP/1.1 500 Internal Server Error\r\n"
#define WEB_HDR_204     "HTTP/1.1 204 No Content\r\n"



volatile uint32_t g_web_req_cnt  = 0u;
volatile uint32_t g_web_rx_bytes = 0u;
volatile uint32_t g_web_tx_bytes = 0u;
volatile uint8_t  g_web_busy     = 0u;

/* ★ 每个 socket 各自一份状态
 *    · 请求缓冲必须分开，不然两个连接同时收到数据会互相踩
 *    · drain 表示响应已交给芯片、等发送缓冲排空后再关连接 */
typedef struct
{
    uint8_t  rx[WEB_RX_BUF];
    uint16_t rx_len;
    uint8_t  drain;
    uint8_t  closed_cnt;
    uint32_t closed_tick;
    uint32_t reopen_tick;

    /* 2026-11-30 加：首页正文分块发送进度
     * · stream 为 1 时 rx 不再收新请求，只往 W5500 写正文
     * · stream_tick 同时给"发送排空超时"用，浏览器不读就主动断开 */
    uint8_t  stream;
    uint16_t stream_off;
    uint32_t stream_tick;
} Web_Chan_t;

static Web_Chan_t s_ch[WEB_SN_COUNT];

/* 发送缓冲和 JSON 缓冲共用一份
 * 每次只处理一个 socket 的请求，处理完立刻 send，不会互相覆盖 */
static uint8_t s_tx[WEB_TX_BUF];
static uint8_t s_json[WEB_JSON_BUF];

/* 拼字符串的当前输出目标 */
static uint8_t *s_out;
static uint16_t s_out_max;
static uint16_t s_len;

/* ─────────────────── 拼字符串的工具函数 ─────────────────── */

/* ★ 2026-11-24 审计修：溢出要能被发现
 * · 原来悄悄截断，JSON 少一个右花括号就变成非法，网页和上位机同时停止刷新，
 *   设备侧却什么都不会报 —— 这种"安静的错误"最难查
 * · 加一个标志，Web_BuildJson 之后由调用方检查并回 500
 */
static uint8_t s_json_overflow;

static void CatCh(char c)
{
    if (s_len < (uint16_t)(s_out_max - 1u))
    {
        s_out[s_len++] = (uint8_t)c;
        s_out[s_len] = 0u;
    }
    else
    {
        s_json_overflow = 1u;
    }
}

static void Cat(const char *s)
{
    while (*s != '\0')
    {
        CatCh(*s);
        s++;
    }
}

static void CatDigit(uint8_t d)
{
    CatCh((char)('0' + (d % 10u)));
}

/* ★ 无符号整数转十进制，先取个位倒存再倒着输出 */
static void CatU32(uint32_t v)
{
    char tmp[11];
    uint8_t n = 0u;

    if (v == 0u)
    {
        CatDigit(0u);
        return;
    }

    while ((v > 0u) && (n < 10u))
    {
        tmp[n] = (char)('0' + (v % 10u));
        v /= 10u;
        n++;
    }

    while (n > 0u)
    {
        n--;
        CatCh(tmp[n]);
    }
}

/* ★ 放大 100 倍的定点数，1893 输出成 18.93 */
static void CatFix2(int32_t v)
{
    uint32_t a;

    if (v < 0)
    {
        Cat("-");
        a = (uint32_t)(-v);
    }
    else
    {
        a = (uint32_t)v;
    }

    CatU32(a / 100u);
    Cat(".");
    CatDigit((uint8_t)((a / 10u) % 10u));
    CatDigit((uint8_t)(a % 10u));
}

/* ★ 放大 10 倍的定点数，426 输出成 42.6 */
static void CatFix1(int32_t v)
{
    uint32_t a;

    if (v < 0)
    {
        Cat("-");
        a = (uint32_t)(-v);
    }
    else
    {
        a = (uint32_t)v;
    }

    CatU32(a / 10u);
    Cat(".");
    CatDigit((uint8_t)(a % 10u));
}

/* ★ 气压是 32 位，拆在寄存器 2 和 3 里，高字在前 */
/* ★ 输出一个有符号整数（2026-11-24 加）
 * · CatU32 只认无符号，加速度是 int16，直接传进去会变成 65xxx
 * · 只是给负号开个口，正数仍走 CatU32
 */
static void CatS32(int32_t v)
{
    if (v < 0)
    {
        CatCh('-');
        v = -v;
    }

    CatU32((uint32_t)v);
}

/* ★ 2026-11-30 加：JSON 输出的小工具
 *
 * 做什么
 *   补上十六进制、IP、MAC、字符串转义，以及把 s_tx 后半段当 JSON 缓冲用的入口。
 *
 * 为什么不用 snprintf
 *   net_tcp.c 的 FWD_TX_MAX 经验已经证明：被截断时 snprintf 返回"想要多长"，
 *   照着返回值累加偏移会越界。这里的 CatCh 在写之前查边界，溢出只置标志。
 *
 * 影响什么
 *   只读写 s_tx 和 s_len、s_json_overflow，不新增 RAM。
 *
 * 怎么验证
 *   各 JSON 接口的字节数应与浏览器收到的响应体长度一致；溢出时回 500，不发半截 JSON。
 */
static void CatHex8(uint32_t v)
{
    uint8_t n = (uint8_t)(v & 0x0Fu);

    CatCh((char)((n < 10u) ? ('0' + n) : ('A' + n - 10u)));
}

static void CatHexByte(uint32_t v)
{
    uint8_t n = (uint8_t)((v >> 4) & 0x0Fu);

    CatCh((char)((n < 10u) ? ('0' + n) : ('A' + n - 10u)));
    CatHex8(v);
}

/* 固定 8 位十六进制，给 96 位 UID 用 */
static void CatHex32(uint32_t v)
{
    CatHexByte((v >> 24) & 0xFFu);
    CatHexByte((v >> 16) & 0xFFu);
    CatHexByte((v >> 8) & 0xFFu);
    CatHexByte(v & 0xFFu);
}

/* 字符串进 JSON：引号、反斜杠、控制字符必须转义，否则页面 JSON.parse 直接失败 */
static void CatJStr(const char *s)
{
    CatCh('"');

    while ((s != 0) && (*s != '\0'))
    {
        unsigned char c = (unsigned char)(*s);

        s++;

        if ((c == (unsigned char)'"') || (c == (unsigned char)'\\'))
        {
            CatCh('\\');
            CatCh((char)c);
        }
        else if (c < 0x20u)
        {
            Cat("\\u00");
            CatHexByte((uint32_t)c);
        }
        else
        {
            CatCh((char)c);
        }
    }

    CatCh('"');
}

static void CatIp(const uint8_t *b)
{
    CatCh('"');
    CatU32((uint32_t)b[0]); CatCh('.');
    CatU32((uint32_t)b[1]); CatCh('.');
    CatU32((uint32_t)b[2]); CatCh('.');
    CatU32((uint32_t)b[3]);
    CatCh('"');
}

static void CatMac(const uint8_t *m)
{
    uint8_t i;

    CatCh('"');

    for (i = 0u; i < 6u; i++)
    {
        if (i != 0u)
        {
            CatCh(':');
        }
        CatHexByte((uint32_t)m[i]);
    }

    CatCh('"');
}

/* 复位原因位图转 "IWDG+PIN"，0 位时给 "-"；位序见 main.c 的 BKP_RST_xxx */
static void CatResetCause(uint8_t bits)
{
    static const char *const s_nm[7] =
    {
        "BOR", "PIN", "POR", "SFT", "IWDG", "WWDG", "LPWR"
    };

    uint8_t i;
    uint8_t first = 1u;

    CatCh('"');

    for (i = 0u; i < 7u; i++)
    {
        if ((bits & (uint8_t)(1u << i)) != 0u)
        {
            if (first == 0u)
            {
                CatCh('+');
            }
            Cat(s_nm[i]);
            first = 0u;
        }
    }

    if (first != 0u)
    {
        CatCh('-');
    }

    CatCh('"');
}

/* 把 s_tx 的后半段切成 JSON 正文缓冲；前 192 字节之后拼响应头时还要用 */
static void Web_JsonBegin(void)
{
    s_out = &s_tx[WEB_JSON_OFF];
    s_out_max = (uint16_t)(sizeof(s_tx) - WEB_JSON_OFF);
    s_len = 0u;
    s_json_overflow = 0u;
}

static uint32_t Web_GetPress(void)
{
    uint32_t hi = (uint32_t)Modbus_GetReg(2u);
    uint32_t lo = (uint32_t)Modbus_GetReg(3u);

    return ((hi << 16) | lo);
}

/* ★ 给页面脚本用的 JSON，字段名尽量短，省字节 */
static uint16_t Web_BuildJson(void)
{
    uint16_t i;

    s_out = s_json;
    s_out_max = (uint16_t)sizeof(s_json);
    s_len = 0u;
    s_json_overflow = 0u;       /* 2026-11-24：每次重新计溢出 */

    Cat("{\"t\":");
    CatFix2((int32_t)Modbus_GetReg(0u));
    Cat(",\"h\":");
    CatFix1((int32_t)Modbus_GetReg(1u));
    Cat(",\"p\":");
    /* ★ 2026-11-24 复核：这里本来就是对的，不要除 10
     * · 审计报告建议"再除 10"，按它的改法实测 /data 的 p 从 1028.28 掉到 102.84，
     *   说明原代码已经是对的
     * · 单位链：rec.press(0.1 Pa) → 0x101 帧 p_pa = rec.press/10 (Pa)
     *   → Web_GetPress() 返回 Pa → CatFix2 除以 100 = 百Pa 的十进制表示，
     *   而 1 hPa = 100 Pa，所以 CatFix2(103035) 给出的 1030.35 正好是 hPa
     * · 审计那条自己标了"未上板实测"，属于纸面推导的误报 */
    CatFix2((int32_t)Web_GetPress());
    Cat(",\"rf\":");
    CatU32((uint32_t)Modbus_GetReg(10u));
    Cat(",\"er\":");
    CatU32((uint32_t)Modbus_GetReg(12u));
    Cat(",\"mq\":");
    CatU32((uint32_t)Modbus_GetReg(13u));
    Cat(",\"me\":");
    CatU32((uint32_t)Modbus_GetReg(14u));
    /* ★ 2026-11-24 加：0x103 帧的四个量
     * · 单位和 Modbus 一致，全是原始值，换算留给前端
     * · 加速度按有符号输出，直接给负值 */
    Cat(",\"vb\":");
    CatU32((uint32_t)Modbus_GetReg(16u));
    Cat(",\"lx\":");
    CatU32((uint32_t)Modbus_GetReg(17u));
    Cat(",\"ax\":");
    CatS32((int32_t)(int16_t)Modbus_GetReg(18u));
    Cat(",\"ay\":");
    CatS32((int32_t)(int16_t)Modbus_GetReg(19u));
    Cat(",\"az\":");
    CatS32((int32_t)(int16_t)Modbus_GetReg(20u));
    Cat(",\"gx\":");
    CatS32((int32_t)(int16_t)Modbus_GetReg(21u));
    Cat(",\"gy\":");
    CatS32((int32_t)(int16_t)Modbus_GetReg(22u));
    Cat(",\"gz\":");
    CatS32((int32_t)(int16_t)Modbus_GetReg(23u));
    Cat(",\"pr\":\"");

    for (i = 0u; i < 6u; i++)
    {
        if (i != 0u)
        {
            Cat(", ");
        }
        CatU32((uint32_t)Modbus_GetReg((uint16_t)(4u + i)));
    }

    Cat("\"}");

    return s_len;
}

/* ★ 2026-11-30 加：ESP32 在线判据
 *
 * 做什么
 *   每秒记一次 biz_ok 的最后变化时刻，5 秒没涨就判离线。
 *
 * 为什么不用 ctrl_ok
 *   控制面 PING 不是周期性发的，空闲时 ctrl_ok 本来就不涨；
 *   业务帧每秒一帧且必须等 ACK，它才是持续心跳。
 *
 * 影响什么
 *   8 字节静态状态，只在 Web_SrvPoll 里更新，不碰链路逻辑。
 *
 * 怎么验证
 *   拔掉 ESP32 数据线 5 秒内 /api/up 的 esp.on 从 1 变 0；插回后变 1。
 */
static uint32_t s_biz_ok_seen;
static uint32_t s_biz_ok_tick;

static uint8_t Web_EspOnline(void)
{
    if (s_biz_ok_tick == 0u)
    {
        return 0u;
    }

    return ((HAL_GetTick() - s_biz_ok_tick) < 5000u) ? 1u : 0u;
}

/* ★ 2026-11-30 加：六块页面的 JSON 正文
 *
 * 做什么
 *   每块页面一个 Builder，只读现成模块的接口，把值写成 JSON 放到 s_tx 后半段。
 *
 * 为什么不在命令通道里复制文本
 *   命令通道的回包是给人看的定宽文本；网页要的是稳定字段名。
 *   两边共用同一批计数器和结构体，但不互相解析对方的字符串。
 *
 * 影响什么
 *   全部只读；不加锁、不改任何业务状态。
 *
 * 怎么验证
 *   浏览器各页刷新时数值与 TCP 的 Q / TOF / LNK / DEV / BKP 回包对得上。
 */
static void Web_BuildStatus(void)
{
    uint8_t mac[6];
    uint8_t ip[4];
    uint8_t sn[4];
    uint8_t gw[4];
    uint8_t rst = 0u;
    uint32_t boot = 0u;
    uint32_t csr = 0u;
    const Tof_Probe_t *tr = Tof_Result();

    Bkp_GetWebInfo(&boot, &rst, &csr);
    W5500_GetNetInfo(mac, ip, sn, gw);

    Cat("{\"model\":\"" GW_MODEL_NAME "\",\"board\":\"" GW_BOARD_NAME "\",\"fw\":\"" GW_FW_VERSION "\",");
    Cat("\"build\":\"" __DATE__ "\",\"btime\":\"" __TIME__ "\",\"uid\":\"");
    CatHex32(HAL_GetUIDw0());
    CatHex32(HAL_GetUIDw1());
    CatHex32(HAL_GetUIDw2());
    Cat("\",\"rtc\":");
    CatU32(Rtc_GetUnix());
    Cat(",\"ip\":");
    CatIp(ip);
    Cat(",\"mac\":");
    CatMac(mac);
    Cat(",\"link\":");
    CatU32((uint32_t)W5500_LinkUp());
    Cat(",\"up\":");
    CatU32(HAL_GetTick() / 1000u);
    Cat(",\"boot\":");
    CatU32(boot);
    Cat(",\"rstb\":");
    CatU32((uint32_t)rst);
    Cat(",\"rst\":");
    CatResetCause(rst);
    Cat(",\"iwdg\":");
    CatU32(((rst & 0x10u) != 0u) ? 1u : 0u);
    Cat(",\"wd\":");
    CatU32(g_w5500_recover_cnt);
    Cat(",\"wdf\":");
    CatU32(g_w5500_recover_fail);
    Cat(",\"csr\":");
    CatU32(csr);
    Cat(",\"rx\":");
    CatU32(g_can_rx_frames);
    Cat(",\"c2rx\":");
    CatU32(g_can2_rx_frames);
    Cat(",\"tx\":");
    CatU32(g_can_tx_frames);
    Cat(",\"ack\":");
    CatU32(g_can_ack_err);
    Cat(",\"bo\":");
    CatU32(g_can_busoff_cnt);
    Cat(",\"dev\":");
    CatU32((uint32_t)GwDev_Count());
    Cat(",\"devon\":");
    CatU32((uint32_t)GwDev_OnlineCount());

    /* 2026-11-30 加：Q 计数器原值，页面自己算每秒增量
     * 为什么不在固件里算速率：网页 1 秒轮询一次，差值在浏览器里算不占 RAM */
    Cat(",\"q\":{\"rf\":");
    CatU32(g_can_rx_frames);
    Cat(",\"tx\":");
    CatU32(g_can_tx_frames);
    Cat(",\"ok\":");
    CatU32(g_fwd_can_ok);
    Cat(",\"drop\":");
    CatU32(g_fwd_can_drop);
    Cat(",\"bad\":");
    CatU32(g_fwd_bad_cmd);
    Cat(",\"ack\":");
    CatU32(g_can_ack_err);
    Cat(",\"ff\":");
    CatU32(g_fwd_isotp_ff);
    Cat(",\"cf\":");
    CatU32(g_fwd_isotp_cf);
    Cat(",\"fc\":");
    CatU32(g_fwd_isotp_fc);
    Cat(",\"to\":");
    CatU32(g_fwd_isotp_fc_to);
    Cat(",\"cfd\":");
    CatU32(g_fwd_isotp_cf_dropped);
    Cat("}");

    /* 2026-11-30 加：新验收字段，和旧字段并存，旧页面脚本不受影响 */
    Cat(",\"fw_ver\":\"" GW_FW_VERSION "\",\"build_date\":\"" __DATE__ "\"");
    Cat(",\"build_time\":\"" __TIME__ "\",\"rst_reason\":");
    CatResetCause(rst);
    Cat(",\"rst_cnt\":");
    CatU32(boot);
    Cat(",\"uptime_s\":");
    CatU32(HAL_GetTick() / 1000u);
    Cat(",\"stack_watermark\":");
    CatU32((uint32_t)(uxTaskGetStackHighWaterMark(0) * 4u));
    Cat(",\"heap_free\":");
    CatU32((uint32_t)xPortGetFreeHeapSize());
    Cat(",\"tof_mm\":");
    CatU32((uint32_t)tr->dist_mm);
    Cat(",\"tof_age\":");
    if (tr->last_ok_tick == 0u)
    {
        Cat("-1");
    }
    else
    {
        CatU32(HAL_GetTick() - tr->last_ok_tick);
    }
    Cat("}");
}

static void Web_BuildNet(void)
{
    uint8_t mac[6];
    uint8_t ip[4];
    uint8_t sn[4];
    uint8_t gw[4];
    uint8_t phy;
    uint8_t i;
    const Tof_Probe_t  *tr = Tof_Result();
    const Tof_Stats_t  *ts = Tof_GetStats();
    const Link_Stats_t *ls = Link_GetStats();

    W5500_GetNetInfo(mac, ip, sn, gw);
    phy = getPHYCFGR();

    Cat("{\"ip\":");
    CatIp(ip);
    Cat(",\"sn\":");
    CatIp(sn);
    Cat(",\"gw\":");
    CatIp(gw);
    Cat(",\"mac\":");
    CatMac(mac);
    Cat(",\"ver\":");
    CatU32((uint32_t)W5500_PortReadVersion());
    Cat(",\"link\":");
    CatU32((uint32_t)(phy & 0x01u));
    Cat(",\"spd\":\"");
    Cat(((phy & 0x02u) != 0u) ? "100M" : "10M");
    Cat("\",\"dup\":\"");
    Cat(((phy & 0x04u) != 0u) ? "full" : "half");
    Cat("\",\"wd\":");
    CatU32(g_w5500_recover_cnt);
    Cat(",\"wdf\":");
    CatU32(g_w5500_recover_fail);

    Cat(",\"s\":[");
    for (i = 0u; i < 8u; i++)
    {
        uint16_t port;
        const char *role;

        if (i == 0u)
        {
            port = 5000u;
            role = "CMD";
        }
        else if (i == 1u)
        {
            port = 502u;
            role = "MODBUS";
        }
        else if (i <= 4u)
        {
            port = 80u;
            role = "HTTP";
        }
        else if (i == 5u)
        {
            port = 5002u;
            role = "DISC";
        }
        else if (i == 6u)
        {
            port = 0u;
            role = "RESERVED";
        }
        else
        {
            port = 5001u;
            role = "UPLINK";
        }

        if (i != 0u)
        {
            CatCh(',');
        }

        Cat("{\"n\":");
        CatU32((uint32_t)i);
        Cat(",\"sr\":");
        CatU32((uint32_t)getSn_SR(i));
        Cat(",\"port\":");
        CatU32((uint32_t)port);
        Cat(",\"role\":\"");
        Cat(role);
        Cat("\",\"tx\":");
        CatU32((uint32_t)getSn_TxMAX(i));
        Cat(",\"rx\":");
        CatU32((uint32_t)getSn_RxMAX(i));
        Cat("}");
    }
    Cat("]");

    /* CAN1/CAN2 都是 500 kbit/s：can_gw.c 的 Prescaler=4、BS1=16TQ、BS2=4TQ，
     * APB1=42 MHz 下 42M/4/21=500k，2026-11-27 实机波特率计验证过 */
    Cat(",\"c1\":{\"baud\":500000,\"rx\":");
    CatU32(g_can_rx_frames);
    Cat(",\"tx\":");
    CatU32(g_can_tx_frames);
    Cat(",\"err\":");
    CatU32(g_can_err_cnt);
    Cat(",\"ack\":");
    CatU32(g_can_ack_err);
    Cat(",\"bo\":");
    CatU32(g_can_busoff_cnt);
    Cat("}");
    Cat(",\"c2\":{\"baud\":500000,\"rx\":");
    CatU32(g_can2_rx_frames);
    Cat(",\"tx\":");
    CatU32(g_can2_tx_frames);
    Cat(",\"sel\":");
    CatU32((uint32_t)g_can2_self_test);
    Cat("}");
    Cat(",\"drop\":");
    CatU32(g_gw_txq_drop);

    Cat(",\"mb\":{\"port\":502,\"conn\":");
    CatU32((uint32_t)g_mb_connected);
    Cat(",\"req\":");
    CatU32(g_mb_req_cnt);
    Cat(",\"exc\":");
    CatU32(g_mb_exc_cnt);
    Cat("}");

    Cat(",\"tof\":{\"dist\":");
    CatU32((uint32_t)tr->dist_mm);
    Cat(",\"conf\":");
    CatU32((uint32_t)tr->conf);
    Cat(",\"valid\":");
    CatU32((uint32_t)tr->valid);
    Cat(",\"age\":");
    if (tr->last_ok_tick == 0u)
    {
        Cat("-1");
    }
    else
    {
        CatU32(HAL_GetTick() - tr->last_ok_tick);
    }
    Cat(",\"per\":");
    CatU32(ts->period_ms);
    Cat(",\"req\":");
    CatU32(ts->req);
    Cat(",\"ok\":");
    CatU32(ts->ok);
    Cat(",\"crc\":");
    CatU32(ts->crc_err);
    Cat(",\"to\":");
    CatU32(ts->timeout);
    Cat(",\"bl\":");
    CatU32(ts->bad_len);
    Cat("}");

    Cat(",\"esp\":{\"data\":");
    CatU32(ls->baud);
    Cat(",\"ctrl\":");
    CatU32((uint32_t)LINK_BAUD_CTRL);
    Cat(",\"ok\":");
    CatU32(ls->frames_ok);
    Cat(",\"bad\":");
    CatU32(ls->frames_bad);
    Cat(",\"lost\":");
    CatU32(ls->frames_lost);
    Cat(",\"rmax\":");
    CatU32(ls->round_us_max);
    Cat(",\"bizok\":");
    CatU32(ls->biz_ok);
    Cat(",\"cline\":");
    CatU32(ls->ctrl_line);
    Cat("}}");
}

static void Web_BuildDev(void)
{
    uint8_t i;

    Cat("{\"max\":");
    CatU32((uint32_t)GW_DEV_MAX);
    Cat(",\"n\":");
    CatU32((uint32_t)GwDev_Count());
    Cat(",\"on\":");
    CatU32((uint32_t)GwDev_OnlineCount());
    Cat(",\"d\":[");

    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        const GwDev_t *d = GwDev_Get(i);
        const char *caps;
        const char *val;

        if (i != 0u)
        {
            CatCh(',');
        }

        if ((d == 0) || (d->used == 0u))
        {
            Cat("{\"i\":");
            CatU32((uint32_t)i);
            Cat(",\"used\":0}");
            continue;
        }

        caps = GwDev_CapsText(d->caps_bits);
        val = GwDev_ValueText(d);

        Cat("{\"i\":");
        CatU32((uint32_t)i);
        Cat(",\"used\":1,\"name\":");
        CatJStr(d->name);
        Cat(",\"st\":");
        CatU32((uint32_t)d->state);
        Cat(",\"ty\":");
        CatU32((uint32_t)d->type);
        Cat(",\"cls\":");
        CatU32((uint32_t)d->dev_class);
        Cat(",\"lo\":");
        CatU32((uint32_t)d->id_lo);
        Cat(",\"hi\":");
        CatU32((uint32_t)d->id_hi);
        Cat(",\"info\":");
        CatU32((uint32_t)d->has_info);
        Cat(",\"cap\":");
        CatU32((uint32_t)d->caps_bits);
        Cat(",\"caps\":");
        CatJStr(caps);
        Cat(",\"fr\":");
        CatU32(d->frame_cnt);
        Cat(",\"un\":");
        CatU32(d->unit_cnt);
        Cat(",\"rt\":");
        CatFix1((int32_t)d->rate_x10);
        Cat(",\"val\":");
        CatJStr(val);
        Cat(",\"v\":");
        CatU32((uint32_t)d->value);
        Cat(",\"unit\":");
        CatJStr(GwDev_Unit(d->type));
        Cat(",\"age\":");
        if (d->last_tick == 0u)
        {
            Cat("-1");
        }
        else
        {
            CatU32(HAL_GetTick() - d->last_tick);
        }

        /* 2026-11-30 加：新验收字段，与 age/un/val 同值，旧脚本不受影响 */
        Cat(",\"unit_cnt\":");
        CatU32(d->unit_cnt);
        Cat(",\"value_text\":");
        CatJStr(val);
        Cat(",\"last_seen_ms\":");
        if (d->last_tick == 0u)
        {
            Cat("-1");
        }
        else
        {
            CatU32(HAL_GetTick() - d->last_tick);
        }
        Cat("}");
    }

    Cat("]}");
}

static void Web_BuildUp(void)
{
    const Link_Stats_t *ls = Link_GetStats();

    Cat("{\"s7\":");
    CatU32((uint32_t)getSn_SR(7u));
    Cat(",\"stage\":");
    CatU32(g_up.stage);
    Cat(",\"conn\":");
    CatU32(g_up.conn_cnt);
    Cat(",\"no\":");
    CatU32((uint32_t)g_up.cur_no);
    Cat(",\"off\":");
    CatU32(g_up.cur_off);
    Cat(",\"sent\":");
    CatU32(g_up.blk_sent);
    Cat(",\"ack\":");
    CatU32(g_up.blk_ack);
    Cat(",\"retry\":");
    CatU32(g_up.blk_retry);
    Cat(",\"skip\":");
    CatU32(g_up.blk_skip);
    Cat(",\"done\":");
    CatU32(g_up.file_done);
    Cat(",\"kept\":");
    CatU32(g_up.kept_total);
    Cat(",\"dropped\":");
    CatU32(g_up.dropped_total);
    Cat(",\"poll\":");
    CatU32(g_up.poll_cnt);
    Cat(",\"lastsr\":");
    CatU32(g_up.last_sr);
    Cat(",\"blkmax\":");
    CatU32(g_up.max_blk_us);
    Cat(",\"lseek\":");
    CatU32(g_up.lseek_cnt);

    Cat(",\"esp\":{\"on\":");
    CatU32((uint32_t)Web_EspOnline());
    Cat(",\"sent\":");
    CatU32(ls->biz_sent);
    Cat(",\"ok\":");
    CatU32(ls->biz_ok);
    Cat(",\"lost\":");
    CatU32(ls->biz_lost);
    Cat(",\"bad\":");
    CatU32(ls->biz_ack_bad);
    Cat(",\"busy\":");
    CatU32(ls->biz_busy);
    Cat(",\"txerr\":");
    CatU32(ls->biz_tx_err);
    Cat(",\"pend\":");
    CatU32((uint32_t)ls->biz_pending);
    Cat(",\"crx\":");
    CatU32(ls->ctrl_rx);
    Cat(",\"cline\":");
    CatU32(ls->ctrl_line);
    Cat(",\"ctrlok\":");
    CatU32(ls->ctrl_ok);
    Cat(",\"ctrlbad\":");
    CatU32(ls->ctrl_bad);
    Cat(",\"ctrllost\":");
    CatU32(ls->ctrl_lost);
    Cat("}");

    /* MQTT 参数在 F407 固件里不存在，如实给空值；页面显示为预留并禁用输入 */
    Cat(",\"mqtt\":{\"configured\":0,\"broker\":\"\",\"topic\":\"\"}}");
}

static void Web_BuildLog(void)
{
    const Link_Stats_t *ls = Link_GetStats();
    const Tof_Stats_t  *ts = Tof_GetStats();
    NetTcpDiag_t td;
    uint32_t total = Net_TraceWritten();
    uint32_t avail = (total < 32u) ? total : 32u;
    uint32_t i;
    uint8_t  first = 1u;

    Net_TcpDiag(&td);

    Cat("{\"tot\":");
    CatU32(total);
    Cat(",\"ovf\":");
    CatU32(Net_TraceOverflow());
    Cat(",\"av\":");
    CatU32(avail);
    Cat(",\"a\":[");

    for (i = 0u; i < avail; i++)
    {
        const NetTraceEntry_t *e = Net_TraceAt((uint8_t)i);

        if (e == 0)
        {
            continue;
        }

        if (first == 0u)
        {
            CatCh(',');
        }
        first = 0u;

        CatCh('[');
        CatU32(e->tick / 1000u);
        CatCh(',');
        CatU32((uint32_t)e->ev);
        CatCh(',');
        CatU32((uint32_t)e->sr);
        CatCh(',');
        CatU32((uint32_t)e->ir);
        CatCh(',');
        CatU32((uint32_t)e->txfsr);
        CatCh(',');
        CatU32((uint32_t)e->rxrsr);
        CatCh(']');
    }

    Cat("],\"c\":{");
    Cat("\"sfl\":");      CatU32(td.send_fail);
    Cat(",\"sp\":");      CatU32(td.send_part);
    Cat(",\"ocl\":");     CatU32(td.close_wait);
    Cat(",\"rop\":");     CatU32(td.reopen_ok);
    Cat(",\"rsn\":");     CatU32(td.timeout_irq);
    Cat(",\"ircnt\":");   CatU32(td.ir_bits);
    Cat(",\"rc\":");      CatU32(g_w5500_recover_cnt);
    Cat(",\"rf\":");      CatU32(g_w5500_recover_fail);
    Cat(",\"sfc\":");     CatU32(g_w5500_sock_fail_streak);
    Cat(",\"canerr\":");  CatU32(g_can_err_cnt);
    Cat(",\"ackerr\":");  CatU32(g_can_ack_err);
    Cat(",\"busoff\":");  CatU32(g_can_busoff_cnt);
    Cat(",\"txerr\":");   CatU32(g_can_tx_err);
    Cat(",\"tofcrc\":");  CatU32(ts->crc_err);
    Cat(",\"tofto\":");   CatU32(ts->timeout);
    Cat(",\"tofbl\":");   CatU32(ts->bad_len);
    Cat(",\"tofdrop\":"); CatU32(ts->drop);
    Cat(",\"linkbad\":"); CatU32(ls->frames_bad);
    Cat(",\"linklost\":");CatU32(ls->frames_lost);
    Cat(",\"bizlost\":"); CatU32(ls->biz_lost);
    Cat(",\"bizbad\":");  CatU32(ls->biz_ack_bad);
    Cat("}}");
}
/* ★ 拼整帧：状态行 + 头 + 空行 + 正文
 * Content-Length 必须和正文一模一样，少了浏览器一直等，多了会截断 */
static uint16_t Web_Frame(const char *status, const char *ctype,
                          const uint8_t *body, uint16_t body_len)
{
    uint16_t i;

    s_out = s_tx;
    s_out_max = (uint16_t)sizeof(s_tx);
    s_len = 0u;

    Cat(status);
    Cat("Content-Type: ");
    Cat(ctype);
    Cat("\r\nContent-Length: ");
    CatU32((uint32_t)body_len);
    Cat("\r\nConnection: close\r\nCache-Control: no-store\r\n\r\n");

    for (i = 0u; (i < body_len) && (s_len < (uint16_t)(sizeof(s_tx) - 1u)); i++)
    {
        s_tx[s_len++] = body[i];
    }
    s_tx[s_len] = 0u;

    return s_len;
}

/* ★ 2026-11-30 加：给"正文已在 s_tx 后半段"的 JSON 拼响应头
 *
 * 做什么
 *   正文由 Web_BuildXxx 写在 &s_tx[WEB_JSON_OFF]；这里在前 192 字节拼头，
 *   算出 Content-Length 后把正文 memmove 到头部后面，返回整帧长度。
 *
 * 为什么不做两次 send
 *   两次 send 要把"发了多少、还剩多少"记进每个 socket 的状态；
 *   一次拷贝 1~2 KB 的 CPU 代价远小于多一套状态机出错的风险。
 *
 * 影响什么
 *   只动 s_tx；标题区必须小于 WEB_JSON_OFF，当前最长约 120 字节。
 *
 * 怎么验证
 *   Content-Length 与浏览器 RawContentLength 一致；正文超过 1808 字节时返回 0。
 */
static uint16_t Web_JsonFrame(const char *ctype, uint16_t body_len)
{
    uint16_t hlen;

    s_out = s_tx;
    s_out_max = (uint16_t)WEB_JSON_OFF;
    s_len = 0u;

    Cat("HTTP/1.1 200 OK\r\nContent-Type: ");
    Cat(ctype);
    Cat("\r\nContent-Length: ");
    CatU32((uint32_t)body_len);
    Cat("\r\nConnection: close\r\nCache-Control: no-store\r\n\r\n");

    hlen = s_len;

    if (((uint32_t)hlen + (uint32_t)body_len) >= (uint32_t)sizeof(s_tx))
    {
        return 0u;
    }

    (void)memmove(&s_tx[hlen], &s_tx[WEB_JSON_OFF], body_len);
    s_tx[(uint16_t)(hlen + body_len)] = 0u;

    return (uint16_t)(hlen + body_len);
}

/* ─────────────────── socket 状态机 ─────────────────── */

static uint8_t Web_ReadSr(uint8_t sn)
{
    uint8_t a = getSn_SR(sn);
    uint8_t b = getSn_SR(sn);
    uint8_t c = getSn_SR(sn);

    if (a == b)
    {
        return a;
    }
    if (a == c)
    {
        return a;
    }
    if (b == c)
    {
        return b;
    }
    if (a != SOCK_CLOSED)
    {
        return a;
    }
    if (b != SOCK_CLOSED)
    {
        return b;
    }

    return c;
}

/* ★ 请求头收全了没有：HTTP 请求头以空行结束 */
static uint8_t Web_ReqComplete(Web_Chan_t *c)
{
    uint16_t i;

    if (c->rx_len < 4u)
    {
        return 0u;
    }

    uint16_t hdr_end = 0u;

    for (i = 0u; i < (uint16_t)(c->rx_len - 3u); i++)
    {
        if ((c->rx[i] == '\r') && (c->rx[i + 1u] == '\n') &&
            (c->rx[i + 2u] == '\r') && (c->rx[i + 3u] == '\n'))
        {
            hdr_end = (uint16_t)(i + 4u);
            break;
        }
    }

    if (hdr_end == 0u)
    {
        return 0u;
    }

    /* ★ 2026-11-24 审计修：POST 必须等 body 收齐才算完整请求
     * · 原来只看请求头有没有结束。TCP 把 header 和 body 拆成两段时
     *   （网络稍慢、包稍大、中间有代理都会），第一次处理时 body_len=0，
     *   于是回 400 no body 并把连接关掉，合法的写参数请求被丢掉
     * · 这里从请求头里找 Content-Length，收到那么多字节才算完整
     * · 找不到 Content-Length 就当 0，行为退回原来的"头齐就算完整" */
    if ((c->rx_len >= 5u) && (memcmp(c->rx, "POST ", 5u) == 0))
    {
        static const char key[] = "Content-Length:";
        uint16_t klen = (uint16_t)(sizeof(key) - 1u);
        uint16_t k;
        uint32_t clen = 0u;
        uint8_t  got_cl = 0u;

        for (k = 0u; (uint16_t)(k + klen) <= hdr_end; k++)
        {
            if (memcmp(&c->rx[k], key, klen) == 0)
            {
                uint16_t m = (uint16_t)(k + klen);

                while ((m < hdr_end) && ((c->rx[m] == ' ') || (c->rx[m] == '\t')))
                {
                    m++;
                }
                while ((m < hdr_end) && (c->rx[m] >= '0') && (c->rx[m] <= '9'))
                {
                    clen = clen * 10u + (uint32_t)(c->rx[m] - '0');
                    m++;
                }
                got_cl = 1u;
                break;
            }
        }

        if (got_cl != 0u)
        {
            if ((uint32_t)(c->rx_len - hdr_end) < clen)
            {
                return 0u;          /* body 还没收齐，让调用方继续 recv */
            }
        }
    }

    return 1u;
}

/* ★ 把一个请求变成响应并交给芯片
 *    send 只是把数据拷进芯片的发送缓冲，真正上网线还在后面，
 *    所以发完不能马上关连接，要等缓冲排空 */
static void Web_SendResponse(uint8_t sn, Web_Chan_t *c, uint16_t len)
{
    if ((len == 0u) || (len > WEB_TX_BUF))
    {
        return;
    }

    if (send(sn, s_tx, len) > 0)
    {
        g_web_tx_bytes += len;
        g_web_busy = 1u;
        c->drain = 1u;
        c->stream_tick = HAL_GetTick();
        printf("[WEB] s%u sent %u bytes\r\n", (unsigned)sn, (unsigned)len);
    }
}

/* ★ 2026-11-30 加：检查正文溢出并按 Content-Length 发 JSON
 * 为什么先查 s_json_overflow 再拼头：Web_JsonFrame 会把 s_len 归零，
 *   溢出标志必须在那之前读走，否则半截 JSON 会被当成正常响应发出去。
 */
static void Web_SendJson(uint8_t sn, Web_Chan_t *c)
{
    uint16_t body_len = s_len;
    uint16_t len;

    if (s_json_overflow != 0u)
    {
        printf("[WEB] s%u JSON overflow (%u)\r\n", (unsigned)sn, (unsigned)body_len);
        len = Web_Frame(WEB_HDR_500, "text/plain",
                        (const uint8_t *)"json too long", 13u);
        Web_SendResponse(sn, c, len);
        return;
    }

    len = Web_JsonFrame("application/json", body_len);

    if (len == 0u)
    {
        len = Web_Frame(WEB_HDR_500, "text/plain",
                        (const uint8_t *)"frame too long", 14u);
    }

    Web_SendResponse(sn, c, len);
}

/* ★ 解析请求并生成响应 */
/* ★ 处理 POST /set（2026-11-24 加）
 * · 做什么：把表单里的 reg/value 写进 Modbus 参数寄存器 4~9
 * · 为什么用 POST 不用 GET：GET 会被浏览器和中间代理缓存，改参数的事不能缓存
 * · 请求体格式 r=<寄存器号>&v=<值>，十进制；不认十六进制，表单里本来也是十进制
 * · 怎么验证：curl -d "r=4&v=100" http://192.168.1.100/set，再读 Modbus 寄存器 4
 */
static void Web_HandlePost(uint8_t sn, Web_Chan_t *c)
{
    const uint8_t *p;
    const uint8_t *body = 0;
    uint16_t body_len = 0u;
    uint16_t i;
    uint16_t len;
    uint16_t reg = 0u;
    uint16_t val = 0u;
    uint8_t  got_r = 0u;
    uint8_t  got_v = 0u;
    uint8_t  ok;

    /* 路径必须是 /set 或 /set?t=xxx */
    p = &c->rx[5];

    if ((c->rx_len < 11u) || (memcmp(p, "/set", 4u) != 0))
    {
        len = Web_Frame(WEB_HDR_404, "text/plain", (const uint8_t *)"path", 4u);
        Web_SendResponse(sn, c, len);
        return;
    }

    /* ★ 2026-11-24 加：改参数必须带口令
     * · 网页这条路原来完全没有认证，任何人 curl 一下就能改 Modbus 参数
     * · 口令和命令通道的 AUTH 共用一把（NET_TCP_TOKEN）
     * · 放 query（/set?t=xxx）而不是 header：少解析二十行，演示级防护够用
     * · 局限：口令会出现在 URL 里，中间代理的日志能看到；量产应换 header + TLS
     * · 在整个请求里搜而不是只搜 request line：浏览器把 query 放在请求行，
     *   但 curl -d 有时把参数塞进 body，两个位置都认更省事 */
    {
        static const char key[] = "t=" NET_TCP_TOKEN;
        uint16_t klen = (uint16_t)(sizeof(key) - 1u);
        uint16_t k;
        uint8_t  ok_tok = 0u;

        for (k = 0u; (uint16_t)(k + klen) <= c->rx_len; k++)
        {
            if (memcmp(&c->rx[k], key, klen) == 0)
            {
                ok_tok = 1u;
                break;
            }
        }

        if (ok_tok == 0u)
        {
            printf("[WEB] s%u POST /set 无口令，拒绝\r\n", (unsigned)sn);
            len = Web_Frame(WEB_HDR_400, "text/plain",
                            (const uint8_t *)"need token", 10u);
            Web_SendResponse(sn, c, len);
            return;
        }
    }

    /* 找头结束位置，body 从它后面开始 */
    for (i = 0u; i < (uint16_t)(c->rx_len - 3u); i++)
    {
        if ((c->rx[i] == '\r') && (c->rx[i + 1u] == '\n') &&
            (c->rx[i + 2u] == '\r') && (c->rx[i + 3u] == '\n'))
        {
            body = &c->rx[i + 4u];
            body_len = (uint16_t)(c->rx_len - (i + 4u));
            break;
        }
    }

    if (body_len == 0u)
    {
        len = Web_Frame(WEB_HDR_400, "text/plain", (const uint8_t *)"no body", 7u);
        Web_SendResponse(sn, c, len);
        return;
    }

    /* 解析 r= 和 v=，两个都必须出现 */
    i = 0u;
    while (i < body_len)
    {
        if ((body[i] == 'r') && ((uint16_t)(i + 1u) < body_len) && (body[i + 1u] == '='))
        {
            i = (uint16_t)(i + 2u);
            while ((i < body_len) && (body[i] >= '0') && (body[i] <= '9'))
            {
                reg = (uint16_t)(reg * 10u + (uint16_t)(body[i] - '0'));
                i++;
                got_r = 1u;
            }
            continue;
        }

        if ((body[i] == 'v') && ((uint16_t)(i + 1u) < body_len) && (body[i + 1u] == '='))
        {
            i = (uint16_t)(i + 2u);
            while ((i < body_len) && (body[i] >= '0') && (body[i] <= '9'))
            {
                val = (uint16_t)(val * 10u + (uint16_t)(body[i] - '0'));
                i++;
                got_v = 1u;
            }
            continue;
        }

        i++;
    }

    if ((got_r == 0u) || (got_v == 0u))
    {
        len = Web_Frame(WEB_HDR_400, "text/plain", (const uint8_t *)"need r and v", 12u);
        Web_SendResponse(sn, c, len);
        return;
    }

    ok = Modbus_SetReg(reg, val);

    printf("[WEB] s%u POST set r=%u v=%u -> %s\r\n", (unsigned)sn,
           (unsigned)reg, (unsigned)val, (ok != 0u) ? "ok" : "reject");

    len = Web_Frame((ok != 0u) ? WEB_HDR_OK : WEB_HDR_400, "text/plain",
                    (const uint8_t *)((ok != 0u) ? "ok" : "bad"), 3u);
    Web_SendResponse(sn, c, len);
}

/* ★ 2026-11-30 加：路径比较
 *
 * 做什么
 *   只认完整路径，不认前缀，避免 /api/statusx 被当成 /api/status。
 *
 * 为什么不用 strcmp
 *   rx 缓冲里的请求行不是以 NUL 结尾，strcmp 会越过路径继续比到内存里。
 */
static uint8_t Web_PathEq(const uint8_t *path, uint16_t n, const char *lit)
{
    uint16_t i = 0u;

    while ((i < n) && (lit[i] != '\0') && (path[i] == (uint8_t)lit[i]))
    {
        i++;
    }

    return ((i == n) && (lit[i] == '\0')) ? 1u : 0u;
}

/* ★ 2026-11-30 加：首页响应的第一段
 *
 * 做什么
 *   把 Content-Length 设成整页长度，先发响应头，再让 Web_StreamPoll 分块发正文。
 *
 * 为什么不能等正文拼好再发
 *   首页约 38 KB，W5500 每个 socket 只有 2 KB 发送缓冲；一次 send 最多进 2 KB。
 *   响应头里先声明完整长度，浏览器就会一直读到够为止。
 *
 * 影响什么
 *   只往 W5500 写一次约 120 字节；正文一个字节都不进 RAM。
 *
 * 怎么验证
 *   Invoke-WebRequest 的 RawContentLength 应等于 g_web_page_total；页面末尾应有 </html>。
 */
static void Web_SendPage(uint8_t sn, Web_Chan_t *c)
{
    uint16_t hlen;
    int32_t  ret;

    s_out = s_tx;
    s_out_max = (uint16_t)WEB_JSON_OFF;
    s_len = 0u;

    Cat("HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: ");
    CatU32(g_web_page_total);
    Cat("\r\nConnection: close\r\nCache-Control: no-store\r\n\r\n");
    hlen = s_len;

    ret = send(sn, s_tx, hlen);

    if (ret != (int32_t)hlen)
    {
        printf("[WEB] s%u page header send=%ld\r\n", (unsigned)sn, (long)ret);
        c->rx_len = 0u;
        (void)close(sn);
        return;
    }

    g_web_tx_bytes += (uint32_t)hlen;
    g_web_busy = 1u;
    c->stream = 1u;
    c->stream_off = 0u;
    c->stream_tick = HAL_GetTick();

    printf("[WEB] s%u page %lu bytes streaming\r\n", (unsigned)sn,
           (unsigned long)g_web_page_total);
}

/* ★ 2026-11-30 加：五个 JSON 接口的入口
 *
 * 做什么
 *   按路径选一个 Builder，正文写进 s_tx 后半段，再由 Web_SendJson 统一拼头发出。
 *
 * 为什么先建正文再拼头
 *   Content-Length 要等正文长度算完才知道；反过来先写头就只能发 chunked，
 *   HTTP/1.1 的 chunked 对这个极简服务器是多余复杂度。
 */
static void Web_HandleApi(uint8_t sn, Web_Chan_t *c, const uint8_t *path,
                          uint16_t path_len)
{
    if (Web_PathEq(path, path_len, "/api/status") != 0u)
    {
        Web_JsonBegin();
        Web_BuildStatus();
    }
    else if (Web_PathEq(path, path_len, "/api/net") != 0u)
    {
        Web_JsonBegin();
        Web_BuildNet();
    }
    else if (Web_PathEq(path, path_len, "/api/dev") != 0u)
    {
        Web_JsonBegin();
        Web_BuildDev();
    }
    else if (Web_PathEq(path, path_len, "/api/up") != 0u)
    {
        Web_JsonBegin();
        Web_BuildUp();
    }
    else if (Web_PathEq(path, path_len, "/api/log") != 0u)
    {
        Web_JsonBegin();
        Web_BuildLog();
    }
    else
    {
        uint16_t len = Web_Frame(WEB_HDR_404, "text/plain",
                                 (const uint8_t *)"api", 3u);

        Web_SendResponse(sn, c, len);
        return;
    }

    Web_SendJson(sn, c);
}

static void Web_Handle(uint8_t sn, Web_Chan_t *c)
{
    const uint8_t *path;
    uint16_t path_len = 0u;
    uint16_t body_len;
    uint16_t len;

    /* 缓冲塞满还没见到空行，说明这是畸形请求，直接回 400 关掉 */
    if ((Web_ReqComplete(c) == 0u) && (c->rx_len < WEB_RX_BUF))
    {
        return;
    }

    g_web_req_cnt++;

    if (c->rx_len < 5u)
    {
        len = Web_Frame(WEB_HDR_400, "text/plain", (const uint8_t *)"bad", 3u);
        Web_SendResponse(sn, c, len);
        return;
    }

    /* ★ 2026-11-24 改：POST 也放行，交给下面的路径分支去处理
     * · 原来只认 GET，浏览器一张表单提交过来直接吃 404，看不出哪里错 */
    if ((memcmp(c->rx, "GET ", 4u) != 0) && (memcmp(c->rx, "POST ", 5u) != 0))
    {
        len = Web_Frame(WEB_HDR_404, "text/plain", (const uint8_t *)"method", 6u);
        Web_SendResponse(sn, c, len);
        return;
    }

    if (memcmp(c->rx, "POST ", 5u) == 0)
    {
        Web_HandlePost(sn, c);
        return;
    }

    path = &c->rx[4];
    while (((uint16_t)(4u + path_len) < c->rx_len) && (path[path_len] != ' '))
    {
        path_len++;
    }

    /* 只打印路径本身
     * 注意：rx 缓冲是 recv 直接填的，末尾没有字符串结束符，
     * 用百分号 s 直接打印会一路打到内存里碰巧遇到的 0，
     * 把整段请求头（含浏览器 UA）都刷出来。115200 下要几十毫秒，
     * 主循环会被拖慢，所以先拷到带结束符的临时串再打印 */
    {
        char     line[48];
        uint16_t k = path_len;

        if (k > (uint16_t)(sizeof(line) - 1u))
        {
            k = (uint16_t)(sizeof(line) - 1u);
        }

        (void)memcpy(line, path, k);
        line[k] = '\0';
        printf("[WEB] s%u GET %s\r\n", (unsigned)sn, line);
    }

    if ((path_len == 1u) && (path[0] == '/'))
    {
        /* 首页：正文在 Flash，约 38 KB，必须分块发，见 Web_SendPage */
        Web_SendPage(sn, c);
    }
    else if ((path_len >= 5u) && (memcmp(path, "/api/", 5u) == 0))
    {
        Web_HandleApi(sn, c, path, path_len);
    }
    else if ((path_len == 5u) && (memcmp(path, "/data", 5u) == 0))
    {
        body_len = Web_BuildJson();

        /* ★ 2026-11-24 审计修：截断就回 500，别发半截 JSON
         * · 半截 JSON 让浏览器和上位机同时解析失败，
         *   现象是"两边同时不刷新"，而设备侧完全看不出来
         * · 宁可明确报错，也不要让上层拿到解析不了的响应还以为是网络问题 */
        if (s_json_overflow != 0u)
        {
            printf("[WEB] s%u /data JSON 超长（%u 字节）已截断\r\n",
                   (unsigned)sn, (unsigned)body_len);
            len = Web_Frame(WEB_HDR_500, "text/plain",
                            (const uint8_t *)"json too long", 13u);
            Web_SendResponse(sn, c, len);
            return;
        }

        len = Web_Frame(WEB_HDR_OK, "application/json", s_json, body_len);
        Web_SendResponse(sn, c, len);
    }
    else if ((path_len >= 12u) && (memcmp(path, "/favicon.ico", 12u) == 0))
    {
        len = Web_Frame(WEB_HDR_204, "text/plain", NULL, 0u);
        Web_SendResponse(sn, c, len);
    }
    else
    {
        len = Web_Frame(WEB_HDR_404, "text/plain", (const uint8_t *)"notfound",
                        8u);
        Web_SendResponse(sn, c, len);
    }
}

/* ★ 2026-11-30 加：首页正文分块发送
 *
 * 做什么
 *   每次最多往 W5500 的 2 KB 发送缓冲写 1 KB，写完就返回主循环；
 *   按 g_web_page_part 的 20 个 Flash 分块顺序推进，进度只在 c->stream_off。
 *
 * 为什么不能一次 send 完
 *   W5500 每个 socket 的 Sn_TX_FSR 只有 2 KB，send() 超过剩余空间会写不进去；
 *   如果在这里循环等到发完，主循环会被一个大页面拖住几十毫秒。
 *
 * 影响什么
 *   每个连接多 7 字节状态；正文零 RAM 拷贝。浏览器不读时 15 秒断开，防占死 socket。
 *
 * 怎么验证
 *   GET / 的 RawContentLength 等于 g_web_page_total 且内容末尾是 </html>；
 *   同时开两个页面都完整，串口看到两条 page streaming 日志。
 */
static void Web_StreamPoll(uint8_t sn, Web_Chan_t *c)
{
    uint32_t total = g_web_page_total;
    uint32_t base = 0u;
    uint32_t remain;
    uint32_t in_part;
    uint8_t  part;
    uint16_t fsr;
    uint16_t chunk;
    int32_t  ret;

    if ((HAL_GetTick() - c->stream_tick) > WEB_STREAM_TIMEOUT_MS)
    {
        printf("[WEB] s%u stream timeout at %u/%lu\r\n", (unsigned)sn,
               (unsigned)c->stream_off, (unsigned long)total);
        c->stream = 0u;
        c->drain = 0u;
        c->rx_len = 0u;
        g_web_busy = 0u;
        (void)close(sn);
        return;
    }

    if ((uint32_t)c->stream_off >= total)
    {
        c->stream = 0u;
        c->drain = 1u;
        c->stream_tick = HAL_GetTick();
        printf("[WEB] s%u page body sent\r\n", (unsigned)sn);
        return;
    }

    for (part = 0u; part < (uint8_t)WEB_PAGE_PARTS; part++)
    {
        uint16_t plen = g_web_page_plen[part];

        if ((uint32_t)c->stream_off < (base + (uint32_t)plen))
        {
            break;
        }

        base += (uint32_t)plen;
    }

    if (part >= (uint8_t)WEB_PAGE_PARTS)
    {
        c->stream = 0u;
        c->drain = 1u;
        return;
    }

    remain  = total - (uint32_t)c->stream_off;
    in_part = (uint32_t)c->stream_off - base;

    chunk = (uint16_t)((uint32_t)g_web_page_plen[part] - in_part);

    if ((uint32_t)chunk > remain)
    {
        chunk = (uint16_t)remain;
    }
    if (chunk > WEB_STREAM_CHUNK)
    {
        chunk = WEB_STREAM_CHUNK;
    }

    fsr = getSn_TX_FSR(sn);

    if (chunk > fsr)
    {
        chunk = fsr;
    }
    if (chunk == 0u)
    {
        return;
    }

    /* send() 的形参不是 const，这里显式去 const；数据本身在 Flash，只读不写 */
    ret = send(sn, (uint8_t *)(g_web_page_part[part] + in_part), chunk);

    if (ret <= 0)
    {
        printf("[WEB] s%u stream send ret=%ld\r\n", (unsigned)sn, (long)ret);
        c->stream = 0u;
        c->rx_len = 0u;
        g_web_busy = 0u;
        (void)close(sn);
        return;
    }

    c->stream_off = (uint16_t)((uint32_t)c->stream_off + (uint32_t)ret);
    g_web_tx_bytes += (uint32_t)ret;
}

/* ★ 轮询一个 socket */
static void Web_ChanPoll(uint8_t idx)
{
    uint8_t     sn = (uint8_t)(WEB_SN_FIRST + idx);
    Web_Chan_t *c  = &s_ch[idx];
    uint8_t     sr;
    uint16_t    n;
    int32_t     ret;

    /* 2026-11-30 加：首页正文还在分块发送，优先推进它 */
    if (c->stream != 0u)
    {
        Web_StreamPoll(sn, c);
        return;
    }

    /* 上一个响应还没发完，先等发送缓冲排空 */
    if (c->drain != 0u)
    {
        if (getSn_TX_FSR(sn) == getSn_TxMAX(sn))
        {
            c->drain = 0u;
            c->rx_len = 0u;
            (void)close(sn);
            g_web_busy = 0u;
        }
        else if ((HAL_GetTick() - c->stream_tick) > WEB_STREAM_TIMEOUT_MS)
        {
            /* 2026-11-30 加：对端不读时别让一个 socket 永远占着 */
            printf("[WEB] s%u drain timeout\r\n", (unsigned)sn);
            c->drain = 0u;
            c->rx_len = 0u;
            (void)close(sn);
            g_web_busy = 0u;
        }
        return;
    }

    sr = Web_ReadSr(sn);

    switch (sr)
    {
    case SOCK_ESTABLISHED:
        c->closed_cnt = 0u;

        n = getSn_RX_RSR(sn);
        if (n > 0u)
        {
            if (n > (uint16_t)(WEB_RX_BUF - c->rx_len))
            {
                n = (uint16_t)(WEB_RX_BUF - c->rx_len);
            }

            if (n > 0u)
            {
                ret = recv(sn, &c->rx[c->rx_len], n);
                if (ret > 0)
                {
                    c->rx_len = (uint16_t)(c->rx_len + (uint16_t)ret);
                    g_web_rx_bytes += (uint32_t)ret;
                }
            }

            Web_Handle(sn, c);
        }
        break;

    case SOCK_CLOSE_WAIT:
        /* disconnect() 内部有无超时死等，一律用有界的 close() */
        c->closed_cnt = 0u;
        c->rx_len = 0u;
        (void)close(sn);
        break;

    case SOCK_CLOSED:
        if (c->closed_cnt == 0u)
        {
            c->closed_tick = HAL_GetTick();
        }
        c->closed_cnt++;

        if ((c->closed_cnt >= 5u) &&
            ((HAL_GetTick() - c->closed_tick) >= 20u) &&
            ((HAL_GetTick() - c->reopen_tick) >= 200u))
        {
            c->closed_cnt = 0u;
            c->reopen_tick = HAL_GetTick();
            c->rx_len = 0u;

            if (socket(sn, Sn_MR_TCP, WEB_SRV_PORT, 0u) == (int8_t)sn)
            {
                if (listen(sn) == SOCK_OK)
                {
                    W5500_ReportSockOk();
                }
                else
                {
                    W5500_ReportSockFail();
                }
            }
            else
            {
                W5500_ReportSockFail();
            }
        }
        break;

    case SOCK_INIT:
        c->closed_cnt = 0u;
        (void)listen(sn);
        break;

    default:
        /* SOCK_LISTEN 及过渡状态，什么都不碰 */
        c->closed_cnt = 0u;
        break;
    }
}

/* ★ 只重开 HTTP 的 socket 2~4（自愈用，2026-11-30 加）
 * 做什么：清通道状态，逐个 close + socket + listen，返回真正 LISTEN 成功的个数。
 * 为什么单独一个：自愈要拿"开了几个"做分步报告，Web_SrvInit 只回 0/-1。
 * 影响什么：只动 socket 2~4 和 s_ch / g_web_busy，不碰其它服务。
 * 怎么验证：WDRST S 里 s2=3 表示三个 socket 都监听成功。
 */
int8_t Web_SrvReopen(void)
{
    uint8_t i;
    uint8_t ok = 0u;

    (void)memset(s_ch, 0, sizeof(s_ch));
    g_web_busy = 0u;

    /* 三个 socket 全部监听 80 端口
     * 一个 socket 只能接一条连接，所以并发上限就是个数 */
    for (i = 0u; i < WEB_SN_COUNT; i++)
    {
        uint8_t sn = (uint8_t)(WEB_SN_FIRST + i);

        close(sn);

        if (socket(sn, Sn_MR_TCP, WEB_SRV_PORT, 0u) != (int8_t)sn)
        {
            continue;
        }

        if (listen(sn) == SOCK_OK)
        {
            ok++;
        }
    }

    if (ok == 0u)
    {
        W5500_ReportSockFail();
        return -1;
    }

    W5500_ReportSockOk();
    return (int8_t)ok;
}

int8_t Web_SrvInit(void)
{
    return (Web_SrvReopen() > 0) ? 0 : -1;
}

void Web_SrvPoll(void)
{
    static uint32_t s_last = 0u;
    static uint8_t  s_rr   = 0u;

    if ((HAL_GetTick() - s_last) < WEB_POLL_MS)
    {
        return;
    }
    s_last = HAL_GetTick();

    /* 2026-11-30 加：跟踪 ESP32 业务帧 ACK 的最后变化时刻
     * 为什么放在限速之后：1 ms 最多读一次指针，其余时间零开销
     * 影响什么：两个静态 uint32；只读 Link 统计，不推进任何链路状态 */
    {
        uint32_t biz = Link_GetStats()->biz_ok;

        if (biz != s_biz_ok_seen)
        {
            s_biz_ok_seen = biz;
            s_biz_ok_tick = HAL_GetTick();
        }
    }

    /* 每次只查一个 socket，三个轮流
     * 这样 SPI 访问频率固定，和 socket 数量无关 */
    Web_ChanPoll(s_rr);
    s_rr = (uint8_t)((s_rr + 1u) % WEB_SN_COUNT);
}
