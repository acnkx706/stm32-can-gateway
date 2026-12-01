#ifndef __LINK_ESP_H
#define __LINK_ESP_H

/*==============================================================================
 *  F407 ↔ ESP32 双 UART 链路驱动
 *
 *  ★ 本文件是对外契约
 *    · 允许：尾部追加字段、新增函数（追加不动已有语义）
 *    · 禁止：修改或删除已有声明的语义和顺序（net_tcp.c 与 ESP32 都按现有顺序读）
 *
 *  ★ 两个通道各管什么
 *    数据面 USART6：PC6 = TX，PC7 = RX，AF8。只跑二进制帧，不做文本。
 *    控制面 USART2：PA2 = TX，PA3 = RX，AF7。只跑 ASCII 行命令。
 *    分开的理由是控制命令不能被大数据流堵在后面，否则改个波特率要等几秒。
 *
 *============================================================================*/

#include "main.h"

/* ★ 两个通道的速率策略
 *
 * 控制面固定 115200，永远不提速。数据面按 115200 → 921600 → 2000000
 * → 4000000 往上爬。原因不是懒得写，是时钟算不出来：
 *
 *   USART6 挂 APB2 = 84 MHz，OVER8 时 波特率 = 84M / (8 × USARTDIV)
 *     4 Mbaud 需要 USARTDIV = 2.625，小数 0.625 × 8 = 5，整数，精确
 *     2 Mbaud 需要 USARTDIV = 5.25，  小数 0.25  × 8 = 2，整数，精确
 *     921600 算出来 923076，偏差 +0.16%，可接受
 *
 *   USART2 挂 APB1 = 42 MHz，同样的公式
 *     4 Mbaud 需要 USARTDIV = 1.3125，小数 0.3125 × 8 = 2.5，
 *     不是整数，只能取 2 或 3，实际会偏到 4.2 或 4.08 Mbaud，
 *     偏差约 5%，串口容不下这个量级，必然错位
 *
 * 结论：控制面留在 115200 反而更好，数据面跑飞了还能靠它救。
 */
#define LINK_BAUD_CTRL      115200u
#define LINK_BAUD_DEFAULT   115200u

/* ★ 数据面帧格式
 *
 * 偏移   长度              内容
 *   0     1                 帧头一 0xAA
 *   1     1                 帧头二 0x55
 *   2     1                 帧序号，0..255 循环
 *   3     1                 payload 长度，本版固定 LINK_PAYLOAD_LEN
 *   4     N                 payload
 *  4+N    2                 CRC16-CCITT，大端
 *
 * CRC 覆盖范围：从偏移 LINK_CRC_OFF（= 0）起共 LINK_CRC_LEN（= 4+N）字节，
 * 也就是把两个帧头、序号、长度、payload 全算进去。
 *
 * 为什么把帧头也算进 CRC：接收侧是先扫到 0xAA 0x55 才当成一帧开头的，
 * 数据区里偶尔会凑巧出现这两个字节。把帧头纳入校验之后，
 * 这种假同步会因为 CRC 不过而被立刻丢掉，不用等到解析 payload 才发现。
 *
 * 代价只有两个字节的运算，不值得为它省。
 */
#define LINK_FRAME_HEAD     0xAAu
#define LINK_FRAME_HEAD2    0x55u
#define LINK_PAYLOAD_LEN    32u
#define LINK_FRAME_LEN      (4u + LINK_PAYLOAD_LEN + 2u)

/* ★ CRC 覆盖口径，收发两侧都必须用这两个宏，不许各写各的
 * · 曾经出过一次口径不一致：头文件写"含帧头"，实现说明写"从序号开始"，
 *   差了两个字节，真机表现为每一帧都能收到但全判 bad
 * · 所以把区间收成宏，改口径只动这两行
 */
#define LINK_CRC_OFF        0u
#define LINK_CRC_LEN        (4u + LINK_PAYLOAD_LEN)     /* 36 字节 */

/* ★ 控制面命令字，全部以 CRLF 结尾
 *
 * 主机发                 ESP32 回
 * PING                   PONG <ms>
 * STAT                   STAT u1rx=.. u1tx=.. u2rx=.. u2tx=.. u1e=.. u2e=..
 * BAUD <n>               OK <n>   回完立刻改速率
 * E1ON / E1OFF           OK
 *
 * 为什么波特率命令要回 ACK：改速率是双方同时动作，
 * 谁先改谁就听不到对方了。必须约定"收到 ACK 之后再改"，
 * 否则两边各改各的，改完就再也对不上。
 */
#define LINK_CMD_PING       "PING"
#define LINK_CMD_STAT       "STAT"
#define LINK_CMD_BAUD       "BAUD"
#define LINK_REPLY_PONG     "PONG"
#define LINK_REPLY_OK       "OK"

/* ★ 单帧超时
 * · 38 字节在 115200 下约 3.3 ms，在 4 Mbaud 下约 0.1 ms
 * · 往返还要算上 ESP32 那个回环任务被调度到的延迟，实测在毫秒级
 * · 20 ms 给足余量，同时不至于因为一帧没回就卡住整轮测试
 */
#define LINK_FRAME_TIMEOUT_MS   20u

/* ★ 返回值
 * · 用正数表示成功、负数表示失败的写法要额外解释，所以这里用枚举
 */
typedef enum
{
    LINK_OK = 0,
    LINK_ERR_PARAM,         /* 参数越界，例如波特率不支持 */
    LINK_ERR_BUSY,          /* 上一轮自测还没跑完 */
    LINK_ERR_INIT,          /* 外设初始化失败 */
    LINK_ERR_TIMEOUT,       /* 等对方回复超时 */
    LINK_ERR_NOACK          /* 对方回了，但不是期望的应答 */
} Link_Ret_t;

/* ★ 通道编号
 * · 自测统计分开记，否则分不清是数据面还是控制面出的问题
 */
typedef enum
{
    LINK_PLANE_DATA = 0,    /* USART6 */
    LINK_PLANE_CTRL = 1     /* USART2 */
} Link_Plane_t;

/* ★ 自测统计
 *
 * 全部是累计值，Link_StartSelfTest 会清零；末尾 7 个 biz_* 是业务帧的计数，
 * 自测清零时会先存后放，不跟着清（理由见字段上方的注释）。
 * frames_lost 和 frames_bad 的区别很重要：
 *   lost 是根本没收到回复，通常是线没接、对方没跑、或者速率对不上；
 *   bad  是收到了但内容不对，那是信号质量问题，该考虑降速或加串联电阻。
 */
typedef struct
{
    uint32_t frames_planned;    /* 本轮计划多少帧 */
    uint32_t frames_sent;       /* 实际发出去多少帧 */
    uint32_t frames_ok;         /* 收到且 CRC 与内容都对 */
    uint32_t frames_bad;        /* 收到了但校验不过 */
    uint32_t frames_lost;       /* 超时没回 */
    uint32_t bytes_sent;        /* 数据面累计发送字节 */
    uint32_t bytes_recv;        /* 数据面累计收到字节 */
    uint32_t round_us_max;      /* 单帧往返耗时最大值，微秒 */
    uint32_t round_us_last;     /* 最近一帧往返耗时，微秒 */
    uint32_t baud;              /* 本轮用的波特率 */
    uint32_t ctrl_ok;           /* 控制面 PING 成功次数 */
    uint32_t ctrl_bad;          /* 控制面应答格式不对的次数 */
    uint32_t ctrl_lost;         /* 控制面超时次数 */
    uint32_t last_ms;           /* 最近一帧完成的时间戳，HAL_GetTick */
    uint8_t  running;           /* 1 表示自测正在进行 */
    uint8_t  last_err;          /* 最近一次 Link_Ret_t，0 表示没错误 */

    /* ★ 2026-11-30 加：业务帧计数，和上面自测的 frames_* 分开
     * · biz_sent 是串口已发完，biz_ok 是对端回 ACK 且序号与长度都对
     * · 自测开始会清零自测计数，这 7 个业务计数先存后放，不跟着清
     * · 为什么分开：每秒一帧的业务摘要和几百帧一轮的自测混在一个数里，
     *   就分不清链路在动是自测还是真实业务
     */
    uint32_t biz_sent;
    uint32_t biz_ok;
    uint32_t biz_lost;          /* 超时没等到 ACK */
    uint32_t biz_ack_bad;       /* ACK 到了但序号或长度对不上 */
    uint32_t biz_busy;          /* 自测在跑，业务帧被跳过 */
    uint32_t biz_tx_err;        /* 串口发送本身失败 */
    uint8_t  biz_pending;       /* 1 = 有一帧在等 ACK，诊断用 */

    /* ★ 2026-11-30 加：控制面接收诊断（USART2 中断环）
     * · ctrl_rx   从环里读出的字节数，不涨说明对端根本没在本机 RX 上发东西
     * · ctrl_ore  环满或硬件溢出次数，不为 0 说明收得比读得快
     * · ctrl_line 拼完的整行数，用来区分"字节到了但没成行"
     */
    uint32_t ctrl_rx;
    uint32_t ctrl_ore;
    uint32_t ctrl_line;
} Link_Stats_t;

/* ★ 初始化两路串口
 *
 * 做什么：开 USART6 和 USART2 的时钟、配 PC6/PC7 与 PA2/PA3 为复用脚、
 *         按 LINK_BAUD_DEFAULT 初始化两个外设，把统计清空。
 *
 * 为什么自己配 GPIO 而不走 HAL_UART_MspInit：那个函数在本工程里
 *         只写了 USART1 的分支，加分支要动 usart.c，而这个文件是
 *         共用文件，能不动就不动。自己开时钟配脚，MspInit 里没有
 *         匹配分支时会空转，不影响任何东西。
 *
 * 影响什么：占用 PC6/PC7/PA2/PA3 四个引脚和 USART2/USART6 两个外设。
 *         这四个脚在本工程里从未被初始化过，不会和 W5500、SDIO、
 *         LCD、CAN 冲突。
 *
 * 怎么验证：上电串口应打印 [LINK] init ok，TCP 发 LNK 能看到 baud=115200。
 */
HAL_StatusTypeDef Link_Init(void);

/* ★ 开始一轮数据面自测
 *
 * 做什么：把统计清零，记下计划帧数，进入跑态。
 *         之后每调一次 Link_Poll 推进一步，不会在这条语句里等待。
 *
 * 为什么不让它一次跑完：主循环一圈最坏 53 ms，卡在自测里会把
 *         屏幕刷新和 SD 落盘一起拖住，还可能触发看门狗。
 *
 * 怎么验证：TCP 发 LNK 200 115200，返回进度，跑完 running 变 0。
 */
Link_Ret_t Link_StartSelfTest(uint16_t frames);

/* ★ 发一帧业务数据（2026-11-30 加，纯增量，不改已有接口）
 *
 * 做什么：把 32 字节 payload 按头文件的帧格式打包发出，序号与自测共用。
 *         只把数据交给串口，不等待对端 ACK；115200 下 38 字节约 3.3 ms。
 *
 * 为什么加这个口子：契约里没有发任意数据的入口，自测只发固定花样；
 *         业务摘要要上这条线只能新增，不动任何已有声明与语义。
 *
 * 影响什么：自测在跑时返回 LINK_ERR_BUSY，由调用方下一秒再试；
 *         计数记在 Link_Stats_t 的 biz_* 里，与自测分开。
 *
 * 怎么验证：主循环每秒发一帧，对端回 ACK 后 biz_ok 每秒加一；
 *         拔掉对端数据线，biz_sent 照涨而 biz_lost 超时后每秒加一。
 */
Link_Ret_t Link_SendPayload(const uint8_t *payload32);

/* ★ 改数据面速率（控制面不动）
 *
 * 做什么：先在控制面按 115200 发 BAUD <n>，等对方回 OK，
 *         收到之后才把 USART6 改成新速率。控制面始终留在 115200。
 *
 * 为什么必须等 ACK：双方同时改速率，谁先改谁就再也听不到对方，
 *         只能靠上电重新对齐。等 ACK 是唯一能保住链路的顺序。
 *         控制面不提速，就是为了在这条命令本身失败时还有退路。
 *
 * 影响什么：这条会阻塞最多 200 ms，只适合在测试流程里调，
 *         不要放在主循环里周期性调用。
 *
 * 怎么验证：115200 下发 LINK_SetBaud(921600)，返回 LINK_OK 之后
 *         控制面 STAT 仍能拿到回复，说明两边都切过去了。
 */
Link_Ret_t Link_SetBaud(uint32_t baud);

/* ★ 控制面单次 PING
 *
 * 做什么：发一行 PING，等 PONG 开头的回复，最多等 LINK_FRAME_TIMEOUT_MS。
 * 为什么单独留一个入口：数据面挂了之后要靠它判断是"链路死了"
 *         还是"只有数据面有问题"，两种情况处理方式完全不同。
 * 怎么验证：正常时 ctrl_ok 加一，失败时看 ctrl_lost 还是 ctrl_bad。
 */
Link_Ret_t Link_PingCtrl(void);

/* ★ 主循环推进
 *
 * 做什么：自测在跑时收发一帧、校验、累加统计；
 *         自测没跑时什么都不做，只有一次 if 判断。
 *
 * 为什么必须每圈都调：自测靠它推进，调用间隔就是两次帧之间的间隔。
 * 影响什么：跑测时一圈最多多花 LINK_FRAME_TIMEOUT_MS，正常态零开销。
 * 怎么验证：开始自测后 frames_sent 每圈涨一，跑满 planned 就停。
 */
void Link_Poll(void);

/* ★ 取统计只读指针
 * · 返回的是内部结构地址，调用方不要改
 * · 生命周期和程序一样长，不需要释放
 */
const Link_Stats_t *Link_GetStats(void);

/* ★ 把错误码转成短字符串，给人看和给日志用
 * · 返回的是常量字符串，不释放
 */
const char *Link_ErrName(uint8_t code);

#endif /* __LINK_ESP_H */
