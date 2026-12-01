/**
  ******************************************************************************
  * @file    main.c
  * @brief   双板网关主程序：I2C 从机收 F103 遥测，屏上显示，再分三路出口
  ******************************************************************************
  * 做了什么：
  * · I2C 从机（PB8/PB9，地址 0x50）接收 F103 发来的 8 字节遥测帧
  * · LVGL 8.3 画三页（环境 / 网络 / 记录仪），底部导航按钮切页
  * · 三条出口：CAN 转发、UDS 诊断、以太网（5000 命令 / 502 Modbus / 80 HTTP）
  *
  * 为什么 I2C 用中断加短超时：
  * · 主循环每 5 ms 跑一次 lv_timer_handler，被堵住就掉帧
  * · 所以从机收包走中断，主循环只负责"取走已经收好的那一帧"
  *
  * 怎么验证：
  * · 屏上三页数值与串口打印一致，切页立刻是新值
  * · 串口 Q 命令里的各项计数持续增长，不回落
  ******************************************************************************
  */

#include "main.h"
#include "led.h"
#include "usart.h"
#include "lcd_spi_154.h"
#include "lv_port.h"
#include "w5500_port.h"
#include "net_tcp.h"               /* ★ 2026-11-22：TCP 连接与命令通道（5000） */

#include "modbus_tcp.h"
#include "web_srv.h"
#include "can_gw.h"           /* 2026-11-22: Modbus TCP 从站，协议层独立成文件 */
#include "sd_log.h"           /* 2026-11-27: SD 镜像账本，把 CAN 数据落成 CSV */
#include "net_up.h"           /* 2026-11-27: 补传通道，把 REC 里的账本送出去 */
#include "gw_dev.h"           /* 2026-11-27: 设备表，网关自己管"接入了谁" */
#include "can_gw_prof.h"       /* 2026-11-28 加：主循环周期探针，QT 命令读 */
#include "link_esp.h"          /* 2026-11-29 加：F407 与 ESP32 双 UART 链路，LNK 命令入口 */
#include "tof.h"               /* 2026-11-30 加：ToF 激光测距主站，Tof_Poll 挂主循环 */

/* 2026-11-28 加：R0 把主循环搬进一个 FreeRTOS 任务
 * · 必须最先包含 FreeRTOS.h，再由它拉进 task.h 和 portmacro.h
 * · 这两个头只提供类型和 API 声明，不占 RAM、不加中断 */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"


void SystemClock_Config(void);

/* ★ 数据源选择
 * 做什么：CAN_ENABLE = 1 时由 CAN 供数，I2C 从机不启用
 * 为什么：PB8/PB9 被 I2C1 和 CAN1 抢，物理上不能同时用；
 *         CAN 是正式链路，I2C 只是 11-22 之前的临时通路
 * 影响什么：关掉 I2C 后 F103 的 I2C 数据不再进来，一切靠 CAN
 * 怎么验证：串口出现 [CAN] init ok，且 rx 每秒增加 10
 */
#define CAN_ENABLE          1

#define I2C_LINK_ADDR7     0x50u
#define I2C_LINK_FRAME     8u

static I2C_HandleTypeDef hi2c1;

typedef struct
{
    int16_t  temp_x100;
    uint16_t humi_x10;
    uint32_t press_pa;

    /* 2026-11-24 加：0x103 帧带来的量 */
    uint16_t vbat_mv;
    uint16_t light;
    int16_t  ax;
    int16_t  ay;
    int16_t  az;
    int16_t  gx;
    int16_t  gy;
    int16_t  gz;
} GwReg_t;

static GwReg_t   g_reg;
static uint32_t  g_data_frames = 0u;
static uint32_t  g_i2c_err_count = 0u;

/* I2C 从机收帧缓冲
 * · HAL 的从机接收是"给一块内存、收满再中断"，所以必须常驻
 * · 不能用局部数组：回调返回时 HAL 还在往这块内存里写
 */
static uint8_t   s_i2c_buf[I2C_LINK_FRAME];

/* LVGL 页面对象与当前页 */
/* 2026-11-27 改：页面从 3 个平级页改成"一级 + 二级 + 三级"
 * 为什么：网关要能"进入"一台设备看详情，而不是所有信息摊在一页上。
 * 结构：
 *   一级  ENV / NET / LINK   —— 底部三个按钮切换
 *   二级  DEV  —— 从 LINK 点某张设备卡进来，看这台设备现在在给什么
 *   三级  REC  —— 从 DEV 的 "RECORD" 进来，看这台设备记录了多少
 * 返回：二级/三级页有 BACK，编码器转过去按一下即可 */
#define UI_PAGE_ENV    0u
#define UI_PAGE_NET    1u
#define UI_PAGE_LINK   2u
#define UI_PAGE_DEV    3u
#define UI_PAGE_REC    4u
#define UI_PAGE_N      5u

#define UI_NAV_MAX     8u

static lv_obj_t *s_pages[UI_PAGE_N];

/* 导航栈：进二级/三级时把上一页压进来，BACK 时弹出去 */
static uint8_t s_nav_stack[UI_NAV_MAX];
static uint8_t s_nav_depth;

/* 当前从 LINK 点进来的是哪个设备槽位。
 * 不用 static：调试时用 ST-Link 写这个值就能指定看哪台设备的二/三级页，
 * 不用真的转编码器去点（本板屏幕在外壳里，现场也看不到）。 */
uint8_t g_dev_sel;
#define s_dev_sel  g_dev_sel

/* 2026-11-27 加：页面切换历史（调试用）
 * 为什么：用 ST-Link 写 g_page_cur 之后它自己变回去了，光看结果查不出是谁改的。
 *   把每次切页的 (tick, 从哪页, 到哪页, 谁调的) 记进环形缓冲，读出来就知道顺序。
 * 影响什么：32 项 x 8 字节 = 256 字节 RAM，只在切页时写一次。
 * 怎么验证：ST-Link 读 g_ui_hist，应能看到 0 -> 2 -> 4 这样的序列。 */
typedef struct { uint32_t tick; uint8_t from; uint8_t to; uint8_t why; uint8_t pad; } UiHist_t;
UiHist_t g_ui_hist[32];
uint8_t  g_ui_hist_i;

/* 2026-11-27 改：不再用 static。
 * 为什么：第 3 页的渲染只在"当前就是第 3 页"时才跑（省 CPU），
 *   而调试时没法按按钮切页 —— 把它暴露出来就能用 ST-Link 写 2 直接切过去，
 *   再读 g_ui_line 看界面到底显示什么。 */
uint8_t g_page_cur = 0u;
#define s_page_cur  g_page_cur
static uint32_t  s_btn_cnt = 0u;
/* ★ 新界面的配色（2026-11-24）
 * · 整屏只用这几个颜色，保证风格统一；要调色只改这里
 * · 用宏而不是常量表：lv_color_make 是 inline 函数，展开后不占 RAM
 */
#define UI_C_PANEL   lv_color_make(0x12, 0x18, 0x20)   /* 顶栏底色 */
#define UI_C_DIM     lv_color_make(0x8A, 0x8A, 0x8A)   /* 次要文字 */
#define UI_C_OK      lv_color_make(0x00, 0xE0, 0x70)   /* 正常 */
#define UI_C_WARN    lv_color_make(0xFF, 0xC0, 0x00)   /* 警告 */
#define UI_C_ERR     lv_color_make(0xFF, 0x40, 0x40)   /* 异常 */
#define UI_C_ACCENT  lv_color_make(0x00, 0xA0, 0xFF)   /* 强调（低温、湿度）*/
#define UI_C_OFF     lv_color_make(0x40, 0x40, 0x40)   /* 熄灭 */

/* ★ 新界面的控件句柄（2026-11-24）
 * · 和上面那批旧句柄并存：改造分三步走，第一步只加声明，旧的 Ui_Create 照常工作
 * · 三步走完再删旧句柄，中间任何一步都保持可编译
 */
static lv_obj_t *s_led_can;         /* 顶栏 CAN 状态灯 */
static lv_obj_t *s_led_net;         /* 顶栏网口状态灯 */
static lv_obj_t *s_lab_can;         /* 顶栏 CAN 文字 */
static lv_obj_t *s_lab_clock;       /* 顶栏时钟 */

/* ★ 2026-11-30 改：首页从"温湿度气压三表盘"换成"网关自画像"
 * 做什么：CAN 总帧率、两路分帧率、转发/丢弃/错误、TCP、设备数、运行时长
 * 为什么：温湿度气压是记录仪看到的数据，摆在网关首页会让它像传感器附件；
 *   这些计数才是网关自己在干的事，环境量已移到设备详情页
 * 影响什么：只换首页 label，不新增页面，不动导航栈和编码器映射
 * 怎么验证：TCP 发 UI，回包九个字段与屏幕逐字一致
 */
static lv_obj_t *s_lab_fps;          /* 首页大数字：CAN1+CAN2 总帧率 */
static lv_obj_t *s_lab_can1;         /* CAN1 分帧率 */
static lv_obj_t *s_lab_can2;         /* CAN2 分帧率 */
static lv_obj_t *s_lab_fwd;          /* 转发成功计数 */
static lv_obj_t *s_lab_drop;         /* 转发丢弃计数 */
static lv_obj_t *s_lab_err;          /* CAN 应答错误计数 */
static lv_obj_t *s_lab_tcpst;        /* 命令通道状态，断开显示 -- */
static lv_obj_t *s_lab_devs;         /* 在线/总设备数 */
static lv_obj_t *s_lab_up;           /* 运行时长 HH:MM:SS */

/* ★ 2026-11-30 加：首页 label 的文字镜像，供 TCP 的 UI 命令回读
 * 做什么：label 写什么就原样抄进这里，UI 命令只回这份镜像
 * 为什么：本板没有串口，屏幕装在外壳里；镜像给"回包 = 屏幕"留独立证据
 * 影响什么：9 格 x 12 字节 = 108 字节 RAM；故意不用 static，SWD 能直接读
 * 怎么验证：TCP 发 UI，回包应与 -r8 读到的 g_ui_home 逐字一致
 */
#define UI_HOME_FPS    0u
#define UI_HOME_CAN1   1u
#define UI_HOME_CAN2   2u
#define UI_HOME_FWD    3u
#define UI_HOME_DROP   4u
#define UI_HOME_ERR    5u
#define UI_HOME_TCP    6u
#define UI_HOME_DEV    7u
#define UI_HOME_UP     8u
#define UI_HOME_N      9u

char g_ui_home[UI_HOME_N][12];

static lv_obj_t *s_led_tcp;         /* 网络页的 TCP 指示灯 */
static lv_obj_t *s_lab_tcp;
static lv_obj_t *s_chart_rate;      /* 帧率曲线 */
static lv_chart_series_t *s_ser_rate;
static lv_obj_t *s_lab_mb;
static lv_obj_t *s_lab_canf;        /* 网络页的帧率数字 */
static lv_obj_t *s_lab_mem;

/* ★ 2026-11-30 加：帧率采样结果，供网络页画曲线
 * 做什么：s_rate_now 存最近一秒算出的 CAN 帧率，s_rate_new 表示本轮有没有新值
 * 为什么放文件级：采样挪到了 Ui_Update 的公共段，网络页分支只读这两个变量
 * 影响什么：多 8 字节静态 RAM，不创建 LVGL 对象
 * 怎么验证：网络页每秒只前进一个点，切页不补画离开期间的点
 */
static uint32_t s_rate_now = 0u;     /* 最近一秒的 CAN 帧率，已按 60 封顶 */
static uint8_t  s_rate_new = 0u;     /* 1 = 本轮有新帧率，网络页该画点 */

/* 2026-11-27 改：第 3 页从"记录仪专属页"换成"设备卡片列表"
 * 为什么改：原来这页写死了记录仪的 8 个状态位、seq、版本，再加 F103 的两行传感器，
 *   等于网关把自己的界面刻成了记录仪的样子，看不出它是个独立网关。
 * 现在改成"网关接入了谁"：每台设备一张卡，在线画绿、拔掉变灰、2 秒后消失。
 * 卡片数量固定，不在运行时 create/destroy LVGL 对象，省 RAM 也不会内存碎片。 */
static lv_obj_t *s_lab_devcnt;                  /* "DEVICES 2/2" */
static lv_obj_t *s_dev_list;                    /* 卡片滚动容器 */
static lv_obj_t *s_dev_card[GW_DEV_MAX];        /* 卡片底板 */
static lv_obj_t *s_dev_led[GW_DEV_MAX];         /* 在线状态点 */
static lv_obj_t *s_dev_name[GW_DEV_MAX];        /* 设备名 */
static lv_obj_t *s_dev_rate[GW_DEV_MAX];        /* 每秒多少单位 */
static lv_obj_t *s_dev_caps[GW_DEV_MAX];        /* 它能记录什么 */
static lv_obj_t *s_dev_stat[GW_DEV_MAX];        /* 记录了多少 */

/* 2026-11-27 加：把第 3 页实际写进 label 的文字再镜像一份到 RAM
 * 为什么：本板没有板载串口，屏幕又装在外壳里，接 ST-Link 的人看不到画面。
 *   只有把"实际设上去的字符串"抄一份，才能用 -r8 验证界面内容，
 *   而不是靠"代码看起来应该显示对"来猜。
 * 影响什么：2 槽 x 3 行 x 24 字节 = 144 字节 RAM，每帧拷一次可忽略。
 * 怎么验证：ST-Link 读 g_ui_line，应与屏幕一致。 */
/* 2026-11-27 修：每行 24 字节装不下 8 项全开的能力串
 * ("T/H/P/ACC/GYRO/LUX/DIST/VBAT" = 28 字符)，最后一项会被截掉。改成 32。 */
char g_ui_line[GW_DEV_MAX][3][32];

/* 二级/三级页的文本镜像，理由同上：接 ST-Link 的人看不到屏幕。
 * [0..6] 二级页七行，[7..13] 三级页七行，每组 24 字节。 */
char g_ui_sub[14][24];

/* 2026-11-27 加：复位原因与异常现场（调试用）
 * 为什么：之前用户"点两下就重启"，但重启后什么都看不出来 ——
 *   分不清是看门狗咬的（代码卡死）、硬件异常（踩内存/野指针）、还是真断电。
 *   读 RCC_CSR 的复位标志就能分开，代价是启动时读一个寄存器。
 * 怎么验证：ST-Link 读 g_reset_csr 的位含义 ——
 *   bit23 IWDGRSTF=看门狗, bit24 SFTRSTF=软件复位, bit26 PINRSTF=复位脚,
 *   bit27 PORRSTF=上电；g_hardfault_pc 非 0 说明进过 HardFault。 */
volatile uint32_t g_reset_csr;
volatile uint32_t g_hardfault_pc;
volatile uint32_t g_hardfault_lr;


/* 二级/三级页的刷新节流。
 * 为什么：这两页有 7~8 个 label，Ui_Update 每 5 ms 跑一次，
 *   不节流的话每秒重设上千次文字（每次都 alloc/free），白白耗 CPU 也加剧堆碎片。
 *   250 ms 对"看数字"完全够用。 */
static uint32_t s_sub_tick;

/* ★ 2026-11-26 加：第二块 F103 的传感器数据，定义在 can_gw.c */
extern volatile uint32_t g_node_beam;
extern volatile uint8_t  g_node_st;
extern volatile uint16_t g_node_beam_ao;
extern volatile uint16_t g_node_ir_ao;
extern volatile uint8_t  g_node_do;
extern volatile uint8_t  g_node_near;

static lv_obj_t *s_btns[3];         /* 底部导航按钮，切页时改高亮 */

/* 二级/三级页专用：返回上一级。和上面三个按钮占同一个位置，
 * 一级页时隐藏，进了子页才显示 —— 复用同一块区域，不用重新布局 */
static lv_obj_t *s_btn_back;

/* 二级页（设备详情）的控件 */
static lv_obj_t *s_dev_t_name;      /* 设备名 */
static lv_obj_t *s_dev_t_state;     /* ONLINE / LOST */
static lv_obj_t *s_dev_t_frames;    /* 帧数 */
static lv_obj_t *s_dev_t_units;     /* 单位计数 */
static lv_obj_t *s_dev_t_rate;      /* 速率 */
static lv_obj_t *s_dev_t_last;      /* 最后收帧距今 */
static lv_obj_t *s_dev_t_ids;       /* ID 段，用来区分同类的两台设备 */
static lv_obj_t *s_env_line;        /* 2026-11-30 加：记录仪的温湿度气压一行摘要 */
static lv_obj_t *s_btn_record;      /* 进三级的按钮（注意：这是按钮，不是文字） */

/* 2026-11-27 修：按钮里的文字单独存一个指针。
 * 为什么：之前写成 lv_label_set_text(s_btn_record, ...)，把 lv_btn 当成 lv_label
 *   去解引用，写到了结构体里错误的偏移上 —— 内存被踩坏，多点几下就复位。
 * 命名约定：s_btn_* 是按钮，s_lab_* 是标签，s_lab_record 是按钮里那段文字。 */
static lv_obj_t *s_lab_record;

/* 三级页（记录详情）的控件：只显示记录仪那套落盘信息 */
static lv_obj_t *s_rec_t_title;
static lv_obj_t *s_rec_t_file;
static lv_obj_t *s_rec_t_lines;
static lv_obj_t *s_rec_t_bytes;
static lv_obj_t *s_rec_t_flush;
static lv_obj_t *s_rec_t_wr;
static lv_obj_t *s_rec_t_sc;

/* I2C1 引脚：PB8=SCL / PB9=SDA，AF4，开漏
 * · 为什么开漏：I2C 是线与总线，靠外部上拉，推挽会顶死
 * · 板上上拉约 40k（偏大），所以把速率压到 50 kHz
 */
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef gpio = {0};

    if (hi2c->Instance != I2C1)
    {
        return;
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode      = GPIO_MODE_AF_OD;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* ★ I2C 中断优先级
     * · 从机收包必须走中断：主循环要刷屏，没空一直轮询
     * · 抢占优先级 6，只比 HAL 时基高：收帧不能被半路截断
     */
    HAL_NVIC_SetPriority(I2C1_EV_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_SetPriority(I2C1_ER_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
}

/* ★ I2C1 事件中断
 * · startup 里给的是 WEAK 定义，这里覆盖它，原样转给 HAL
 * · 不在中断里做业务：取数据放在 HAL 的完成回调里
 */
void I2C1_EV_IRQHandler(void)
{
    HAL_I2C_EV_IRQHandler(&hi2c1);
}

void I2C1_ER_IRQHandler(void)
{
    HAL_I2C_ER_IRQHandler(&hi2c1);
}

static HAL_StatusTypeDef I2C_Link_Init(void)
{
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 50000u;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = (uint32_t)I2C_LINK_ADDR7 << 1;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0u;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;

    return HAL_I2C_Init(&hi2c1);
}

static void Bridge_Parse(const uint8_t *d)
{
    g_reg.temp_x100 = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
    g_reg.humi_x10 = (uint16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
    g_reg.press_pa  = (uint32_t)d[4]
                    | ((uint32_t)d[5] << 8)
                    | ((uint32_t)d[6] << 16)
                    | ((uint32_t)d[7] << 24);
}

/* ★ 挂上从机接收
 * · HAL 的 Slave_Receive_IT 是一次性的：收满一份就停，不会自动再挂
 * · 所以每取走一帧都要再调一次，否则只能收到第一帧
 */
static void I2C_Link_Arm(void)
{
    (void)HAL_I2C_Slave_Receive_IT(&hi2c1, s_i2c_buf, I2C_LINK_FRAME);
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance != I2C1)
    {
        return;
    }

    Bridge_Parse(s_i2c_buf);
    g_data_frames++;
    I2C_Link_Arm();
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance != I2C1)
    {
        return;
    }

    g_i2c_err_count++;

    /* ★ 出错后整机重建：HAL 的从机状态机容易卡在忙态，DeInit 是可靠的清法 */
    (void)HAL_I2C_DeInit(&hi2c1);
    if (I2C_Link_Init() == HAL_OK)
    {
        I2C_Link_Arm();
    }
}

/* ★ 旋钮按键按下时做什么
 * 做什么：计数加一、更新屏幕上的计数、翻转板上 LED、串口打印一行
 * 为什么：按键如果没有任何可见反馈，就分不清是没按到还是软件没响应
 * 影响什么：只改一个标签和一个 IO，不碰网络和数据链路
 * 怎么验证：每按一次，屏幕 P 后面的数字加 1，板上 LED 翻转一次
 */
/* ★ 切换页面
 * 做什么：在数据页和网络状态页之间切换，用隐藏标志控制
 * 为什么用隐藏而不是删了重建：重建要消耗 LVGL 堆，屏幕还会闪一下
 * 影响什么：只改两个容器的隐藏标志，不重新排版
 * 怎么验证：按旋钮，DATA 按钮回到数据页，NET 按钮切到网络页
 */
/* ★ 造一个标签（2026-11-24）
 * · 只做三件事：创建、设字体、设颜色；位置由调用者另外设
 * · 不做成"全部参数"的版本：这个界面只有二十来个标签，多一层封装反而难读
 */
static lv_obj_t *Ui_MkLabel(lv_obj_t *parent, const char *txt,
                            const lv_font_t *font, lv_color_t color)
{
    lv_obj_t *o = lv_label_create(parent);

    lv_label_set_text(o, txt);
    lv_obj_set_style_text_font(o, font, 0);
    lv_obj_set_style_text_color(o, color, 0);

    return o;
}

/* ★ 造一个指示灯（2026-11-24）
 * · 必须清掉 CLICKABLE：lv_led 默认可点，留着会被编码器的 group 选中，
 *   滚轮一晃焦点就跑到灯上，按下去什么都不会发生，这种问题很难查
 */
static lv_obj_t *Ui_MkLed(lv_obj_t *parent, lv_coord_t x, lv_coord_t y,
                          lv_coord_t size, lv_color_t color)
{
    lv_obj_t *o = lv_led_create(parent);

    lv_obj_set_size(o, size, size);
    lv_obj_set_pos(o, x, y);
    lv_led_set_color(o, color);
    lv_led_set_brightness(o, 255);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_CLICKABLE);

    return o;
}
static void Ui_SetPage(uint8_t page)
{
    uint8_t i;

    if (page >= UI_PAGE_N)
    {
        page = UI_PAGE_ENV;
    }
    if (s_pages[page] == NULL)
    {
        return;                        /* 还没建出来（Ui_Create 期间会被调到） */
    }

    for (i = 0u; i < UI_PAGE_N; i++)
    {
        if (s_pages[i] == NULL)
        {
            continue;
        }
        if (i == page)
        {
            lv_obj_clear_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);
        }
        else
        {
            lv_obj_add_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);
        }
    }

    /* 底部区：一级页显示 ENV/NET/LINK 并高亮当前，二级/三级页只显示 BACK */
    for (i = 0u; i < 3u; i++)
    {
        if (s_btns[i] == NULL)
        {
            continue;
        }

        if (page <= UI_PAGE_LINK)
        {
            lv_obj_clear_flag(s_btns[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_style_bg_color(s_btns[i],
                                      (i == page) ? lv_color_make(0x00, 0x6E, 0x3C)
                                                  : lv_color_make(0x1C, 0x1C, 0x1C), 0);
        }
        else
        {
            lv_obj_add_flag(s_btns[i], LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (s_btn_back != NULL)
    {
        if (page > UI_PAGE_LINK)
        {
            lv_obj_clear_flag(s_btn_back, LV_OBJ_FLAG_HIDDEN);
        }
        else
        {
            lv_obj_add_flag(s_btn_back, LV_OBJ_FLAG_HIDDEN);
        }
    }

    /* 记一笔：从哪页跳到哪页，why 由 Ui_Push/Ui_Pop 回填 */
    {
        uint32_t slot = (uint32_t)g_ui_hist_i % 32u;

        g_ui_hist[slot].tick = HAL_GetTick();
        g_ui_hist[slot].from = s_page_cur;
        g_ui_hist[slot].to   = page;
        g_ui_hist[slot].why  = 0u;
        g_ui_hist_i++;
    }

    s_page_cur = page;

    /* 2026-11-27 加：切到设备列表页时，焦点直接放到第一张卡上。
     * 为什么：group 里还有底部三个按钮，焦点如果停在 ENV/NET/LINK 上，
     *   用户以为在选设备、一按却切了页，看起来就像"点进去没有数据"。
     * 现在进列表页一定是先选中第一台设备。 */
    if (page == UI_PAGE_LINK)
    {
        /* 2026-11-30 改：焦点放到第一张"可见"的卡上。
         * 原来固定 s_dev_card[0]；如果 0 号槽空着，这页进去焦点还停在
         * 底部按钮上，转旋钮会先切页，看起来像"点进去没数据" */
        for (i = 0u; i < GW_DEV_MAX; i++)
        {
            if ((s_dev_card[i] != NULL) &&
                (lv_obj_has_flag(s_dev_card[i], LV_OBJ_FLAG_HIDDEN) == false))
            {
                lv_group_focus_obj(s_dev_card[i]);
                break;
            }
        }
    }
    else if ((page == UI_PAGE_DEV) && (s_lab_record != NULL))
    {
        lv_group_focus_obj(s_btn_record);   /* 二级页：默认选中 RECORD */
    }
}

/* 进入下一级：把当前页压栈，再切过去 */
static void Ui_Push(uint8_t page)
{
    if (s_nav_depth < UI_NAV_MAX)
    {
        s_nav_stack[s_nav_depth] = s_page_cur;
        s_nav_depth++;
    }
    Ui_SetPage(page);
    g_ui_hist[(uint32_t)(g_ui_hist_i + 31u) % 32u].why = 1u;   /* 1 = Push */
}

/* 返回上一级：从栈里弹出来；栈空就回 ENV */
static void Ui_Pop(void)
{
    uint8_t back;

    if (s_nav_depth > 0u)
    {
        s_nav_depth--;
        back = s_nav_stack[s_nav_depth];
    }
    else
    {
        back = UI_PAGE_ENV;
    }
    Ui_SetPage(back);
    g_ui_hist[(uint32_t)(g_ui_hist_i + 31u) % 32u].why = 2u;   /* 2 = Pop */
}

/* ★ 旋钮按键按下时做什么
 * 做什么：切到按钮对应的页面，翻转板上 LED，串口打一行
 * 为什么：按键要有可见反馈，否则分不清是没按到还是软件没响应
 * 影响什么：只切页面和一个 IO，不碰网络和数据链路
 * 怎么验证：按 DATA 回到数据页，按 NET 切到网络页，LED 翻转
 */
/* ★ 2026-11-27 加：点了设备卡片 → 进这台设备的详情页（二级）
 * 做什么：记下点的是哪个槽位，压栈进 DEV 页
 * 为什么用 user_data 传槽位：所有卡片共用同一个回调，不用给每张卡写一个函数
 * 影响什么：只改导航状态，不动任何数据
 * 怎么验证：编码器转到某张卡上按一下，应进入详情页且显示对应设备 */
/* 2026-11-28 加：卡片拿到焦点就滚进可见区
 *
 * 做什么
 *   旋钮转到哪张卡，列表就滚到哪张卡，和网页往下翻一样。
 *
 * 为什么
 *   卡片按 GW_DEV_MAX 建，240x148 的列表区只放得下两张 66 高的卡，
 *   第三张只露 8 px。与其把卡压扁，不如让它滚，设备数量以后还会加。
 *
 * 影响什么
 *   只在焦点变化时滚一次，不动任何数据显示逻辑。
 *
 * 怎么验证
 *   接三台设备，旋钮转到第三张卡，列表应滚到底，卡片落在 82..148
 *   （绝对 124..190），完整可见。
 */
static void Ui_DevFocused(lv_event_t *e)
{
    lv_obj_scroll_to_view(lv_event_get_target(e), LV_ANIM_ON);
}

static void Ui_DevClicked(lv_event_t *e)
{
    uint32_t idx;
    const GwDev_t *d;

    if (lv_event_get_code(e) != LV_EVENT_CLICKED)
    {
        return;
    }

    idx = (uint32_t)(uintptr_t)lv_event_get_user_data(e);
    if (idx >= GW_DEV_MAX)
    {
        return;
    }

    d = GwDev_Get((uint8_t)idx);
    if ((d == NULL) || (d->used == 0u))
    {
        return;                        /* 空槽位不该被点到 */
    }

    s_dev_sel = (uint8_t)idx;
    Ui_Push(UI_PAGE_DEV);
}

/* ★ 2026-11-27 加：设备详情页里的 RECORD → 进三级（记录详情） */
static void Ui_RecordClicked(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_CLICKED)
    {
        Ui_Push(UI_PAGE_REC);
    }
}

/* ★ 返回按钮：弹一级出去 */
static void Ui_BackClicked(lv_event_t *e)
{
    if (lv_event_get_code(e) == LV_EVENT_CLICKED)
    {
        Ui_Pop();
    }
}

static void Ui_BtnClicked(lv_event_t *e)
{
    uint32_t idx;

    if (lv_event_get_code(e) != LV_EVENT_CLICKED)
    {
        return;
    }

    /* 按钮编号在创建时通过 user_data 带进来：0 是数据页，1 是网络页 */
    idx = (uint32_t)(uintptr_t)lv_event_get_user_data(e);

    s_btn_cnt++;
    Ui_SetPage((uint8_t)idx);

    HAL_GPIO_TogglePin(LED1_PORT, LED1_PIN);

    printf("[KEY] page %u, press %lu\r\n", (unsigned)idx,
           (unsigned long)s_btn_cnt);
}

static void Ui_Create(void)
{
    lv_obj_t *scr = lv_scr_act();
    lv_obj_t *panel;
    lv_obj_t *btn;
    lv_obj_t *lab;
    lv_group_t *grp;
    lv_indev_t *indev;
    uint8_t i;

    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    /* ---- top status bar: CAN led + clock + net led ---- */
    panel = lv_obj_create(scr);
    lv_obj_remove_style_all(panel);
    lv_obj_set_size(panel, 240, 26);
    lv_obj_set_pos(panel, 0, 0);
    lv_obj_set_style_bg_color(panel, UI_C_PANEL, 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);

    s_led_can = Ui_MkLed(panel, 7, 8, 10, UI_C_ERR);
    s_lab_can = Ui_MkLabel(panel, "CAN", &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(s_lab_can, 21, 5);

    s_lab_clock = Ui_MkLabel(panel, "--:--:--", &lv_font_montserrat_16,
                             lv_color_white());
    lv_obj_set_pos(s_lab_clock, 86, 4);

    s_led_net = Ui_MkLed(panel, 196, 8, 10, UI_C_ERR);
    lab = Ui_MkLabel(panel, "ETH", &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(lab, 210, 5);

    /* ---- page containers, stacked, switched by hidden flag ----
     * 2026-11-27：从 3 个扩到 UI_PAGE_N 个（一级 3 页 + 二级 + 三级）。
     * 容器本身不可点，只有里面的卡片和按钮可点。 */
    grp = lv_group_create();           /* 卡片要加进 group，所以提前建 */

    for (i = 0u; i < UI_PAGE_N; i++)
    {
        s_pages[i] = lv_obj_create(scr);
        lv_obj_remove_style_all(s_pages[i]);
        lv_obj_clear_flag(s_pages[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_clear_flag(s_pages[i], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_size(s_pages[i], 240, 158);
        lv_obj_set_pos(s_pages[i], 0, 26);
    }

    /* ---- page 0: gateway self-portrait (2026-11-30 改) ----
     * 做什么：首页只放网关自己的吞吐、转发、链路、设备和运行时长
     * 为什么：温湿度气压属于"设备看到的数据"，已移到设备详情页；
     *   首页是一打开就看到的页，应该回答"网关现在忙不忙"
     * 影响什么：原来的弧和两条 bar 不再创建，省 3 个控件和每次重绘；
     *   布局只用文字和两条 1 px 分隔线，240x158 内容区刚好放下
     * 怎么验证：TCP 发 UI，九个字段与屏幕逐字一致；拔掉网线 TCP 变 --
     */
    s_lab_fps = Ui_MkLabel(s_pages[UI_PAGE_ENV], "--",
                           &lv_font_montserrat_28, lv_color_white());
    lv_obj_align(s_lab_fps, LV_ALIGN_TOP_MID, 0, 0);

    lab = Ui_MkLabel(s_pages[UI_PAGE_ENV], "f/s",
                     &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_align(lab, LV_ALIGN_TOP_MID, 0, 34);

    s_lab_can1 = Ui_MkLabel(s_pages[UI_PAGE_ENV], "CAN1 --",
                            &lv_font_montserrat_16, UI_C_ACCENT);
    lv_obj_set_pos(s_lab_can1, 10, 54);

    s_lab_can2 = Ui_MkLabel(s_pages[UI_PAGE_ENV], "CAN2 --",
                            &lv_font_montserrat_16, UI_C_ACCENT);
    lv_obj_set_pos(s_lab_can2, 124, 54);

    /* 两条 1 px 分隔线，把"吞吐 / 转发 / 状态"三块分开 */
    lab = lv_obj_create(s_pages[UI_PAGE_ENV]);
    lv_obj_remove_style_all(lab);
    lv_obj_clear_flag(lab, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(lab, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(lab, 232, 1);
    lv_obj_set_pos(lab, 4, 76);
    lv_obj_set_style_bg_color(lab, UI_C_OFF, 0);
    lv_obj_set_style_bg_opa(lab, LV_OPA_COVER, 0);

    s_lab_fwd = Ui_MkLabel(s_pages[UI_PAGE_ENV], "FWD 0",
                           &lv_font_montserrat_16, lv_color_white());
    lv_obj_set_pos(s_lab_fwd, 10, 82);

    s_lab_drop = Ui_MkLabel(s_pages[UI_PAGE_ENV], "DROP 0",
                            &lv_font_montserrat_16, lv_color_white());
    lv_obj_set_pos(s_lab_drop, 124, 82);

    s_lab_err = Ui_MkLabel(s_pages[UI_PAGE_ENV], "ERR 0",
                           &lv_font_montserrat_16, UI_C_OK);
    lv_obj_set_pos(s_lab_err, 10, 104);

    s_lab_tcpst = Ui_MkLabel(s_pages[UI_PAGE_ENV], "TCP --",
                             &lv_font_montserrat_16, UI_C_DIM);
    lv_obj_set_pos(s_lab_tcpst, 124, 104);

    lab = lv_obj_create(s_pages[UI_PAGE_ENV]);
    lv_obj_remove_style_all(lab);
    lv_obj_clear_flag(lab, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(lab, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(lab, 232, 1);
    lv_obj_set_pos(lab, 4, 126);
    lv_obj_set_style_bg_color(lab, UI_C_OFF, 0);
    lv_obj_set_style_bg_opa(lab, LV_OPA_COVER, 0);

    s_lab_devs = Ui_MkLabel(s_pages[UI_PAGE_ENV], "DEV 0/0",
                            &lv_font_montserrat_14, lv_color_white());
    lv_obj_set_pos(s_lab_devs, 10, 132);

    s_lab_up = Ui_MkLabel(s_pages[UI_PAGE_ENV], "UP 00:00:00",
                          &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(s_lab_up, 112, 132);

    /* 镜像初值与屏幕初值一致：第一个 5 ms 周期之前 TCP 就可能来 UI 命令 */
    {
        static const char *const init_txt[UI_HOME_N] =
        {
            "--", "--", "--", "0", "0", "0", "--", "0/0", "00:00:00"
        };

        for (i = 0u; i < UI_HOME_N; i++)
        {
            (void)lv_snprintf(g_ui_home[i], sizeof(g_ui_home[i]), "%s",
                              init_txt[i]);
        }
    }

    /* ---- page 1: network, tcp badge + frame rate chart ---- */
    s_led_tcp = Ui_MkLed(s_pages[1], 8, 8, 12, UI_C_ERR);
    s_lab_tcp = Ui_MkLabel(s_pages[1], "TCP DOWN", &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(s_lab_tcp, 26, 5);

    s_chart_rate = lv_chart_create(s_pages[1]);
    lv_obj_set_size(s_chart_rate, 200, 76);
    lv_obj_set_pos(s_chart_rate, 20, 26);
    lv_chart_set_type(s_chart_rate, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(s_chart_rate, 30);
    lv_chart_set_range(s_chart_rate, LV_CHART_AXIS_PRIMARY_Y, 0, 60);
    lv_chart_set_div_line_count(s_chart_rate, 3, 0);
    lv_obj_clear_flag(s_chart_rate, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_color(s_chart_rate, lv_color_make(0x0C, 0x12, 0x18), 0);
    lv_obj_set_style_border_width(s_chart_rate, 1, 0);
    lv_obj_set_style_border_color(s_chart_rate, lv_color_make(0x30, 0x38, 0x40), 0);

    s_ser_rate = lv_chart_add_series(s_chart_rate, UI_C_OK,
                                     LV_CHART_AXIS_PRIMARY_Y);

    s_lab_mb = Ui_MkLabel(s_pages[1], "Modbus --", &lv_font_montserrat_14,
                          lv_color_white());
    lv_obj_set_pos(s_lab_mb, 10, 108);

    s_lab_canf = Ui_MkLabel(s_pages[1], "CAN -- f/s", &lv_font_montserrat_14,
                            lv_color_white());
    lv_obj_set_pos(s_lab_canf, 10, 126);

    s_lab_mem = Ui_MkLabel(s_pages[1], "HEAP --", &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(s_lab_mem, 10, 144);

    /* ---- page 2: device list（2026-11-30 改：恢复 66 高卡片 + 滚动）----
     * 做什么：标题显示"在线/总数"，下面按真实设备数画 232x66 的卡片
     * 为什么单独加高这一页：页面容器默认 158 高，会把列表裁在 y=184；
     *   加高到 164（26..190）后底部正好贴住导航栏上沿，列表可用 148 px
     * 为什么恢复 66 高、70 间距：行高由"一张卡要放 5 个标签"决定，不按设备数缩；
     *   设备多了只加滚动，不压扁卡片。3 张卡内容高 206，最大可滚 58
     * 怎么验证：转到第三张卡时列表滚到底，卡片落在 82..148（绝对 124..190） */
    lv_obj_set_size(s_pages[UI_PAGE_LINK], 240, 164);

    s_lab_devcnt = Ui_MkLabel(s_pages[2], "DEVICES 0/0",
                              &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(s_lab_devcnt, 8, 0);

    /* 2026-11-28 加：卡片装进滚动容器
     * 做什么：列表区从 y=16 往下 148 像素做成竖直滚动区
     * 为什么：卡片按 GW_DEV_MAX 建，超过两张就会超出可见区；
     *   装进容器后靠滚动看后面的卡，不会压到底部按钮
     * 影响什么：内容高 = (台数-1)*70 + 66，最大可滚 = 内容高 - 148；
     *   聚焦哪张由 Ui_DevFocused 滚到完整可见，导航栏位置不受影响 */
    s_dev_list = lv_obj_create(s_pages[2]);
    lv_obj_set_size(s_dev_list, 240, 148);
    lv_obj_set_pos(s_dev_list, 0, 16);
    lv_obj_set_style_bg_opa(s_dev_list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_dev_list, 0, 0);
    lv_obj_set_style_radius(s_dev_list, 0, 0);
    lv_obj_set_style_pad_all(s_dev_list, 0, 0);
    lv_obj_set_scroll_dir(s_dev_list, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(s_dev_list, LV_SCROLLBAR_MODE_AUTO);

    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        lv_obj_t *card;

        card = lv_obj_create(s_dev_list);
        lv_obj_remove_style_all(card);
        lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_clear_flag(card, LV_OBJ_FLAG_CLICKABLE);
        /* 2026-11-30 恢复：232x66 / 70 间距，5 个标签全放回卡里 */
        lv_obj_set_size(card, 232, 66);
        lv_obj_set_pos(card, 4, (lv_coord_t)(i * 70));
        lv_obj_set_style_bg_color(card, lv_color_make(0x18, 0x18, 0x18), 0);
        lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(card, 6, 0);

        /* 2026-11-27 修：编码器聚焦时必须能看出选中的是哪张卡。
         * 为什么之前没有：上面 lv_obj_remove_style_all 把所有状态的样式都删了，
         *   包括 LV_STATE_FOCUSED，所以转旋钮焦点在动、屏幕上却毫无反应。
         * 现在补上：平时 2px 透明边框（占位，防止聚焦时整体位移），
         *   聚焦时边框变主题色、底色提亮一档。 */
        lv_obj_set_style_border_width(card, 2, 0);
        lv_obj_set_style_border_color(card, lv_color_make(0x18, 0x18, 0x18), 0);
        lv_obj_set_style_border_color(card, UI_C_ACCENT, LV_STATE_FOCUSED);
        lv_obj_set_style_bg_color(card, lv_color_make(0x2C, 0x2C, 0x2C),
                                  LV_STATE_FOCUSED);

        s_dev_card[i] = card;

        s_dev_led[i] = Ui_MkLed(card, 8, 8, 12, UI_C_OFF);

        s_dev_name[i] = Ui_MkLabel(card, "--", &lv_font_montserrat_16,
                                   lv_color_white());
        lv_obj_set_pos(s_dev_name[i], 26, 2);

        s_dev_rate[i] = Ui_MkLabel(card, "", &lv_font_montserrat_14, UI_C_ACCENT);
        lv_obj_set_pos(s_dev_rate[i], 160, 4);

        s_dev_caps[i] = Ui_MkLabel(card, "", &lv_font_montserrat_14, UI_C_DIM);
        lv_obj_set_pos(s_dev_caps[i], 10, 24);

        s_dev_stat[i] = Ui_MkLabel(card, "", &lv_font_montserrat_14,
                                   lv_color_white());
        lv_obj_set_pos(s_dev_stat[i], 10, 44);

        /* 2026-11-27 加：卡片本身可点，按一下进这台设备的详情（二级）
         * 为什么给卡片加 CLICKABLE：屏幕是编码器操作的，能聚焦就能按，
         *   按了就该"进去"，而不是只能看 */
        lv_obj_add_flag(card, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(card, Ui_DevClicked, LV_EVENT_CLICKED,
                            (void *)(uintptr_t)i);
        lv_obj_add_event_cb(card, Ui_DevFocused, LV_EVENT_FOCUSED, NULL);
        lv_group_add_obj(grp, card);
    }

    /* ---- bottom navigation ---- */
    {
        /* ★ 只用字体里确实有字形的符号（2026-11-24 查过）
         * · 所有 montserrat 只带 24 个符号，带名字的只有 HOME/DOWNLOAD/TINT/SHUFFLE
         * · 原来想用 WIFI 和 LIST，那两个码点字体里没有，会显示成方框 */
        static const char *ico[3] =
        {
            LV_SYMBOL_TINT, LV_SYMBOL_SHUFFLE, LV_SYMBOL_DOWNLOAD
        };
        static const char *cap[3] =
        {
            "ENV", "NET", "LINK"
        };

        for (i = 0u; i < 3u; i++)
        {
            btn = lv_btn_create(scr);
            lv_obj_set_size(btn, 74, 46);
            lv_obj_set_pos(btn, (lv_coord_t)(3 + i * 80), 190);
            lv_obj_set_style_bg_color(btn, lv_color_make(0x1C, 0x1C, 0x1C), 0);
            lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
            lv_obj_set_style_radius(btn, 6, 0);
            lv_obj_set_style_border_width(btn, 0, 0);
            lv_obj_set_style_shadow_width(btn, 0, 0);

            lab = Ui_MkLabel(btn, ico[i], &lv_font_montserrat_20, lv_color_white());
            lv_obj_align(lab, LV_ALIGN_TOP_MID, 0, 4);

            lab = Ui_MkLabel(btn, cap[i], &lv_font_montserrat_14, UI_C_DIM);
            lv_obj_align(lab, LV_ALIGN_BOTTOM_MID, 0, -4);

            lv_obj_add_event_cb(btn, Ui_BtnClicked, LV_EVENT_CLICKED,
                                (void *)(uintptr_t)i);
            lv_group_add_obj(grp, btn);

            s_btns[i] = btn;
        }
    }

    /* 2026-11-27 加：BACK 按钮，和上面三个按钮占同一块区域
     * 一级页隐藏、二级/三级页显示（在 Ui_SetPage 里切换） */
    s_btn_back = lv_btn_create(scr);
    lv_obj_set_size(s_btn_back, 234, 46);
    lv_obj_set_pos(s_btn_back, 3, 190);
    lv_obj_set_style_bg_color(s_btn_back, lv_color_make(0x1C, 0x1C, 0x1C), 0);
    lv_obj_set_style_bg_opa(s_btn_back, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_btn_back, 6, 0);
    lv_obj_set_style_border_width(s_btn_back, 0, 0);
    lv_obj_set_style_shadow_width(s_btn_back, 0, 0);

    lab = Ui_MkLabel(s_btn_back, LV_SYMBOL_LEFT "  BACK",
                     &lv_font_montserrat_16, lv_color_white());
    lv_obj_center(lab);

    lv_obj_add_event_cb(s_btn_back, Ui_BackClicked, LV_EVENT_CLICKED, NULL);
    lv_group_add_obj(grp, s_btn_back);

    indev = lv_indev_get_next(NULL);
    if (indev != NULL)
    {
        lv_indev_set_group(indev, grp);
    }

    /* ---- page 3: 设备详情（二级）----
     * 做什么：显示"这台设备现在在给我什么"
     * 为什么单独一页：一级页要能一眼看出接入了谁，点进去才看细节，
     *   否则一页塞不下，也没法体现"进入"这个层级 */
    s_dev_t_name = Ui_MkLabel(s_pages[UI_PAGE_DEV], "--",
                              &lv_font_montserrat_20, lv_color_white());
    lv_obj_set_pos(s_dev_t_name, 10, 2);

    s_dev_t_state = Ui_MkLabel(s_pages[UI_PAGE_DEV], "----",
                               &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(s_dev_t_state, 10, 24);

    s_dev_t_frames = Ui_MkLabel(s_pages[UI_PAGE_DEV], "FRAMES ---",
                                &lv_font_montserrat_14, lv_color_white());
    lv_obj_set_pos(s_dev_t_frames, 10, 40);

    s_dev_t_units = Ui_MkLabel(s_pages[UI_PAGE_DEV], "UNITS ---",
                               &lv_font_montserrat_14, lv_color_white());
    lv_obj_set_pos(s_dev_t_units, 10, 56);

    s_dev_t_rate = Ui_MkLabel(s_pages[UI_PAGE_DEV], "RATE ---",
                              &lv_font_montserrat_14, UI_C_ACCENT);
    lv_obj_set_pos(s_dev_t_rate, 10, 72);

    /* 2026-11-30 改：LAST 缩成 "LAST 987 ms" 挪到 RATE 同一行，
     * 把下面一行让给新增的温湿度气压摘要 */
    s_dev_t_last = Ui_MkLabel(s_pages[UI_PAGE_DEV], "LAST ---",
                              &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(s_dev_t_last, 124, 72);

    /* 2026-11-30 改：ID 段从 y=162 挪进可见区，单独占一行
     * 为什么：页面容器只有 158 px 高，y=162 在容器外，早先就被裁掉了
     * 影响什么：整页行距由 20 px 压到 16 px，ID 最长 91 px，不会和别的行越界
     * 怎么验证：进设备详情页能看到 ID 段，g_ui_sub[6] 与它一致 */
    s_dev_t_ids = Ui_MkLabel(s_pages[UI_PAGE_DEV], "ID ---~---",
                             &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(s_dev_t_ids, 10, 88);

    /* 2026-11-30 加：温湿度气压从首页搬到设备详情页
     * 做什么：记录仪的 3 个环境量压成一行，坏值/掉线一律显示 --
     * 为什么放这里：这是记录仪"看到的数据"，不属于网关首页的自画像
     * 影响什么：一行 14 px 文字，占 y=112；值不变不写 label
     * 怎么验证：屏幕这一行与 UI 回包、CSV 原始值三处一致 */
    s_env_line = Ui_MkLabel(s_pages[UI_PAGE_DEV], "T --  H --  P --",
                            &lv_font_montserrat_14, lv_color_white());
    lv_obj_set_pos(s_env_line, 10, 104);

    s_btn_record = lv_btn_create(s_pages[UI_PAGE_DEV]);
    lv_obj_set_size(s_btn_record, 150, 26);
    lv_obj_set_pos(s_btn_record, 80, 124);
    lv_obj_set_style_bg_color(s_btn_record, lv_color_make(0x00, 0x50, 0x2C), 0);
    lv_obj_set_style_bg_opa(s_btn_record, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_btn_record, 4, 0);
    lv_obj_set_style_border_width(s_btn_record, 0, 0);
    lv_obj_set_style_shadow_width(s_btn_record, 0, 0);

    s_lab_record = Ui_MkLabel(s_btn_record, "RECORD " LV_SYMBOL_RIGHT,
                              &lv_font_montserrat_14, lv_color_white());
    lv_obj_center(s_lab_record);

    lv_obj_add_event_cb(s_btn_record, Ui_RecordClicked, LV_EVENT_CLICKED, NULL);
    lv_group_add_obj(grp, s_btn_record);

    /* ---- page 4: 记录详情（三级）----
     * 做什么：这台设备"记录了多少"，落盘相关的计数都在这
     * 为什么分三级：记录状况是运维最关心的，但不能和实时值挤在一页 */
    s_rec_t_title = Ui_MkLabel(s_pages[UI_PAGE_REC], "-- RECORD",
                               &lv_font_montserrat_16, lv_color_white());
    lv_obj_set_pos(s_rec_t_title, 10, 2);

    s_rec_t_file = Ui_MkLabel(s_pages[UI_PAGE_REC], "FILE ---",
                              &lv_font_montserrat_14, UI_C_ACCENT);
    lv_obj_set_pos(s_rec_t_file, 10, 28);

    s_rec_t_lines = Ui_MkLabel(s_pages[UI_PAGE_REC], "LINES ---",
                               &lv_font_montserrat_14, lv_color_white());
    lv_obj_set_pos(s_rec_t_lines, 10, 48);

    s_rec_t_bytes = Ui_MkLabel(s_pages[UI_PAGE_REC], "BYTES ---",
                               &lv_font_montserrat_14, lv_color_white());
    lv_obj_set_pos(s_rec_t_bytes, 10, 68);

    s_rec_t_flush = Ui_MkLabel(s_pages[UI_PAGE_REC], "FLUSH ---",
                               &lv_font_montserrat_14, lv_color_white());
    lv_obj_set_pos(s_rec_t_flush, 10, 88);

    s_rec_t_wr = Ui_MkLabel(s_pages[UI_PAGE_REC], "WRITE ---",
                            &lv_font_montserrat_14, lv_color_white());
    lv_obj_set_pos(s_rec_t_wr, 10, 108);

    s_rec_t_sc = Ui_MkLabel(s_pages[UI_PAGE_REC], "SELFCHECK ---",
                            &lv_font_montserrat_14, UI_C_DIM);
    lv_obj_set_pos(s_rec_t_sc, 10, 128);

    s_sub_tick = HAL_GetTick() - 1000u;   /* 让第一次进子页立刻刷新 */

    /* buttons must exist before this call: Ui_SetPage touches s_btns */
    Ui_SetPage(0u);
}


/* ★ 2026-11-30 加：设备卡第三行的文字（主值 + 计数 / UNREG）
 * 做什么：按"在线 + 能力位 + 计数"拼第三行，卡片和 UI 回包共用同一个函数
 * 为什么抽出来：UI 回包要能证明屏幕文字；两处各写一份格式迟早会漂移
 * 影响什么：只做格式化，不碰硬件、不改设备表
 * 怎么验证：UI 的 UID 行与屏幕上第三行逐字一致（同一次格式化）
 */
static void Ui_DevThirdLine(const GwDev_t *d, char *out, uint16_t cap)
{
    const char *v;

    if ((d == NULL) || (out == NULL) || (cap == 0u))
    {
        return;
    }

    v = (d->state == GW_DEV_ONLINE) ? GwDev_ValueText(d) : "";

    if (v[0] != '\0')
    {
        (void)lv_snprintf(out, cap, "%s  %lu %s", v,
                          (unsigned long)d->unit_cnt, GwDev_Unit(d->type));
    }
    else if ((d->has_info == 0u) && (d->caps_bits == 0u))
    {
        (void)lv_snprintf(out, cap, "UNREG");
    }
    else
    {
        (void)lv_snprintf(out, cap, "%lu %s",
                          (unsigned long)d->unit_cnt, GwDev_Unit(d->type));
    }
}


/* ★ 刷新各页数值（2026-11-30 改：首页换成网关自画像）
 * 做什么：首页每秒更新总线帧率/转发计数/链路状态；网络页画帧率曲线；
 *   设备详情页每 250 毫秒更新，含记录仪的温湿度气压摘要
 * 为什么分开：各页数据变化速度不同，页面不可见时不做无谓重绘
 * 影响什么：只改标签文字；每处都先比缓存，值没变就完全跳过 set_text
 * 怎么验证：切页立刻是新值；停在任何一页时 Q/RTOS 计数仍连续
 */
static void Ui_Update(uint8_t link_up)
{
    static uint32_t head_tick   = 0u;
    static uint32_t rate_tick   = 0u;
    static uint32_t rate_last   = 0u;

    /* ★ 2026-11-30 加：首页总线帧率与显示值缓存
     * 做什么：每秒算一次 CAN1/CAN2 增量；每个字段记住上次写进 label 的值
     * 为什么缓存：Ui_Update 每 5 ms 跑一次，值没变就必须完全跳过 set_text
     * 影响什么：十几个 uint32 静态变量，不占 LVGL 堆
     * 怎么验证：拔网线或改 g_tcp_connected，对应 label 只变一次、不反复重绘
     */
    static uint32_t bus_last1   = 0u;
    static uint32_t bus_last2   = 0u;
    static uint32_t home_can1   = 0u;
    static uint32_t home_can2   = 0u;
    static uint8_t  home_has    = 0u;
    static uint32_t shown_fps   = 0xFFFFFFFFu;
    static uint32_t shown_can1  = 0xFFFFFFFFu;
    static uint32_t shown_can2  = 0xFFFFFFFFu;
    static uint32_t shown_fwd   = 0xFFFFFFFFu;
    static uint32_t shown_drop  = 0xFFFFFFFFu;
    static uint32_t shown_err   = 0xFFFFFFFFu;
    static uint32_t shown_tcp   = 0xFFFFFFFFu;
    static uint32_t shown_devon = 0xFFFFFFFFu;
    static uint32_t shown_devn  = 0xFFFFFFFFu;
    static uint32_t shown_up    = 0xFFFFFFFFu;

    /* 设备详情页那行温湿度气压的缓存，理由同上 */
    static int32_t  env_last_tv  = 0x7FFFFFFF;
    static uint16_t env_last_hv  = 0xFFFFu;
    static uint32_t env_last_pv  = 0xFFFFFFFFu;
    static uint8_t  env_last_bad = 0xFFu;
    static uint8_t  env_mode     = 0xFFu;

    char buf[48];
    const CanGwData_t *cd;
    lv_mem_monitor_t mon;
    uint8_t i;

    cd = CanGw_GetData();

    /* ★ 2026-11-30 改：帧率采样从网络页分支挪到这里，每圈无条件跑
     * 做什么：每秒算一次 CAN 帧率，结果存进 s_rate_now，并把 s_rate_new 置 1
     * 为什么：原来只在网络页可见时采样，离开期间 rate_last 不更新，
     *   切回网络页的第一秒会把整段离开时间累积的帧数一次算进来，被 60 削顶
     * 影响什么：任何页面可见时都在采样；网络页只画 s_rate_new 为 1 的那一个点
     * 怎么验证：停在数据页（page 0）时每秒读 s_rate_now 稳定在 10 左右，不出现 60
     */
    if ((HAL_GetTick() - rate_tick) >= 1000u)
    {
        uint32_t r;

        rate_tick = HAL_GetTick();
        r = cd->frames - rate_last;
        rate_last = cd->frames;

        if (r > 60u) { r = 60u; }
        s_rate_now = r;
        s_rate_new = 1u;

        /* 2026-11-30 加：两路总线的每秒增量，给首页大数字和 CAN1/CAN2 用
         * 为什么取增量：g_can*_rx_frames 是累计值，直接显示会一直往上涨
         * 影响什么：两个 32 位减法 + 两个赋值，1 Hz 一次
         * 怎么验证：首页大数字应恒等于 CAN1 与 CAN2 两数之和 */
        {
            uint32_t c1 = g_can_rx_frames;
            uint32_t c2 = g_can2_rx_frames;

            home_can1 = c1 - bus_last1;
            home_can2 = c2 - bus_last2;
            bus_last1 = c1;
            bus_last2 = c2;
            home_has  = 1u;
        }
    }

    /* ---- top bar: every 200 ms, the clock is second-resolution ---- */
    if ((HAL_GetTick() - head_tick) >= 200u)
    {
        uint32_t t;

        head_tick = HAL_GetTick();

        /* dim instead of off when the link is down, so you can tell
         * "not connected" apart from "led broken" */
        lv_led_set_color(s_led_can, (cd->valid != 0u) ? UI_C_OK : UI_C_ERR);
        lv_led_set_brightness(s_led_can, (cd->valid != 0u) ? 220u : 70u);

        lv_led_set_color(s_led_net, (link_up != 0u) ? UI_C_OK : UI_C_ERR);
        lv_led_set_brightness(s_led_net, (link_up != 0u) ? 220u : 70u);

        t = cd->rtc % 86400u;
        (void)lv_snprintf(buf, sizeof(buf), "%02u:%02u:%02u",
                          (unsigned)(t / 3600u),
                          (unsigned)((t / 60u) % 60u),
                          (unsigned)(t % 60u));
        lv_label_set_text(s_lab_clock, buf);
    }

    /* ---- page 0: gateway self-portrait (2026-11-30 改) ----
     * 做什么：把每秒采到的总线帧率、转发计数、链路与设备状态画到首页
     * 为什么先比再写：Ui_Update 每 5 ms 跑一次，每圈 set_text 会每秒
     *   重设上千次文字，白白耗 CPU 并加剧 LVGL 堆碎片
     * 影响什么：值不变就不碰 label；写 label 的同时抄进 g_ui_home 镜像
     * 怎么验证：TCP 发 UI，回包九个字段与屏幕逐字一致
     */
    if (s_page_cur == UI_PAGE_ENV)
    {
        uint32_t v;

        /* 大数字：CAN1 + CAN2 总帧率。没跑满第一个 1 秒时保持 --，
         * 因为 -- 是"还没测到"，0 是"测到了、总线安静"，两者不能混 */
        if (home_has != 0u)
        {
            v = home_can1 + home_can2;
            if (v != shown_fps)
            {
                shown_fps = v;
                (void)lv_snprintf(g_ui_home[UI_HOME_FPS],
                                  sizeof(g_ui_home[UI_HOME_FPS]), "%lu",
                                  (unsigned long)v);
                lv_label_set_text(s_lab_fps, g_ui_home[UI_HOME_FPS]);
            }

            if (home_can1 != shown_can1)
            {
                shown_can1 = home_can1;
                (void)lv_snprintf(g_ui_home[UI_HOME_CAN1],
                                  sizeof(g_ui_home[UI_HOME_CAN1]), "%lu",
                                  (unsigned long)home_can1);
                (void)lv_snprintf(buf, sizeof(buf), "CAN1 %s",
                                  g_ui_home[UI_HOME_CAN1]);
                lv_label_set_text(s_lab_can1, buf);
            }

            if (home_can2 != shown_can2)
            {
                shown_can2 = home_can2;
                (void)lv_snprintf(g_ui_home[UI_HOME_CAN2],
                                  sizeof(g_ui_home[UI_HOME_CAN2]), "%lu",
                                  (unsigned long)home_can2);
                (void)lv_snprintf(buf, sizeof(buf), "CAN2 %s",
                                  g_ui_home[UI_HOME_CAN2]);
                lv_label_set_text(s_lab_can2, buf);
            }
        }

        if (g_fwd_can_ok != shown_fwd)
        {
            shown_fwd = g_fwd_can_ok;
            (void)lv_snprintf(g_ui_home[UI_HOME_FWD],
                              sizeof(g_ui_home[UI_HOME_FWD]), "%lu",
                              (unsigned long)g_fwd_can_ok);
            (void)lv_snprintf(buf, sizeof(buf), "FWD %s",
                              g_ui_home[UI_HOME_FWD]);
            lv_label_set_text(s_lab_fwd, buf);
        }

        if (g_fwd_can_drop != shown_drop)
        {
            shown_drop = g_fwd_can_drop;
            (void)lv_snprintf(g_ui_home[UI_HOME_DROP],
                              sizeof(g_ui_home[UI_HOME_DROP]), "%lu",
                              (unsigned long)g_fwd_can_drop);
            (void)lv_snprintf(buf, sizeof(buf), "DROP %s",
                              g_ui_home[UI_HOME_DROP]);
            lv_label_set_text(s_lab_drop, buf);
            lv_obj_set_style_text_color(s_lab_drop,
                                        (g_fwd_can_drop == 0u)
                                        ? lv_color_white() : UI_C_WARN, 0);
        }

        /* ERR 用 CAN 应答错误（Q 的 ack），不用 bad：
         * bad 统计的是非法命令，我们自己发错一条命令它也会涨，
         * 拿它当总线错误显示会误导；ack 才是总线级应答失败 */
        if (g_can_ack_err != shown_err)
        {
            shown_err = g_can_ack_err;
            (void)lv_snprintf(g_ui_home[UI_HOME_ERR],
                              sizeof(g_ui_home[UI_HOME_ERR]), "%lu",
                              (unsigned long)g_can_ack_err);
            (void)lv_snprintf(buf, sizeof(buf), "ERR %s",
                              g_ui_home[UI_HOME_ERR]);
            lv_label_set_text(s_lab_err, buf);
            lv_obj_set_style_text_color(s_lab_err,
                                        (g_can_ack_err == 0u) ? UI_C_OK : UI_C_ERR,
                                        0);
        }

        /* TCP：断开时显示 --。0 会被读成"连了 0 个"，
         * 而实际是"根本没有连接通道"，两者含义不同 */
        v = (g_tcp_connected != 0u) ? 1u : 0xFFFFFFFFu;
        if (v != shown_tcp)
        {
            shown_tcp = v;
            if (g_tcp_connected != 0u)
            {
                (void)lv_snprintf(g_ui_home[UI_HOME_TCP],
                                  sizeof(g_ui_home[UI_HOME_TCP]), "1");
                lv_label_set_text(s_lab_tcpst, "TCP 1");
                lv_obj_set_style_text_color(s_lab_tcpst, UI_C_OK, 0);
            }
            else
            {
                (void)lv_snprintf(g_ui_home[UI_HOME_TCP],
                                  sizeof(g_ui_home[UI_HOME_TCP]), "--");
                lv_label_set_text(s_lab_tcpst, "TCP --");
                lv_obj_set_style_text_color(s_lab_tcpst, UI_C_DIM, 0);
            }
        }

        v = GwDev_OnlineCount();
        if ((v != shown_devon) || (GwDev_Count() != shown_devn))
        {
            shown_devon = v;
            shown_devn  = GwDev_Count();
            (void)lv_snprintf(g_ui_home[UI_HOME_DEV],
                              sizeof(g_ui_home[UI_HOME_DEV]), "%lu/%lu",
                              (unsigned long)shown_devon,
                              (unsigned long)shown_devn);
            (void)lv_snprintf(buf, sizeof(buf), "DEV %s",
                              g_ui_home[UI_HOME_DEV]);
            lv_label_set_text(s_lab_devs, buf);
        }

        v = HAL_GetTick() / 1000u;
        if (v != shown_up)
        {
            shown_up = v;
            (void)lv_snprintf(g_ui_home[UI_HOME_UP],
                              sizeof(g_ui_home[UI_HOME_UP]), "%02lu:%02lu:%02lu",
                              (unsigned long)(v / 3600u),
                              (unsigned long)((v / 60u) % 60u),
                              (unsigned long)(v % 60u));
            (void)lv_snprintf(buf, sizeof(buf), "UP %s",
                              g_ui_home[UI_HOME_UP]);
            lv_label_set_text(s_lab_up, buf);
        }

        return;
    }

    /* ---- page 1: network ---- */
    if (s_page_cur == 1u)
    {
        /* 采样已经在公共段里每秒做完，这里只把新值画上去一次 */
        if (s_rate_new != 0u)
        {
            s_rate_new = 0u;
            lv_chart_set_next_value(s_chart_rate, s_ser_rate,
                                    (lv_coord_t)s_rate_now);

            (void)lv_snprintf(buf, sizeof(buf), "CAN %lu f/s",
                              (unsigned long)s_rate_now);
            lv_label_set_text(s_lab_canf, buf);
        }

        lv_led_set_color(s_led_tcp, (g_tcp_connected != 0u) ? UI_C_OK : UI_C_ERR);
        lv_led_set_brightness(s_led_tcp, (g_tcp_connected != 0u) ? 220u : 70u);
        lv_label_set_text(s_lab_tcp, (g_tcp_connected != 0u) ? "TCP CONNECTED"
                                                             : "TCP DOWN");

        (void)lv_snprintf(buf, sizeof(buf), "Modbus %lu req / %lu exc",
                          (unsigned long)g_mb_req_cnt,
                          (unsigned long)g_mb_exc_cnt);
        lv_label_set_text(s_lab_mb, buf);

        lv_mem_monitor(&mon);
        (void)lv_snprintf(buf, sizeof(buf), "HEAP free %lu B",
                          (unsigned long)mon.free_size);
        lv_label_set_text(s_lab_mem, buf);

        return;
    }

    /* ---- page 2: device list（2026-11-30 改：按真实设备数排卡）----
     * 做什么：把 gw_dev 的设备表画出来；空槽整张卡隐藏，可见卡从 y=0 起连续排
     * 为什么按可见序号排：槽位可能不连续（0、2 有设备而 1 空），
     *   按槽位下标定位会在中间留一个洞；按可见序号排才不会
     * 影响什么：只有设备集合变化时才重排位置/显隐，平时每 5 ms 只更新文字；
     *   隐藏卡被 LVGL 的 group 跳过（lv_group.c 明确跳过 HIDDEN），旋钮不会停在空卡上
     * 怎么验证：3 台设备时三张卡 y=0/70/140，滚到底第三张落在 82..148；
     *   拔掉中间一台，剩下两张收拢到 y=0/70，不留空洞 */
    {
        uint8_t n = GwDev_Count();
        uint8_t online = GwDev_OnlineCount();
        uint8_t mask = 0u;
        uint8_t vis = 0u;
        static uint8_t s_dev_mask = 0xFFu;

        (void)lv_snprintf(buf, sizeof(buf), "DEVICES %u/%u",
                          (unsigned)online, (unsigned)n);
        lv_label_set_text(s_lab_devcnt, buf);

        for (i = 0u; i < GW_DEV_MAX; i++)
        {
            const GwDev_t *d = GwDev_Get(i);

            if ((d != NULL) && (d->used != 0u))
            {
                mask |= (uint8_t)(1u << i);
            }
        }

        /* 设备集合变了才重排：位置、HIDDEN、滚动位置一次做完 */
        if (mask != s_dev_mask)
        {
            s_dev_mask = mask;

            for (i = 0u; i < GW_DEV_MAX; i++)
            {
                if ((mask & (uint8_t)(1u << i)) != 0u)
                {
                    lv_obj_set_pos(s_dev_card[i], 4, (lv_coord_t)(vis * 70));
                    lv_obj_clear_flag(s_dev_card[i], LV_OBJ_FLAG_HIDDEN);
                    vis++;
                }
                else
                {
                    lv_obj_add_flag(s_dev_card[i], LV_OBJ_FLAG_HIDDEN);
                }
            }

            /* 焦点如果正好落在刚被隐藏的卡上，转到第一张可见卡，
             * 否则屏幕上没有高亮，看起来像焦点丢了 */
            {
                lv_group_t *g = (lv_group_t *)lv_obj_get_group(s_dev_card[0]);
                lv_obj_t   *f = (g != NULL) ? lv_group_get_focused(g) : NULL;

                if ((f != NULL) && lv_obj_has_flag(f, LV_OBJ_FLAG_HIDDEN))
                {
                    for (i = 0u; i < GW_DEV_MAX; i++)
                    {
                        if ((mask & (uint8_t)(1u << i)) != 0u)
                        {
                            lv_group_focus_obj(s_dev_card[i]);
                            break;
                        }
                    }
                }
            }

            /* 集合变了就回到顶部：4 台变 3 台时旧滚动偏移会超出新内容 */
            lv_obj_scroll_to_y(s_dev_list, 0, LV_ANIM_OFF);
        }

        /* 一台都没接入时给一句提示，别让屏幕空着像死机 */
        if (n == 0u)
        {
            lv_label_set_text(s_lab_devcnt, "DEVICES -- waiting");
            return;
        }

        for (i = 0u; i < GW_DEV_MAX; i++)
        {
            const GwDev_t *d = GwDev_Get(i);
            uint8_t on;

            if ((d == NULL) || (d->used == 0u))
            {
                continue;               /* 空槽已隐藏，这里不再碰 */
            }

            on = (uint8_t)((d->state == GW_DEV_ONLINE) ? 1u : 0u);

            lv_led_set_color(s_dev_led[i], (on != 0u) ? UI_C_OK : UI_C_ERR);
            lv_led_set_brightness(s_dev_led[i], (on != 0u) ? 230u : 60u);

            /* 2026-11-27 改：名字用结构体里的 d->name，不是按类型查表。
             * 为什么：陌生设备的名字是 "UNK@7A1" 这种运行时才知道的串，
             *   按类型查表查不出来；收到 DEVINFO 的设备名字也以它自报的为准。 */
            lv_label_set_text(s_dev_name[i], d->name);
            (void)lv_snprintf(g_ui_line[i][0], sizeof(g_ui_line[i][0]), "%s",
                              d->name);
            lv_obj_set_style_text_color(s_dev_name[i],
                                        (on != 0u) ? lv_color_white() : UI_C_DIM,
                                        0);

            if (on != 0u)
            {
                (void)lv_snprintf(buf, sizeof(buf), "%u.%u/s",
                                  (unsigned)(d->rate_x10 / 10u),
                                  (unsigned)(d->rate_x10 % 10u));
            }
            else
            {
                (void)lv_snprintf(buf, sizeof(buf), "LOST");
            }
            lv_label_set_text(s_dev_rate[i], buf);
            lv_obj_set_style_text_color(s_dev_rate[i],
                                        (on != 0u) ? UI_C_ACCENT : UI_C_ERR, 0);

            /* 它能记录什么：用设备自报的能力位图，转成短缩写。
             * 为什么不再查描述表：描述表是"网关以为它能干什么"，
             *   位图才是"它自己说能干什么"，两者冲突时以后者为准。 */
            lv_label_set_text(s_dev_caps[i], GwDev_CapsText(d->caps_bits));
            (void)lv_snprintf(g_ui_line[i][1], sizeof(g_ui_line[i][1]), "%s",
                              GwDev_CapsText(d->caps_bits));
            lv_obj_set_style_text_color(s_dev_caps[i],
                                        (on != 0u) ? UI_C_DIM : UI_C_OFF, 0);

            /* 2026-11-30 改：第三行 = 设备主值（能力位决定格式）+ 计数
             * 格式统一在 Ui_DevThirdLine() 里，UI 回包用的是同一个函数，
             * 保证"回包 = 屏幕"不是两段各写一遍的巧合 */
            Ui_DevThirdLine(d, buf, (uint16_t)sizeof(buf));
            lv_label_set_text(s_dev_stat[i], buf);
            (void)lv_snprintf(g_ui_line[i][2], sizeof(g_ui_line[i][2]), "%s", buf);
            lv_obj_set_style_text_color(s_dev_stat[i],
                                        (on != 0u) ? lv_color_white() : UI_C_DIM,
                                        0);
        }
    }

    /* ================= 二级：设备详情 =================
     * 做什么：把 s_dev_sel 那台设备"现在在给什么"摊开
     * 为什么页面里不判断设备类型：名字和能力都来自描述表，
     *   这里只显示数字，接新设备这页不用改 */
    if ((s_page_cur == UI_PAGE_DEV) &&
        ((HAL_GetTick() - s_sub_tick) >= 250u))
    {
        const GwDev_t *d = GwDev_Get(s_dev_sel);
        uint32_t age;

        s_sub_tick = HAL_GetTick();

        if ((d == NULL) || (d->used == 0u))
        {
            /* 正看着详情，设备却被拔掉并且已经过了保留期：自动退回列表 */
            Ui_Pop();
            return;
        }

        age = HAL_GetTick() - d->last_tick;

        lv_label_set_text(s_dev_t_name, GwDev_Name(d->type));
        (void)lv_snprintf(g_ui_sub[0], sizeof(g_ui_sub[0]), "%s",
                          GwDev_Name(d->type));

        lv_label_set_text(s_dev_t_state,
                          (d->state == GW_DEV_ONLINE) ? "ONLINE" : "LOST (unplugged)");
        (void)lv_snprintf(g_ui_sub[1], sizeof(g_ui_sub[1]), "%s",
                          (d->state == GW_DEV_ONLINE) ? "ONLINE" : "LOST (unplugged)");
        lv_obj_set_style_text_color(s_dev_t_state,
                                    (d->state == GW_DEV_ONLINE) ? UI_C_OK : UI_C_ERR,
                                    0);

        (void)lv_snprintf(buf, sizeof(buf), "FRAMES %lu",
                          (unsigned long)d->frame_cnt);
        lv_label_set_text(s_dev_t_frames, buf);
            (void)lv_snprintf(g_ui_sub[2], sizeof(g_ui_sub[2]), "%s", buf);

        (void)lv_snprintf(buf, sizeof(buf), "UNITS  %lu %s",
                          (unsigned long)d->unit_cnt, GwDev_Unit(d->type));
        lv_label_set_text(s_dev_t_units, buf);
            (void)lv_snprintf(g_ui_sub[3], sizeof(g_ui_sub[3]), "%s", buf);

        (void)lv_snprintf(buf, sizeof(buf), "RATE   %u.%u/s",
                          (unsigned)(d->rate_x10 / 10u),
                          (unsigned)(d->rate_x10 % 10u));
        lv_label_set_text(s_dev_t_rate, buf);
            (void)lv_snprintf(g_ui_sub[4], sizeof(g_ui_sub[4]), "%s", buf);

        if (age < 1000u)
        {
            (void)lv_snprintf(buf, sizeof(buf), "LAST %lu ms",
                              (unsigned long)age);
        }
        else
        {
            (void)lv_snprintf(buf, sizeof(buf), "LAST %lu s",
                              (unsigned long)(age / 1000u));
        }
        lv_label_set_text(s_dev_t_last, buf);
            (void)lv_snprintf(g_ui_sub[5], sizeof(g_ui_sub[5]), "%s", buf);

        /* ID 段：两台同类设备名字一样，只能靠这一行分清 */
        (void)lv_snprintf(buf, sizeof(buf), "ID %03X~%03X",
                          (unsigned)d->id_lo, (unsigned)d->id_hi);
        lv_label_set_text(s_dev_t_ids, buf);
            (void)lv_snprintf(g_ui_sub[6], sizeof(g_ui_sub[6]), "%s", buf);

        /* ★ 2026-11-30 加：温湿度气压一行摘要（只在记录仪详情页显示）
         * 做什么：把 g_reg 里的 3 个环境量格式化到一行，坏值/掉线显示 --
         * 为什么按设备类型分流：这三项是记录仪 0x101 帧里的字段，
         *   挂到别的设备详情页上就是拿别人的数据显示成它的
         * 影响什么：值不变不写 label；别的设备页把这一行清空一次
         * 怎么验证：拔掉记录仪的 CAN 线，三项应立刻变 --，不是停在旧值
         */
        if (d->type == GW_DEV_TYPE_RECORDER)
        {
            int32_t  tv;
            uint16_t hv;
            uint32_t pv;
            uint8_t  t_bad;
            uint8_t  h_bad;
            uint8_t  p_bad;
            char     tpart[16];
            char     hpart[16];
            char     ppart[16];

            tv = (int32_t)g_reg.temp_x100;
            hv = g_reg.humi_x10;
            pv = g_reg.press_pa;

            /* 判据沿用首页旧代码：物理量程 + 0x101 链路有效 */
            t_bad = (uint8_t)(((cd->valid == 0u) || (tv < -5500) ||
                               (tv > 12500)) ? 1u : 0u);
            h_bad = (uint8_t)(((cd->valid == 0u) || (hv > 1000u)) ? 1u : 0u);
            p_bad = (uint8_t)(((cd->valid == 0u) || (pv < 30000u) ||
                               (pv > 110000u)) ? 1u : 0u);

            if ((tv != env_last_tv) || (hv != env_last_hv) ||
                (pv != env_last_pv) ||
                ((uint8_t)(t_bad | h_bad | p_bad) != env_last_bad))
            {
                env_last_tv  = tv;
                env_last_hv  = hv;
                env_last_pv  = pv;
                env_last_bad = (uint8_t)(t_bad | h_bad | p_bad);

                if (t_bad != 0u)
                {
                    (void)lv_snprintf(tpart, sizeof(tpart), "T --");
                }
                else
                {
                    /* 只留一位小数：整行要压在 240 px 内 */
                    (void)lv_snprintf(tpart, sizeof(tpart), "T %ld.%ldC",
                                      (long)(tv / 100),
                                      (long)(((tv < 0 ? -tv : tv) % 100) / 10));
                }

                if (h_bad != 0u)
                {
                    (void)lv_snprintf(hpart, sizeof(hpart), "H --");
                }
                else
                {
                    (void)lv_snprintf(hpart, sizeof(hpart), "H %u.%u%%",
                                      (unsigned)(hv / 10u),
                                      (unsigned)(hv % 10u));
                }

                if (p_bad != 0u)
                {
                    (void)lv_snprintf(ppart, sizeof(ppart), "P --");
                }
                else
                {
                    (void)lv_snprintf(ppart, sizeof(ppart), "P %uhPa",
                                      (unsigned)(pv / 100u));
                }

                (void)lv_snprintf(buf, sizeof(buf), "%s  %s  %s",
                                  tpart, hpart, ppart);
                lv_label_set_text(s_env_line, buf);
            }
            env_mode = 1u;
        }
        else if (env_mode != 0u)
        {
            /* 别的设备没有记录仪的环境量：清空，绝不留旧数字。
             * 同时把缓存打成哨兵，否则切回记录仪时值没变就不重画，
             * 屏幕会一直停在这行空字符串上 */
            lv_label_set_text(s_env_line, "");
            env_mode = 0u;
            env_last_bad = 0xFFu;
        }

        /* 只有记录仪会落盘，其它设备这页进去只显示"实时" */
        /* 改的是按钮里的 label，不是按钮本身（见变量声明处的说明） */
        lv_label_set_text(s_lab_record,
                          (d->type == GW_DEV_TYPE_RECORDER)
                          ? "RECORD " LV_SYMBOL_RIGHT
                          : "REALTIME ONLY");
    }

    /* ================= 三级：记录详情 =================
     * 做什么：落盘相关的计数全在这一页，运维最常看的就是这些
     * 为什么数据全取 g_sdlog：那是"到底写了多少、写坏没有"的唯一真值 */
    if ((s_page_cur == UI_PAGE_REC) &&
        ((HAL_GetTick() - s_sub_tick) >= 250u))
    {
        const GwDev_t *d = GwDev_Get(s_dev_sel);

        s_sub_tick = HAL_GetTick();

        if ((d == NULL) || (d->used == 0u))
        {
            Ui_Pop();
            return;
        }

        (void)lv_snprintf(buf, sizeof(buf), "%s RECORD", GwDev_Name(d->type));
        lv_label_set_text(s_rec_t_title, buf);
        (void)lv_snprintf(g_ui_sub[7], sizeof(g_ui_sub[7]), "%s", buf);

        if (d->type != GW_DEV_TYPE_RECORDER)
        {
            /* 不落盘的设备：老实说只走实时，别编造数字 */
            lv_label_set_text(s_rec_t_file, "NOT LOGGED");
            (void)lv_snprintf(g_ui_sub[8], sizeof(g_ui_sub[8]), "NOT LOGGED");
            (void)lv_snprintf(buf, sizeof(buf), "SAMPLES %lu",
                              (unsigned long)d->unit_cnt);
            lv_label_set_text(s_rec_t_lines, buf);
            (void)lv_snprintf(g_ui_sub[9], sizeof(g_ui_sub[9]), "%s", buf);
            lv_label_set_text(s_rec_t_bytes, "REALTIME ONLY");
            (void)lv_snprintf(g_ui_sub[10], sizeof(g_ui_sub[10]), "REALTIME ONLY");
            /* 2026-11-27 修：label 清了、镜像也要清，
             * 否则从记录仪切到节点时，镜像里还留着上一台设备的 FLUSH/WRITE 数字 */
            lv_label_set_text(s_rec_t_flush, "");
            lv_label_set_text(s_rec_t_wr, "");
            lv_label_set_text(s_rec_t_sc, "");
            g_ui_sub[11][0] = '\0';
            g_ui_sub[12][0] = '\0';
            g_ui_sub[13][0] = '\0';
        }
        else
        {
            (void)lv_snprintf(buf, sizeof(buf), "FILE  GW%04u.CSV",
                              (unsigned)g_sdlog.file_no);
            lv_label_set_text(s_rec_t_file, buf);
            (void)lv_snprintf(g_ui_sub[8], sizeof(g_ui_sub[8]), "%s", buf);

            (void)lv_snprintf(buf, sizeof(buf), "LINES %lu",
                              (unsigned long)g_sdlog.row_ok);
            lv_label_set_text(s_rec_t_lines, buf);
            (void)lv_snprintf(g_ui_sub[9], sizeof(g_ui_sub[9]), "%s", buf);

            /* 小文件显示 MB 会全是 0.0，改成按量级选单位 */
            if (g_sdlog.bytes_total >= 1048576u)
            {
                (void)lv_snprintf(buf, sizeof(buf), "BYTES %lu.%02lu MB",
                                  (unsigned long)(g_sdlog.bytes_total / 1048576u),
                                  (unsigned long)((g_sdlog.bytes_total %
                                                  1048576u) / 10486u));
            }
            else
            {
                (void)lv_snprintf(buf, sizeof(buf), "BYTES %lu KB",
                                  (unsigned long)(g_sdlog.bytes_total / 1024u));
            }
            lv_label_set_text(s_rec_t_bytes, buf);
            (void)lv_snprintf(g_ui_sub[10], sizeof(g_ui_sub[10]), "%s", buf);

            (void)lv_snprintf(buf, sizeof(buf), "FLUSH %lu ok / %lu err",
                              (unsigned long)g_sdlog.flush_ok,
                              (unsigned long)g_sdlog.flush_err);
            lv_label_set_text(s_rec_t_flush, buf);
            (void)lv_snprintf(g_ui_sub[11], sizeof(g_ui_sub[11]), "%s", buf);
            lv_obj_set_style_text_color(s_rec_t_flush,
                                        (g_sdlog.flush_err == 0u) ? lv_color_white()
                                                                  : UI_C_ERR, 0);

            (void)lv_snprintf(buf, sizeof(buf), "WRITE max %lu ms",
                              (unsigned long)(g_sdlog.max_write_ms / 1000u));
            lv_label_set_text(s_rec_t_wr, buf);
            (void)lv_snprintf(g_ui_sub[12], sizeof(g_ui_sub[12]), "%s", buf);

            (void)lv_snprintf(buf, sizeof(buf), "SELFCHECK %lu ok / %lu err",
                              (unsigned long)g_sdlog.selfcheck_ok,
                              (unsigned long)g_sdlog.selfcheck_err);
            lv_label_set_text(s_rec_t_sc, buf);
            (void)lv_snprintf(g_ui_sub[13], sizeof(g_ui_sub[13]), "%s", buf);
            lv_obj_set_style_text_color(s_rec_t_sc,
                                        (g_sdlog.selfcheck_err == 0u) ? UI_C_DIM
                                                                      : UI_C_ERR, 0);
        }
    }
}


/* ★ 2026-11-30 加：把首页当前显示的文字回给 TCP 的 UI 命令
 * 做什么：按 fps/can1/... 九个字段拼一行，字段值就是 label 里的字符串
 * 为什么用镜像不重新算：镜像和 label 同一次写入，回包才能代表屏幕
 * 影响什么：只读，约 100 字节回包；不碰任何 LVGL 对象
 * 怎么验证：TCP 发 UI，回包与 ST-Link 读 g_ui_home 逐字一致
 */
uint16_t Ui_ReportHome(char *out, uint16_t cap)
{
    int m;
    uint16_t pos;
    uint8_t i;

    if ((out == NULL) || (cap == 0u))
    {
        return 0u;
    }

    m = snprintf(out, (size_t)cap,
                 "UI fps=%s can1=%s can2=%s fwd=%s drop=%s err=%s "
                 "tcp=%s dev=%s up=%s\r\n",
                 g_ui_home[UI_HOME_FPS], g_ui_home[UI_HOME_CAN1],
                 g_ui_home[UI_HOME_CAN2], g_ui_home[UI_HOME_FWD],
                 g_ui_home[UI_HOME_DROP], g_ui_home[UI_HOME_ERR],
                 g_ui_home[UI_HOME_TCP], g_ui_home[UI_HOME_DEV],
                 g_ui_home[UI_HOME_UP]);
    if (m <= 0)
    {
        return 0u;
    }
    if ((uint32_t)m >= (uint32_t)cap)
    {
        return (uint16_t)(cap - 1u);
    }
    pos = (uint16_t)m;

    /* 2026-11-30 加：设备列表第三行的镜像也一起回，才能证明屏幕文字。
     * 每台已登记设备一行 "UID <槽> <名字>|<第三行>"，空槽跳过；
     * 第一行保持原格式不变，旧脚本按第一行解析不受影响。 */
    for (i = 0u; i < GW_DEV_MAX; i++)
    {
        const GwDev_t *d = GwDev_Get(i);
        char line[40];

        if ((d == NULL) || (d->used == 0u))
        {
            continue;
        }

        Ui_DevThirdLine(d, line, (uint16_t)sizeof(line));
        m = snprintf(out + pos, (size_t)(cap - pos), "UID %u %s|%s\r\n",
                     (unsigned)i, d->name, line);
        if (m <= 0)
        {
            break;
        }
        if ((uint32_t)m >= (uint32_t)(cap - pos))
        {
            pos = (uint16_t)(cap - 1u);
            break;
        }
        pos = (uint16_t)(pos + (uint16_t)m);
    }

    return pos;
}


/* ★ 把采集值推给 Modbus 协议层
 * 做什么：把 I2C 收到的温湿度气压和计数器打包成 Modbus_Data_t 交出去
 * 为什么单独成函数：以后接上 CAN，数据源从这里换掉，协议层一行都不用改
 * 影响什么：只做一次结构体拷贝，不碰硬件，调用开销可以忽略
 * 怎么验证：主站读寄存器 0 得到温度，和串口打印的 T 值一致
 */
/* ★ 把 CAN 解出来的遥测同步到 g_reg
 * 做什么：每 5 毫秒从 can_gw 取一次最新值，写进 g_reg 和帧计数
 * 为什么：屏幕、网页、Modbus 全都读 g_reg，只在这一个地方对接数据源
 * 影响什么：只做结构体赋值，不碰硬件；没收到帧时保持上一次的值
 * 怎么验证：屏幕/网页/Modbus 三处数值应与 F103 串口上报一致
 */
static void App_SyncFromCan(void)
{
    const CanGwData_t *d = CanGw_GetData();

    if (d->frames == 0u)
    {
        return;
    }

    g_reg.temp_x100 = d->temp_x100;
    g_reg.humi_x10 = d->humi_x10;
    g_reg.press_pa = d->press_pa;
    g_data_frames = d->frames;

    /* 2026-11-24：扩展帧的量单独搬，收不到时保持上一次的值 */
    g_reg.vbat_mv = d->vbat_mv;
    g_reg.light   = d->light;
    g_reg.ax      = d->ax;
    g_reg.ay      = d->ay;
    g_reg.az      = d->az;
    g_reg.gx      = d->gx;
    g_reg.gy      = d->gy;
    g_reg.gz      = d->gz;
}
static void Modbus_PushData(uint8_t link_up)
{
    Modbus_Data_t d;

    d.temp_x100 = g_reg.temp_x100;
    d.humi_x10  = g_reg.humi_x10;
    d.press_pa  = g_reg.press_pa;
    d.i2c_rx    = g_data_frames;
    d.i2c_err   = g_i2c_err_count;
    d.link_up   = link_up;
    d.vbat_mv   = g_reg.vbat_mv;
    d.light     = g_reg.light;
    d.ax        = g_reg.ax;
    d.ay        = g_reg.ay;
    d.az        = g_reg.az;
    d.gx        = g_reg.gx;
    d.gy        = g_reg.gy;
    d.gz        = g_reg.gz;

    Modbus_SetData(&d);
}


/* ★ 独立看门狗（2026-11-26 加）
 * 做了什么：让芯片在跑飞或死循环时约 4 秒内自动复位
 * 为什么：网关是无人值守设备，死机了没人去按复位键
 * 影响什么：主循环任何一处被堵超过 4 秒都会被复位，所以喂狗点放在整圈最末尾
 * 怎么验证：读 IWDG->PR 和 RLR 确认配置；连续观察一分钟看计数器有没有掉回 0
 *
 * ★ 为什么直接写寄存器而不用 HAL 的 IWDG 驱动
 * · 这个工程的 hal_conf.h 里 HAL_IWDG_MODULE_ENABLED 是注释掉的，
 *   而且 stm32f4xx_hal_iwdg.c 也没加进 Keil 工程
 * · IWDG 只有 KR/PR/RLR/SR 四个寄存器，三个魔数，直接写反而更清楚
 */
static void Iwdg_Init(void)
{
    /* ★ 先看上次复位是不是狗咬的
     * · 这个标志在被清掉之前一直有效，所以必须在使能之前读
     * · 读完统一清掉，不然下次判断会误报 */
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET)
    {
        printf("[IWDG] last reset was watchdog\r\n");
    }
    __HAL_RCC_CLEAR_RESET_FLAGS();

    IWDG->KR  = 0x5555u;   /* 魔数 1：解除 PR 和 RLR 的写保护 */
    IWDG->PR  = 4u;        /* 预分频 4 号档 = 64；LSI 约 32 kHz / 64 = 500 Hz，每 tick 2 ms */
    IWDG->RLR = 2000u;     /* 2000 x 2 ms = 4 秒超时 */
    IWDG->KR  = 0xAAAAu;   /* 魔数 2：先重装一次，清掉启动瞬间的残余计数 */
    IWDG->KR  = 0xCCCCu;   /* 魔数 3：启动看门狗。一旦启动，只有复位才关得掉 */

    printf("[IWDG] enabled, timeout about 4s\r\n");
}

/*==============================================================================
 *  RTC：F407 自己的备份域时钟（2026-11-28 加）
 *
 *  做了什么
 *    用备份域 RTC 维持一个 Unix 秒计时，断电后靠板上电池继续走。
 *    同时给 FatFs 提供时间戳，让 SD 上的文件不再显示 1980 年。
 *
 *  为什么直接写寄存器，不用 HAL 的 RTC 驱动
 *    【stm32f4xx_hal_rtc.c】没有参加编译，打开 HAL_RTC_MODULE_ENABLED 会缺符号。
 *    要么改工程文件加源文件，要么直接用寄存器。这里选后者：
 *    初始化就几十行，而且解锁写保护、等 INITF 这几步值得看清楚。
 *
 *  为什么时钟源优先 LSE
 *    LSE 是专给 RTC 用的 32.768 kHz 晶振，误差约 ±20ppm，一天约 1.7 秒。
 *    LSI 是内部 RC，误差可达每天几分钟。所以先试 LSE，起不来才退 LSI。
 *
 *  影响什么
 *    占用备份域；【RTC->PRER】设成 1 Hz。
 *    时钟里存的是 UTC，只有显示和文件时间戳才转东八区。
 *
 *  怎么验证
 *    看【g_rtc_src】：1 = LSE 起来了，2 = 退到了 LSI。
 *    串口打印的 unix 每秒涨 1；新建的 SD 文件时间戳应是当前时间。
 *============================================================================*/

volatile uint8_t  g_rtc_src;           /* 0 = 没起来，1 = LSE，2 = LSI */
volatile uint32_t g_rtc_set_cnt;       /* 被校准过几次 */
volatile uint8_t  g_rtc_trust;         /* 0 = 没被可信源校准过，1 = PC，2 = SNTP */

/* 每月之前的累计天数（非闰年），最后一格是全年 */
static const uint16_t s_mdays[13] =
{
    0u, 31u, 59u, 90u, 120u, 151u, 181u, 212u, 243u, 273u, 304u, 334u, 365u
};

static uint8_t Rtc_Bcd2Bin(uint8_t v)
{
    return (uint8_t)(((v >> 4) * 10u) + (v & 0x0Fu));
}

static uint8_t Rtc_Bin2Bcd(uint8_t v)
{
    return (uint8_t)(((v / 10u) << 4) | (v % 10u));
}

static uint8_t Rtc_IsLeap(uint16_t y)
{
    return (uint8_t)((((y % 4u) == 0u) && ((y % 100u) != 0u)) || ((y % 400u) == 0u));
}

/* Unix 秒拆成年月日时分秒（UTC） */
static void Rtc_UnixToCal(uint32_t t, uint16_t *yy, uint8_t *mm, uint8_t *dd,
                          uint8_t *hh, uint8_t *mi, uint8_t *ss)
{
    uint32_t days = t / 86400u;
    uint32_t sod  = t % 86400u;
    uint16_t y    = 1970u;
    uint8_t  m    = 0u;

    for (;;)
    {
        uint16_t ylen = (Rtc_IsLeap(y) != 0u) ? 366u : 365u;

        if (days < (uint32_t)ylen)
        {
            break;
        }
        days -= (uint32_t)ylen;
        y++;
    }

    for (m = 0u; m < 12u; m++)
    {
        uint16_t mlen = (uint16_t)(s_mdays[m + 1u] - s_mdays[m]);

        if ((m == 1u) && (Rtc_IsLeap(y) != 0u))
        {
            mlen++;
        }
        if (days < (uint32_t)mlen)
        {
            break;
        }
        days -= (uint32_t)mlen;
    }

    *yy = y;
    *mm = (uint8_t)(m + 1u);
    *dd = (uint8_t)(days + 1u);
    *hh = (uint8_t)(sod / 3600u);
    *mi = (uint8_t)((sod / 60u) % 60u);
    *ss = (uint8_t)(sod % 60u);
}

/* 年月日时分秒（UTC）合成 Unix 秒 */
static uint32_t Rtc_CalToUnix(uint16_t y, uint8_t mo, uint8_t d,
                              uint8_t h, uint8_t mi, uint8_t s)
{
    uint32_t days = 0u;
    uint16_t i;

    if ((y < 1970u) || (mo < 1u) || (mo > 12u) || (d < 1u) || (d > 31u))
    {
        return 0u;
    }

    for (i = 1970u; i < y; i++)
    {
        days += (Rtc_IsLeap(i) != 0u) ? 366u : 365u;
    }

    days += s_mdays[mo - 1u];
    if ((mo > 2u) && (Rtc_IsLeap(y) != 0u))
    {
        days++;
    }
    days += (uint32_t)(d - 1u);

    return (days * 86400u) + ((uint32_t)h * 3600u) + ((uint32_t)mi * 60u) + (uint32_t)s;
}

/* 进初始化模式，之后才允许写 TR/DR */
static void Rtc_BeginInit(void)
{
    uint32_t t0;

    RTC->WPR = 0xCAu;
    RTC->WPR = 0x53u;

    RTC->ISR |= RTC_ISR_INIT;
    t0 = HAL_GetTick();
    while (((RTC->ISR & RTC_ISR_INITF) == 0u) && ((HAL_GetTick() - t0) < 100u))
    {
    }
}

static void Rtc_EndInit(void)
{
    uint32_t t0;

    RTC->ISR &= ~RTC_ISR_INIT;

    /* 退出初始化模式后必须等日历影子寄存器重新同步一次
     *
     * 为什么
     *   读 TR/DR 读到的是 APB1 侧影子寄存器的副本，不是 RTC 时钟域
     *   里的真实值。写完不等同步就立刻读，拿回来的是写之前的旧值。
     *
     * 实测（2026-11-28）
     *   写入 1795836076，紧接着读回 1795836052，差 24 秒；
     *   3 秒后再读得到 1795836079，说明写入本身没问题，只是读早了。
     *   后果是 0x0A0 对时帧把旧时间当成新时间发给记录仪。
     *
     * 影响什么
     *   等一次同步约 61 微秒（2 个 RTCCLK 周期），超时设 10 毫秒兜底，
     *   免得 LSE 没起振时卡死在这里。
     */
    RTC->ISR &= ~RTC_ISR_RSF;
    t0 = HAL_GetTick();
    while (((RTC->ISR & RTC_ISR_RSF) == 0u) && ((HAL_GetTick() - t0) < 10u))
    {
    }

    RTC->WPR  = 0xFFu;
}

/*==============================================================================
 *  ★ 备份域健康检查：VBAT 失效不能让时间和信任位静默消失（2026-11-28 加）
 *
 *  做了什么
 *    开机第一件事把备份域的原始状态抄进 g_bkp，之后整份固件只读这份快照：
 *    RCC->BDCR（RTCEN / RTCSEL / LSEON / LSERDY）、RTC->ISR（INITS）、
 *    RTC->BKP0R（trust 魔数）、RTC->BKP1R（本段自己写的启动见证）。
 *
 *  为什么不能只看 BKP0R 的魔数
 *    「从没对过时」和「对过时但电池掉了」在 BKP0R 上长得一模一样，都是 0。
 *    能分开它们的是另两个信号：RTCEN 被清 0，以及日历秒数回落到 2000-01-01
 *    （946684800）。VDD 掉电、VBAT 还在时这两个都不动。
 *
 *  为什么不用 RTC->ISR 的 INITS
 *    原计划用它判"日历没初始化"。但 2026-11-28 实测：备份域明明连续
 *    （RTCEN=1、时间对、BKP0R 魔数在），ISR 仍是 0x37，第 4 位 INITS 为 1，
 *    开机读和运行后读完全一样。它只作参考字段 isr0 / isr 打印，不参与判定。
 *
 *  影响什么
 *    只读备份域，不改 trust 语义，BKP0R 一个字节都不动。
 *    唯一的新写入是 BKP1R 的启动计数，它只被本段代码使用。
 *
 *  怎么验证
 *    正常上电发 BKP，应回 state=OK dom=held src0=LSE magic=1，boot 还往上加。
 *    把 BKP_TEST_BDRST 临时改成 1 烧一次，应回 state=LOST dom=lost，
 *    u0 是 946684800（2000-01-01）、bkp0 是 0、boot 从 0 重新数；
 *    再用 TIME 对时，trust 应回到 1，证明丢的东西是可恢复的。
 *============================================================================*/

/* 测试开关：1 = 每次上电先复位备份域，用来在真板上走一遍"丢失"这条路。
 * 只在真板验证时临时改成 1，验证完必须改回 0 再烧正式固件。
 * 注意 BDRST 是软件置位、软件清除的位，必须成对用，理由见下面代码处。 */
#define BKP_TEST_BDRST       0

/* trust 魔数。Rtc_TrustSave 与 Rtc_TrustGet 也用这一个，
 * 提到这里是因为健康检查要先拿它判"魔数还在不在"。 */
#define RTC_TRUST_MAGIC_HI   0x5A17u

/* 启动见证魔数，写进 BKP1R 高 16 位。故意和 trust 魔数取不同的值，
 * 这样"备份寄存器里的数据还在不在"和"对过时没有"能分开看。 */
#define BKP_WIT_MAGIC_HI     0xB007u

/* 结论，按严重程度排：备份域丢了最重，LSE 起不来次之，没对过时最轻。
 * 这四个值只在本段与 BKP 命令里用，没有对外契约。 */
#define BKP_STATE_OK         0u
#define BKP_STATE_LSI        1u
#define BKP_STATE_LOST       2u
#define BKP_STATE_NOMAGIC    3u

/* 开机那一刻 RTCSEL 选的是谁 */
#define BKP_SRC_NONE         0u
#define BKP_SRC_LSE          1u
#define BKP_SRC_LSI          2u

/* 复位原因位图，位序对应 RCC->CSR 的 25 到 31 位，寄存器定义见【stm32f407xx.h】 */
#define BKP_RST_BOR          0x01u
#define BKP_RST_PIN          0x02u
#define BKP_RST_POR          0x04u
#define BKP_RST_SFT          0x08u
#define BKP_RST_IWDG         0x10u
#define BKP_RST_WWDG         0x20u
#define BKP_RST_LPWR         0x40u

typedef struct
{
    uint32_t bdcr;       /* 开机瞬间的 RCC->BDCR */
    uint32_t csr;        /* 开机瞬间的 RCC->CSR，复位标志还没被 Iwdg_Init 清掉 */
    uint32_t isr;        /* 开机瞬间的 RTC->ISR */
    uint32_t bkp0;       /* 开机瞬间的 RTC->BKP0R */
    uint32_t bkp1;       /* 开机瞬间的 RTC->BKP1R */
    uint32_t unix0;      /* 开机瞬间 TR/DR 解出的秒；备份域丢过就是 0 */
    uint16_t boot_cnt;   /* 见证里的启动计数，本次之前数过几次 */
    uint8_t  dom_held;   /* 1 = 上电前备份域没断过电 */
    uint8_t  magic_ok;   /* 1 = BKP0R 里 trust 魔数还在 */
    uint8_t  src_boot;   /* 开机时 RTCSEL 选的是谁，见 BKP_SRC_* */
    uint8_t  state;      /* 结论，见 BKP_STATE_* */
    uint8_t  rst_bits;   /* 复位原因位图，见 BKP_RST_* */
} BkpHealth_t;

BkpHealth_t g_bkp;       /* BKP 命令与串口打印都读它，只在开机时填一次 */

/* 把 RCC->CSR 的复位标志翻成位图。七种复位见 RM0090 的 RCC_CSR 寄存器说明 */
static uint8_t Bkp_RstBits(uint32_t csr)
{
    uint8_t b = 0u;

    if ((csr & RCC_CSR_BORRSTF)  != 0u) { b |= BKP_RST_BOR;  }
    if ((csr & RCC_CSR_PINRSTF)  != 0u) { b |= BKP_RST_PIN;  }
    if ((csr & RCC_CSR_PORRSTF)  != 0u) { b |= BKP_RST_POR;  }
    if ((csr & RCC_CSR_SFTRSTF)  != 0u) { b |= BKP_RST_SFT;  }
    if ((csr & RCC_CSR_IWDGRSTF) != 0u) { b |= BKP_RST_IWDG; }
    if ((csr & RCC_CSR_WWDGRSTF) != 0u) { b |= BKP_RST_WWDG; }
    if ((csr & RCC_CSR_LPWRRSTF) != 0u) { b |= BKP_RST_LPWR; }

    return b;
}

/* 把位图翻成 "POR+PIN" 这样的短串，一个标志都没有时给 "-" */
static uint16_t Bkp_RstName(uint8_t bits, char *out, uint16_t cap)
{
    static const char * const s_nm[7] =
    {
        "BOR", "PIN", "POR", "SFT", "IWDG", "WWDG", "LPWR"
    };

    uint16_t p = 0u;
    uint8_t  i;
    uint8_t  k;

    if (cap < 2u)
    {
        return 0u;
    }

    for (i = 0u; i < 7u; i++)
    {
        if ((bits & (uint8_t)(1u << i)) == 0u)
        {
            continue;
        }
        if ((p != 0u) && ((p + 1u) < cap))
        {
            out[p] = '+';
            p++;
        }
        for (k = 0u; (s_nm[i][k] != '\0') && ((p + 1u) < cap); k++)
        {
            out[p] = s_nm[i][k];
            p++;
        }
    }

    if (p == 0u)
    {
        out[p] = '-';
        p++;
    }
    out[p] = '\0';

    return p;
}

/* 抓一份原始状态并下结论。只能在 Rtc_ClockInit 配时钟源之前调，
 * 之后再调就不是"开机瞬间"了：BDCR 与 RTCEN 已经被自己动过。 */
static void Bkp_Snapshot(void)
{
    uint32_t sel;

    g_bkp.bdcr  = RCC->BDCR;
    g_bkp.csr   = RCC->CSR;
    g_bkp.isr   = RTC->ISR;
    g_bkp.bkp0  = RTC->BKP0R;
    g_bkp.bkp1  = RTC->BKP1R;
    g_bkp.unix0 = Rtc_GetUnix();

    sel = (g_bkp.bdcr & RCC_BDCR_RTCSEL) >> RCC_BDCR_RTCSEL_Pos;
    if (sel == 1u)
    {
        g_bkp.src_boot = BKP_SRC_LSE;
    }
    else if (sel == 2u)
    {
        g_bkp.src_boot = BKP_SRC_LSI;
    }
    else
    {
        g_bkp.src_boot = BKP_SRC_NONE;
    }

    /* 备份域断过电没有，用控制位和日历秒数两个独立信号
     * RTCEN 在 BDCR 里，备份域一复位就回 0，而系统复位不动它；
     * 日历秒数是数据侧证据：备份域复位后 TR/DR 回复位值，解出来是
     * 2000-01-01（946684800），低于 1600000000 这个"明显无效"门槛。
     *
     * 为什么不用 RTC->ISR 的 INITS
     * 2026-11-28 实测：备份域连续时 INITS 也是 1，开机与运行时相同。 */
    g_bkp.dom_held = (((g_bkp.bdcr & RCC_BDCR_RTCEN) != 0u) &&
                      (g_bkp.unix0 >= 1600000000u)) ? 1u : 0u;

    g_bkp.magic_ok = ((g_bkp.bkp0 >> 16) == RTC_TRUST_MAGIC_HI) ? 1u : 0u;

    if ((g_bkp.bkp1 >> 16) == BKP_WIT_MAGIC_HI)
    {
        g_bkp.boot_cnt = (uint16_t)(g_bkp.bkp1 & 0xFFFFu);
    }
    else
    {
        g_bkp.boot_cnt = 0u;               /* 见证也没了：备份域刚被清过 */
    }

    g_bkp.rst_bits = Bkp_RstBits(g_bkp.csr);

    if (g_bkp.dom_held == 0u)
    {
        g_bkp.state = BKP_STATE_LOST;
    }
    else if (g_bkp.src_boot == BKP_SRC_LSI)
    {
        g_bkp.state = BKP_STATE_LSI;
    }
    else if (g_bkp.magic_ok == 0u)
    {
        g_bkp.state = BKP_STATE_NOMAGIC;
    }
    else
    {
        g_bkp.state = BKP_STATE_OK;
    }
}

/* 每次开机把 BKP1R 的启动计数加一。它证明备份寄存器里的数据跨复位还在：
 * 计数连续增长说明电池一直保着，突然从 1 重新数说明备份域被清过。 */
static void Bkp_WitnessUpdate(void)
{
    uint16_t cnt = g_bkp.boot_cnt;

    if (cnt != 0xFFFFu)                    /* 16 位回绕，够看且不会溢出 */
    {
        cnt++;
    }

    RTC->BKP1R = ((uint32_t)BKP_WIT_MAGIC_HI << 16) | (uint32_t)cnt;
}

/* 拼成一行给 BKP 命令回，cap 由调用方给（传 FWD_TX_MAX）。
 * 这一行约 170 字符，远小于 400 字节的发送缓冲，不会截断。 */
uint16_t Bkp_FormatReport(char *out, uint16_t cap)
{
    static const char * const s_state[4] = { "OK", "LSI", "LOST", "NOMAGIC" };
    static const char * const s_src[3]   = { "NONE", "LSE", "LSI" };
    char        rst[28];
    const char *lse;
    const char *lsi;
    uint32_t    bdcr;
    uint32_t    csr;
    uint32_t    bkp0;
    uint8_t     src;
    int         m;

    if ((out == 0) || (cap < 2u))
    {
        return 0u;
    }

    (void)Bkp_RstName(g_bkp.rst_bits, rst, (uint16_t)sizeof(rst));

    /* 这三个寄存器在这里活读，报的是"现在"：BDCR 看 LSE 与 RTCSEL，
     * CSR 看 LSI，BKP0R 看 trust 魔数。开机那一刻的值另由 dom/src0 等表示。 */
    bdcr = RCC->BDCR;
    csr  = RCC->CSR;
    bkp0 = RTC->BKP0R;

    if ((bdcr & RCC_BDCR_LSEON) == 0u)
    {
        lse = "off";
    }
    else
    {
        lse = ((bdcr & RCC_BDCR_LSERDY) != 0u) ? "run" : "fail";
    }

    if ((csr & RCC_CSR_LSIRDY) != 0u)
    {
        lsi = "run";
    }
    else if ((csr & RCC_CSR_LSION) != 0u)
    {
        lsi = "wait";                      /* 使能了还没就绪 */
    }
    else
    {
        lsi = "off";
    }

    src = (uint8_t)((bdcr & RCC_BDCR_RTCSEL) >> RCC_BDCR_RTCSEL_Pos);
    if (src > 2u)
    {
        src = 0u;
    }

    m = snprintf(out, (size_t)cap,
                 "BKP state=%s dom=%s src=%s src0=%s lse=%s lsi=%s "
                 "magic=%u bkp0=%08lX boot=%lu rst=%s trust=%u inits0=%u "
                 "u0=%lu u=%lu\r\n",
                 s_state[(g_bkp.state < 4u) ? g_bkp.state : 0u],
                 (g_bkp.dom_held != 0u) ? "held" : "lost",
                 s_src[src],
                 s_src[g_bkp.src_boot],
                 lse,
                 lsi,
                 (unsigned)(((bkp0 >> 16) == RTC_TRUST_MAGIC_HI) ? 1u : 0u),
                 (unsigned long)bkp0,
                 (unsigned long)g_bkp.boot_cnt,
                 rst,
                 (unsigned)g_rtc_trust,
                 (unsigned)(((g_bkp.isr & RTC_ISR_INITS) != 0u) ? 1u : 0u),
                 (unsigned long)g_bkp.unix0,
                 (unsigned long)Rtc_GetUnix());

    return (m > 0) ? (uint16_t)m : 0u;
}

/* ★ 2026-11-30 加：给 Web 的复位原因快照（见 main.h）
 * 做什么：把开机那一刻抓到的启动计数和复位位图交出去。
 * 为什么加这个口：Web 和 BKP 命令必须读同一份 g_bkp，否则两边会各说各话。
 * 影响什么：只读三个整型，不碰硬件。
 * 怎么验证：/api/status 的 boot / rstb / csr 与 TCP 发 BKP 的结果一致。
 */
void Bkp_GetWebInfo(uint32_t *boot_cnt, uint8_t *rst_bits, uint32_t *csr)
{
    if (boot_cnt != 0)
    {
        *boot_cnt = (uint32_t)g_bkp.boot_cnt;
    }

    if (rst_bits != 0)
    {
        *rst_bits = g_bkp.rst_bits;
    }

    if (csr != 0)
    {
        *csr = g_bkp.csr;
    }
}

uint8_t Rtc_ClockInit(void)
{
    uint32_t t0;

    __HAL_RCC_PWR_CLK_ENABLE();
    PWR->CR |= PWR_CR_DBP;                 /* 打开备份域写保护 */

#if (BKP_TEST_BDRST != 0)
    /* 只测试版走这里：先把备份域复位一次，让 BKP 命令有"丢失"可看。
     * 这段不能用 HAL_Delay，它依赖 SysTick，而这里是启动早期。
     * 2026-11-28 踩过：只置 BDRST 不清，备份域一直停在复位状态，
     * 之后第一次访问 RTC 寄存器就把 CPU 卡在 APB 上（PC 停在 Rtc_BeginInit），
     * 只能靠调试器写 BDCR 把 BDRST 清掉才救回来。ST 的 HAL 也是成对用。 */
    RCC->BDCR |= RCC_BDCR_BDRST;
    for (t0 = 0u; t0 < 1000u; t0++)        /* 约 6 us，让域复位走完 */
    {
        __NOP();
    }
    RCC->BDCR &= ~RCC_BDCR_BDRST;
    for (t0 = 0u; t0 < 100000u; t0++)      /* 约 1 ms，等复位真正释放 */
    {
        __NOP();
    }
#endif

    /* ★ 先把备份域原始状态抄下来（2026-11-28 加）
     * 必须在这儿：下面要配时钟源、末尾要读信任位，都会改这些寄存器
     * 抄的是"上电那一刻"，晚了就只能看见自己写进去的东西 */
    Bkp_Snapshot();

    /* 时钟源只在第一次上电时配；RTCEN 已经置位说明电池保着，别动它 */
    if ((RCC->BDCR & RCC_BDCR_RTCEN) == 0u)
    {
        RCC->BDCR |= RCC_BDCR_LSEON;
        t0 = HAL_GetTick();
        while (((RCC->BDCR & RCC_BDCR_LSERDY) == 0u) && ((HAL_GetTick() - t0) < 5000u))
        {
        }

        if ((RCC->BDCR & RCC_BDCR_LSERDY) != 0u)
        {
            RCC->BDCR &= ~RCC_BDCR_RTCSEL;
            RCC->BDCR |= RCC_BDCR_RTCSEL_0;    /* 01 = LSE */
            g_rtc_src = 1u;
        }
        else
        {
            RCC->CSR |= RCC_CSR_LSION;
            t0 = HAL_GetTick();
            while (((RCC->CSR & RCC_CSR_LSIRDY) == 0u) && ((HAL_GetTick() - t0) < 2000u))
            {
            }
            RCC->BDCR &= ~RCC_BDCR_RTCSEL;
            RCC->BDCR |= RCC_BDCR_RTCSEL_1;    /* 10 = LSI */
            g_rtc_src = 2u;
        }

        RCC->BDCR |= RCC_BDCR_RTCEN;
    }
    else
    {
        /* 备份域已经在跑（电池保着的）：不重配，但要把真实时钟源报出来，
         * 否则诊断量看起来像"没起来"，会误导后面排查的人 */
        uint32_t sel = (RCC->BDCR & RCC_BDCR_RTCSEL) >> 8;

        g_rtc_src = (uint8_t)((sel == 1u) ? 1u : 2u);
    }

    Rtc_BeginInit();
    RTC->PRER = (127u << 16) | 255u;       /* 32768 / (127+1) / (255+1) = 1 Hz */

    /* 时间明显不对（没设过、电池掉过）才写一个起点
     * 2026-11-28 改：起点不再"等记录仪校准"，而是等 PC 或 SNTP 通过
     * TIME 命令校准。信任标志这时仍是 0，所以不会往下发。 */
    if (Rtc_GetUnix() < 1600000000u)
    {
        Rtc_SetUnix(1764000000u);          /* 占位值，2025-11-24 */
    }

    Rtc_EndInit();

    /* 重启后把上次记下的信任来源读回 RAM
     * 为什么：不读回来的话 g_rtc_trust 是 0，网关会退回"抄记录仪"的老路径，
     *   把刚对好的时间换成记录仪那个 62 ppm 的钟 */
    (void)Rtc_TrustGet();

    /* 每上电一次就把启动计数加一，用来证明 BKP 里的数据真的跨过了复位
     * 计数连续增长说明电池一直保着；从 1 重新数说明备份域被清过 */
    Bkp_WitnessUpdate();

    return g_rtc_src;
}

uint32_t Rtc_GetUnix(void)
{
    uint32_t tr = RTC->TR;
    uint32_t dr = RTC->DR;
    uint16_t y;
    uint8_t  mo, d, h, mi, s;

    h  = Rtc_Bcd2Bin((uint8_t)((tr >> 16) & 0x3Fu));
    mi = Rtc_Bcd2Bin((uint8_t)((tr >> 8) & 0x7Fu));
    s  = Rtc_Bcd2Bin((uint8_t)(tr & 0x7Fu));
    y  = (uint16_t)(2000u + Rtc_Bcd2Bin((uint8_t)((dr >> 16) & 0xFFu)));
    mo = Rtc_Bcd2Bin((uint8_t)((dr >> 8) & 0x1Fu));
    d  = Rtc_Bcd2Bin((uint8_t)(dr & 0x3Fu));

    return Rtc_CalToUnix(y, mo, d, h, mi, s);
}

/*==============================================================================
 *  信任来源：只有被可信源校准过的时间才允许往下发
 *
 *  做什么
 *    在 RTC 备份寄存器 0 号里记下"这个时间是谁给的"，重启后还能读回来。
 *
 *  为什么
 *    网关原来抄记录仪的时间（0x102 帧带 unix 秒）。现在要反向给记录仪对时，
 *    两边互相抄就成了 A 抄 B、B 抄 A，谁也不会变准。
 *    所以要有一个标志说明"手里这个时间是不是独立可信的"，只有是才往下发。
 *
 *  影响什么
 *    高 16 位放魔数，低 8 位放来源，这样"没写过"和"写过但来源是 0"能分开。
 *    整个工程没有别的模块用备份寄存器，0 号不会撞车。
 *
 *  怎么验证
 *    TCP 发 TIME 之后读 RTC->BKP0R，高 16 位应是 0x5A17。
 *    断电重启后 g_rtc_trust 应还是 1。
 *============================================================================*/
/* 魔数 RTC_TRUST_MAGIC_HI 的定义在上一节（备份域健康检查）。
 * 健康检查要先拿它判"魔数还在不在"，所以定义提前了，值不变。 */

static void Rtc_TrustSave(uint8_t src)
{
    __HAL_RCC_PWR_CLK_ENABLE();            /* 写备份寄存器要先打开备份域 */
    PWR->CR |= PWR_CR_DBP;
    RTC->BKP0R = ((uint32_t)RTC_TRUST_MAGIC_HI << 16) | (uint32_t)(src & 0xFFu);
}

uint8_t Rtc_TrustGet(void)
{
    uint32_t v = RTC->BKP0R;               /* 读不需要解锁，只有写才要 */

    g_rtc_trust = ((v >> 16) == RTC_TRUST_MAGIC_HI) ? (uint8_t)(v & 0xFFu) : 0u;
    return g_rtc_trust;
}

/* 只写计数器，不碰信任标志。返回 1 表示写进去了，0 表示时间明显无效被拒 */
static uint8_t Rtc_WriteCounter(uint32_t unix_s)
{
    uint16_t y;
    uint8_t  mo, d, h, mi, s;

    if (unix_s < 1600000000u)              /* 明显无效的时间不写进备份域 */
    {
        return 0u;
    }

    Rtc_UnixToCal(unix_s, &y, &mo, &d, &h, &mi, &s);

    Rtc_BeginInit();
    RTC->TR = ((uint32_t)Rtc_Bin2Bcd(h) << 16) |
              ((uint32_t)Rtc_Bin2Bcd(mi) << 8) |
              (uint32_t)Rtc_Bin2Bcd(s);
    RTC->DR = ((uint32_t)Rtc_Bin2Bcd((uint8_t)(y % 100u)) << 16) |
              ((uint32_t)Rtc_Bin2Bcd(mo) << 8) |
              (uint32_t)Rtc_Bin2Bcd(d);
    Rtc_EndInit();

    g_rtc_set_cnt++;
    return 1u;
}

void Rtc_SetUnix(uint32_t unix_s)
{
    (void)Rtc_WriteCounter(unix_s);
}

/* 写时钟并记下来源
 * src 必须是 1 到 3，分别代表 PC / SNTP / ESP32。
 * 时间不合法时连信任标志都不动，免得留下"已对时"的假标记。 */
void Rtc_SetUnixFrom(uint32_t unix_s, uint8_t src)
{
    if (Rtc_WriteCounter(unix_s) == 0u)
    {
        return;
    }

    Rtc_TrustSave(src);
    g_rtc_trust = src;
}

/* FAT 时间戳：没有时区概念，所以这里把 UTC 换成东八区的墙上时间 */
uint32_t Rtc_FatTime(void)
{
    uint32_t t = Rtc_GetUnix();
    uint16_t y;
    uint8_t  mo, d, h, mi, s;

    if (t < 1600000000u)                   /* 还没校准：给个固定值，不要给 0 */
    {
        t = 1600000000u;
    }
    t += 8u * 3600u;

    Rtc_UnixToCal(t, &y, &mo, &d, &h, &mi, &s);

    if (y < 1980u)
    {
        y = 1980u;
    }

    return ((uint32_t)(y - 1980u) << 25) | ((uint32_t)mo << 21) | ((uint32_t)d << 16) |
           ((uint32_t)h << 11) | ((uint32_t)mi << 5) | ((uint32_t)(s / 2u));
}

/*==============================================================================
 *  ★ FreeRTOS 应用钩子（2026-11-28 加，R0）
 *
 *  做了什么
 *    补内核要求应用自己实现的三处回调：心跳钩子、栈溢出、堆分配失败。
 *
 *  为什么
 *    调度器接管 SysTick 后 HAL 的 1 ms 时基要靠心跳钩子续上，否则所有
 *    HAL_GetTick 超时全部失效；另两个钩子默认是空的，真出问题只会静默死机。
 *
 *  影响什么
 *    正常路径每 1 ms 多一次 HAL_IncTick 自增；异常路径只写计数并打印。
 *
 *  怎么验证
 *    正常运行时 TCP 发 RTOS，hmin 应保持 0（没分配失败过）；
 *    把 GW_MAIN_TASK_STACK_WORDS 临时改小，串口应出现 [RTOS] STACK OVERFLOW。
 *============================================================================*/
char     g_rtos_ovf_name[16];
volatile uint32_t g_rtos_ovf_cnt = 0u;
volatile uint32_t g_rtos_malloc_fail = 0u;

void vApplicationTickHook(void)
{
    HAL_IncTick();
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    uint8_t i;

    (void)xTask;
    g_rtos_ovf_cnt++;

    for (i = 0u; (i < 15u) && (pcTaskName[i] != '\0'); i++)
    {
        g_rtos_ovf_name[i] = pcTaskName[i];
    }
    g_rtos_ovf_name[i] = '\0';

    printf("[RTOS] STACK OVERFLOW task=%s\r\n", g_rtos_ovf_name);

    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

void vApplicationMallocFailedHook(void)
{
    g_rtos_malloc_fail++;

    printf("[RTOS] malloc failed, heap left=%u B\r\n",
           (unsigned)xPortGetFreeHeapSize());

    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/*==============================================================================
 *  ★ 主循环任务（2026-11-28 加，R0）
 *
 *  做了什么
 *    把原来 main() 里的 while (1) 整段搬进来，循环体一行逻辑都没改。
 *
 *  为什么
 *    R0 只证明"换调度器不改行为"，真正的拆任务（SD/UI/NET/CAN）从 R1 开始。
 *
 *  影响什么
 *    循环现在用任务栈而不是主栈；主栈只在启动初始化阶段使用。
 *
 *  怎么验证
 *    CSV 回放 sha256、24 寄存器映射、rawq_ovf 增量与 P0 基线一致；
 *    TCP 发 QT，lmax 与迁移前同量级。
 *============================================================================*/
#define GW_MAIN_TASK_STACK_WORDS   1024u   /* 4 KB；Keil 静态分析最大栈深 1136 B */
#define GW_SD_TASK_STACK_WORDS     1024u   /* 4 KB；SD 链最大栈深 1136 B（同一个 .htm） */

/* 2026-11-28 R1：FatFs 只有一份，sd_log 写卡和 net_up 读卡必须互斥 */
static SemaphoreHandle_t s_fs_lock;

/* 2026-11-28 R1 诊断：确认 gw_sd 到底跑了多少次、主循环抢锁失败多少次 */
volatile uint32_t g_sd_loops = 0u;
volatile uint32_t g_sd_poll_us_max = 0u;
volatile uint32_t g_fs_busy = 0u;

/* 2026-11-28 加：把主循环里唯一两段没打点的代码量出来，单位是 DWT 周期
 * 做什么：LVGL 刷屏与补传读卡各记一个"最长一次"
 * 为什么：QTR 清零后跑七分钟，所有打了探针的段最大只有 3.8 ms（TCP），
 *   而主循环最坏一圈还有 57.7 ms，说明时间花在这两段没打点的地方
 * 影响什么：各多一次读寄存器与比较，没有阻塞，不改任何行为
 * 怎么验证：RTOS 回 uic / upc，二者之一应接近 lmax */
volatile uint32_t g_ui_max_cyc = 0u;
volatile uint32_t g_up_max_cyc = 0u;
static void Gw_MainTask(void *argument)
{
    uint32_t last_tick = 0u;
    uint32_t last_stat = 0u;
    uint32_t last_link = 0u;
    uint8_t  last_link_state = 0xFFu;
    uint32_t last_biz = 0u;         /* 2026-11-30 加：业务帧发送节拍 */
    uint32_t biz_c1_last = 0u;      /* 上一秒 CAN1 收到帧数，算增量用 */
    uint32_t biz_c2_last = 0u;      /* 上一秒 CAN2 收到帧数，算增量用 */
    uint32_t _pf_t;            /* 2026-11-30: main-loop segment timing mark */

    (void)argument;

    while (1)
    {
        /* ★ 主循环只做不阻塞的事
         * · 一旦被某件事堵住：屏会卡、命令会迟、告警会漏
         * · 所以每件事都必须"查一次就走"，或者自带超时
         */

        /* 2026-11-28 加：量主循环一圈实际多长
         * · 为什么放第一句：从这里到下一次回到这里，才是完整的一圈
         * · 圈末的 HAL_Delay(1u) 单独量，验证"每圈至少 1 ms"这个猜测
         * · 只读一个寄存器和加一次累加，没有阻塞 */
        Prof_LoopEnter();

        /* 2026-11-29 加：自测在跑时收发一帧，没在跑时只有一次比较
         * · 为什么放这里：调用间隔就是两帧的间隔，不在这里调自测不会推进
         * · 影响什么：跑测时一圈最多多 20 ms（LINK_FRAME_TIMEOUT_MS），闲时零开销
         * · 怎么验证：TCP 发 LNK N 200 后 LNK 的 sent 每圈加一，跑满 run 变 0 */
        PF_SEG_BEG();
        Link_Poll();
        PF_SEG_END(PF_S_LINK);

        /* 2026-11-30 加：ToF Modbus RTU 主站状态机
         * · 为什么放这里：和 Link_Poll 一样，调用间隔就是状态机的推进节奏
         * · 影响什么：跑一个事务期间每圈几微秒；40 ms 一轮，不阻塞
         * · 怎么验证：TCP 发 TOF，req 每 40 ms 加一，age 小于 TOF_FRESH_MS */
        PF_SEG_BEG();
        Tof_Poll();
        PF_SEG_END(PF_S_TOF);

        /* ★ LVGL 计时
         * · 每 5 ms 喂一次 lv_timer_handler：慢了掉帧，快了白烧 CPU
         */
        if ((HAL_GetTick() - last_tick) >= 5u)
        {
            PF_SEG_BEG();
            {
                uint32_t ui0 = PROF_NOW();

                last_tick = HAL_GetTick();
                lv_timer_handler();
                Ui_Update((last_link_state == 1u) ? 1u : 0u);
                ui0 = PROF_NOW() - ui0;
                if (ui0 > g_ui_max_cyc)
                {
                    g_ui_max_cyc = ui0;
                }
            }
            PF_SEG_END(PF_S_LVGL);

#if (CAN_ENABLE != 0)
            PF_SEG_BEG();
            CanGw_Poll();
            PF_SEG_END(PF_S_CANP1);
            PF_SEG_BEG();
            App_SyncFromCan();
            PF_SEG_END(PF_S_APPSYN);
#endif

            PF_SEG_BEG();
            Modbus_PushData((last_link_state == 1u) ? 1u : 0u);
            PF_SEG_END(PF_S_MBPUSH);
        }

        /* ★ 2026-11-22：四个网络服务的轮询
         * · 每个都只查一次就返回，不在这里等任何一家的数据
         * · 顺序固定：TCP 连接 到 Modbus 到 HTTP 到发现应答，界面更新排在它们之前
         */
        PF_SEG_BEG();
        Net_TcpPoll();
        PF_SEG_END(PF_S_TCP);
        PF_SEG_BEG();
        Modbus_TcpPoll();
        PF_SEG_END(PF_S_MBTCP);
        PF_SEG_BEG();
        Web_SrvPoll();
        PF_SEG_END(PF_S_WEB);

        /* ★ 2026-11-30 加：UDP 5002 发现应答
         * · 非阻塞：每次最多读一个数据报，200 ms 内最多回一次
         * · 不在这里打点：PF_S_NUM 是固定枚举，加段会改 QTS 的字段数
         * · 怎么验证：DISC 的 req/ok 同步涨，Q 的 lmax 不劣化 */
        Net_DiscoveryPoll();

        /* 2026-11-28 R1：SD 落盘已经搬到 gw_sd 任务（优先级 2）
         * · 主循环不再写卡，50~100 ms 的 f_write/f_sync 不在这里
         * · 行队列是单生产者（本循环）单消费者（gw_sd），32 行够 3 秒
         * · 怎么验证：QT 的 lmax 应从 115 ms 级别掉到 20 ms 以内 */

        /* 2026-11-28 R1：补传要读卡，和 gw_sd 写卡互斥
         * · 做什么：先抢 FatFs 锁（0 超时），抢到才轮询 socket 7
         * · 为什么用 0 超时：gw_sd 正写卡时主循环必须立刻走开，不能等
         * · 影响什么：写卡的那几百毫秒里补传少轮询几次，吞吐仍够 1 KB/s
         * · 怎么验证：uplink_sink.py 照常收文件；CSV 行数仍约 10 行/秒 */
        if (xSemaphoreTake(s_fs_lock, 0) == pdTRUE)
        {
            uint32_t up0 = PROF_NOW();

            PF_SEG_BEG();
            Net_UpPoll();
            PF_SEG_END(PF_S_UP);
            up0 = PROF_NOW() - up0;
            if (up0 > g_up_max_cyc)
            {
                g_up_max_cyc = up0;
            }
            (void)xSemaphoreGive(s_fs_lock);
        }
        else
        {
            g_fs_busy++;
        }

        /* 2026-11-27 加：设备表轮询
         * 做什么：判在线/离线、算每秒速率、同步"记录了多少"
         * 为什么放在这里：它只改几个计数器，几微秒，但界面要读它
         * 怎么验证：拔掉一台设备，1.5 秒后卡片变灰，再 2 秒消失 */
        PF_SEG_BEG();
        GwDev_Poll();
        PF_SEG_END(PF_S_GWDEV);

        /* 2026-11-28 加：给记录仪对时
         * 做什么：手里有可信时间的话，启动时补发一帧，之后每 5 分钟一帧
         * 为什么：记录仪的 LSE 漂 62 ppm，一天差 5 秒多；网关就在旁边
         * 影响什么：没有可信时间时只做一次比较就返回，一帧都不发
         * 怎么验证：PCAN 抓包，0x0A0 大约 300 秒一帧，且上游对时后立刻来一帧 */
        PF_SEG_BEG();
        CanGw_TimeSyncPoll();
        PF_SEG_END(PF_S_TMSYN);

        /* 2026-11-27 加：补传之后立刻补一次 CAN 解码
         * 做什么：把 Net_UpPoll 期间可能积压的 CAN 原始帧处理掉。
         * 为什么需要：读卡会 __disable_irq 关中断 171 us，还要等卡内部完成；
         *   这期间主循环停住，记录仪一拍 5 帧连发会把 bxCAN 的 6 个硬件邮箱塞满。
         *   实测补传满速时 row_bad 60 秒涨 90 行，静置时一行不涨。
         * 影响什么：正常情况下一圈多调一次，队列空时几乎不花时间。
         * 怎么验证：满载补传时 row_bad 增量应归零（见 docs/06-故障案例.md）。 */
#if (CAN_ENABLE != 0)
        PF_SEG_BEG();
        CanGw_Poll();
        PF_SEG_END(PF_S_CANP2);
#endif

        /* 2026-11-22: the old loop hammered W5500 registers at ~56k SPI
         * transactions/sec with no gap.  At SCLK=21 MHz that starves the
         * chip's internal command arbiter and makes Sn_CR commands flaky.
         * A 1 ms gap adds negligible TCP latency but cuts poll rate ~50x. */
        /* ★ 2026-11-28 改：这一句从 HAL_Delay 换成 vTaskDelay
         * · 为什么必须让出 CPU：SD 任务优先级低，主循环忙等时它永远拿不到时间
         * · 为什么是 2 个 tick：保证至少 1 ms 的 SPI 间隔，W5500 才不会被刷屏式轮询
         * · 影响什么：主循环一圈从约 3.4 ms 变成约 3.0 ms，LVGL 仍是 5 ms 一刷
         * · 怎么验证：QT 的 slp 仍在 1~2 ms 量级，lmax 下降，SD 水位正常 */
        {
            uint32_t t_sleep = PROF_NOW();

            vTaskDelay(2u);

            t_sleep = PROF_NOW() - t_sleep;
            Prof_LoopSleep(t_sleep);
        }

        PF_SEG_BEG();
        if ((HAL_GetTick() - last_link) >= 1000u)
        {
            uint8_t link;

            last_link = HAL_GetTick();
            link = W5500_LinkUp();

            if (link != last_link_state)
            {
                last_link_state = link;
                printf("[W5500] LINK %s\r\n", (link != 0u) ? "UP" : "DOWN");
            }
        }

        if ((HAL_GetTick() - last_stat) >= 1000u)
        {
            last_stat = HAL_GetTick();
            printf("RX=%lu err=%lu | T=%d.%02u H=%u.%u P=%lu hPa\r\n",
                   (unsigned long)g_data_frames,
                   (unsigned long)g_i2c_err_count,
                   (int)(g_reg.temp_x100 / 100),
                   (unsigned)((g_reg.temp_x100 < 0 ? -g_reg.temp_x100 : g_reg.temp_x100) % 100),
                   (unsigned)(g_reg.humi_x10 / 10u),
                   (unsigned)(g_reg.humi_x10 % 10u),
                   (unsigned long)(g_reg.press_pa / 100u));

#if (CAN_ENABLE != 0)
            /* 每秒一行 CAN 链路状态
             * 解码已经搬到 can_gw.c 的接收中断里，这里只看计数 */
            {
                const CanGwData_t *d = CanGw_GetData();

                printf("[CAN] rx=%lu st=%lu ack=%lu link=%u | seq=%u drop=%lu "
                       "ver=%u st=0x%02X rtc=%lu\r\n",
                       (unsigned long)d->frames,
                       (unsigned long)d->stat_frames,
                       (unsigned long)g_can_ack_err,
                       (unsigned)d->valid,
                       (unsigned)d->seq,
                       (unsigned long)d->drop,
                       (unsigned)d->proto_ver,
                       (unsigned)d->status,
                       (unsigned long)d->rtc);
            }
#endif
        }
        /* ★ 喂狗放在整圈最末尾
         * · 它证明的是"这一整圈跑完了"，而不是"某一段没卡住"
         * · 绝对不能放进 SysTick 或定时器中断里喂，那等于把看门狗废掉
         */
        PF_SEG_END(PF_S_PR1S);

        /* ★ 2026-11-30 加：每秒把网关摘要作为业务帧发给 ESP32
         *
         * ★ 做了什么
         *   组一行 ASCII 摘要（首字节 H，字段顺序 t/d/o/c1/c2/u）；
         *   t 排最前：payload 只有 31 字符，截断从尾部丢，ToF 最要紧；
         *   u = 1 表示补传 socket 已建立（W5500 状态 0x17）；
         *   调 Link_SendPayload 发到数据面，返回 BUSY 就跳过这一秒。
         *
         * ★ 为什么放在这里
         *   一秒一帧，间隔用 HAL_GetTick 判，不用 HAL_Delay 卡住主循环；
         *   自测在跑时接口返回 BUSY 让路，业务帧绝不插进自测的收发窗口。
         *
         * ★ 影响什么
         *   115200 下每帧 38 字节约 3.3 ms（10 bit / 115200 算得），一秒一次；
         *   业务帧计数走 biz_*，与自测的 sent/ok 分开记，互不污染。
         *
         * ★ 怎么验证
         *   LNK 的 bsent/bok 每秒各加一；LNK N 200 自测仍 200/200；
         *   拔掉对端数据线后 bsent 照涨、blost 每秒加一。
         */
        if ((HAL_GetTick() - last_biz) >= 1000u)
        {
            uint8_t  biz[LINK_PAYLOAD_LEN];
            uint8_t  i;
            uint16_t tof_mm = 0u;
            uint32_t c1;
            uint32_t c2;
            const Tof_Probe_t *tpr;

            last_biz = HAL_GetTick();

            /* 新鲜度判据与屏幕一致：超过 TOF_FRESH_MS 就当这一秒没有距离 */
            tpr = Tof_Result();
            if ((tpr->valid != 0u) &&
                ((HAL_GetTick() - tpr->last_ok_tick) <= TOF_FRESH_MS))
            {
                tof_mm = tpr->dist_mm;
            }

            c1 = g_can_rx_frames;
            c2 = g_can2_rx_frames;

            for (i = 0u; i < (uint8_t)sizeof(biz); i++)
            {
                biz[i] = 0u;
            }

            (void)snprintf((char *)biz, sizeof(biz),
                           "H t=%u d=%u o=%u c1=%lu c2=%lu u=%u",
                           (unsigned)tof_mm,
                           (unsigned)GwDev_Count(),
                           (unsigned)GwDev_OnlineCount(),
                           (unsigned long)(c1 - biz_c1_last),
                           (unsigned long)(c2 - biz_c2_last),
                           (unsigned)((g_up.last_sr == 0x17u) ? 1u : 0u));

            biz_c1_last = c1;
            biz_c2_last = c2;

            (void)Link_SendPayload(biz);
        }

        IWDG->KR = 0xAAAAu;
    }
}

/*==============================================================================
 *  ★ SD 落盘任务（2026-11-28 加，R1）
 *
 *  做了什么
 *    每 1 ms 取一次 sd_log 的行队列，拼行、攒十行、写卡、回读自检。
 *
 *  为什么单独一个任务
 *    f_write 最坏 50.9 ms、f_sync 最坏 53.0 ms（2026-11-22 实测），
 *    放在主循环里就是整机停顿；挪出来后主循环只负责收行，不再等卡。
 *
 *  影响什么
 *    优先级 2（主循环 3）：只有主循环 vTaskDelay 时它才拿到 CPU，
 *    一次 50 ms 的写卡会被主循环切成几十段，单段不超过几毫秒。
 *
 *  怎么验证
 *    TCP 发 RTOS，sd 的剩余栈应大于 1024；QT 的 lmax 应明显下降；
 *    rows 每秒涨约 10，rovf/ferr/self 不动。
 *============================================================================*/
static void Gw_SdTask(void *argument)
{
    (void)argument;

    for (;;)
    {
        if (xSemaphoreTake(s_fs_lock, portMAX_DELAY) == pdTRUE)
        {
            uint32_t t0 = PROF_NOW();

            g_sd_loops++;
            SdLog_Poll();
            t0 = PROF_NOW() - t0;
            if (t0 > g_sd_poll_us_max)
            {
                g_sd_poll_us_max = t0;
            }
            (void)xSemaphoreGive(s_fs_lock);
        }
        vTaskDelay(1u);
    }
}

/* ★ 2026-11-30 加：上电先把 ToF 的 TX 脚（PB10）钉在高电平
 * 做什么：HAL_Init 之后立刻把 PB10 配成推挽输出并写 1，等 Tof_Init 再切成 AF7
 * 为什么：Tof_Init 是懒初始化（第一次 Tof_Poll 才配 USART3）；在那之前 PB10 是
 *   复位默认的浮空输入，而 ToF 模块的 RX 就接在这根线上，浮空会被它当噪声/帧
 * 影响什么：启动时多一次 GPIO 配置；后面 tof_hw_config 改成 AF7 推挽，空闲同为高
 * 怎么验证：烧完立刻发 TOF，ok 从第一个请求就正常，而不是哑几秒才恢复
 * 注意：先写 ODR 再切模式，否则切换那一瞬可能先掉低
 */
static void Tof_TxParkHigh(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);

    gpio.Pin   = GPIO_PIN_10;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
}


int main(void)
{
    /* 2026-11-27 注意：这里原本想读 RCC->CSR 记复位原因，但放在 HAL_Init()
     * 之前会把启动流程搞乱（实测 SD 挂不上、g_sdlog.stage 停在 0），已回滚。
     * 要查复位原因请挪到 HAL_Init() 之后，或者直接看 g_hardfault_pc 是否非 0。 */

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* 2026-11-30 加：先把 ToF 的 TX 钉高，消掉懒初始化之前的浮空窗口 */
    Tof_TxParkHigh();

    USART1_Init();
    printf("\r\n\r\n[BOOT] LVGL + I2C\r\n");

    SystemClock_Config();
    USART1->BRR = (uint16_t)((84000000u + 57600u) / 115200u);
    printf("[CLOCK] ok, SYSCLK=%lu Hz\r\n", (unsigned long)HAL_RCC_GetHCLKFreq());

    /* 2026-11-28 加：打开 DWT 周期计数器
     * 为什么放在时钟配置之后：CYCCNT 的换算要用真实主频
     * 影响什么：只开一个调试计数器，不占外设、不影响中断延迟
     * 怎么验证：TCP 发 QT，mhz 应回 168 */
    Prof_Init();

    /* RTC 要在 SD 挂载之前起来，否则第一批文件的时间戳还是 1980 */
    (void)Rtc_ClockInit();
    printf("[RTC] src=%u trust=%u unix=%lu\r\n",
           (unsigned)g_rtc_src, (unsigned)g_rtc_trust,
           (unsigned long)Rtc_GetUnix());

#if (CAN_ENABLE == 0)
    if (I2C_Link_Init() != HAL_OK)
    {
        printf("[I2C] init FAIL\r\n");
        while (1)
        {
        }
    }
    printf("[I2C] slave ok, addr=0x%02X\r\n", (unsigned)I2C_LINK_ADDR7);

    /* ★ 先挂一次从机接收
     * · 挂上之后要等它收满一份才会回调，所以开机就要挂
     * · 之后每取走一帧都要再挂一次
     */
    I2C_Link_Arm();
#else
    printf("[CAN] I2C slave disabled, PB8/PB9 -> CAN1\r\n");
#endif

    LED_Init();
    SPI_LCD_Init();
    printf("[LCD] init ok\r\n");

#if (CAN_ENABLE != 0)
    if (CanGw_Init(0u) == HAL_OK)
    {
        printf("[CAN] init ok, 500 kbps, PB8=RX PB9=TX\r\n");
    }
    else
    {
        printf("[CAN] init FAIL at step %u\r\n", (unsigned)g_can_init_step);
    }
#endif

    /* 2026-11-24 加：第二路 CAN（PB12/PB13）的回环自检
     * 做了什么：把 CAN2 配成内部回环，发一帧再收回，结果存进 g_can2_self_test
     * 为什么先用回环：收发器还没到、总线还断着，回环不依赖任何外部硬件，
     *   能把"CAN2 外设/引脚有问题"和"硬件没到"这两件事分开
     * 怎么验证：TCP 敲 Q，末尾 c2=0 表示通过，非 0 是出错步骤号
     * 2026-11-26：收发器已接，改成 CanGw_Init2(0u) 走正常总线模式
     */
#if (CAN_ENABLE != 0)
    if (CanGw_Init2(0u) == HAL_OK)
    {
	/* ★ 2026-11-26 改：正常总线模式下不再跑回环自检
	 * · 为什么：CanGw_SelfTest2() 是为回环写的，它会真的往外发一帧 0x2E0；
	 *   总线上一旦没有别的节点应答，这帧就永远等不到 ACK，自检必然超时，
	 *   c2 会变成一个"假失败码"，掩盖真正的问题
	 * · 影响什么：c2 固定为 0xFD（=正常模式未自检），网关/回归脚本看到它不要当故障
	 * · 怎么验证：发 Q，末尾 c2=253；真实收发能力改由"另一端能不能收到帧"来证明 */
	g_can2_self_test = 0xFDu;
	printf("[CAN2] normal mode, 500 kbps, PB12=RX PB13=TX\r\n");
    }
    else
    {
        g_can2_self_test = 0xFEu;
        printf("[CAN2] init FAIL\r\n");
    }
#endif

    /* ★ 2026-11-22：W5500 上电初始化
     * 做了什么：顺序做四步，SPI 引脚 到 硬复位 到 读版本寄存器 到 写读 socket 寄存器
     * 为什么分步：一步到位出错看不出是哪一段坏的，step 停在几就是第几步
     * 影响什么：socket 0 的 2KB 收发缓冲被占用
     */
    if (W5500_PortInit() == 0)
    {
        (void)W5500_PortTest();
        /* W5500_OpenBurstTest(); */
        (void)W5500_NetInit();

        /* ★ 2026-11-23：socket 0 从"回显服务器"改成"网关命令通道"
         * 做什么：让电脑能往 CAN 总线打帧，F103 的 ISO-TP 才有对手方
         * 影响什么：回显没了，PING 顶替冒烟测试，测试脚本改用命令通道
         * 怎么验证：telnet 5000 敲 PING 回 PONG，敲 Q 回一行计数 */
        if (Net_TcpInit() != 0) printf("[TCP] init FAIL\r\n");
        else printf("[TCP] cmd channel on port %u (PING / Q / CAN)\r\n", NET_TCP_CMD_PORT);

        /* ★ 2026-11-22 新增：Modbus TCP 从站
         * 做什么：在 socket 1 上开 502 端口，对外提供 16 个保持寄存器
         * 为什么放在这里：Net_TcpInit 内部已经等过 PHY 链路，此时链路必 UP
         * 影响什么：只占 socket 1，socket 0 的回显不受影响
         * 怎么验证：串口出现 [MODBUS] slave on port 502, 16 regs
         */
        if (Modbus_TcpInit() != 0)
        {
            printf("[MODBUS] init FAIL\r\n");
        }
        else
        {
            printf("[MODBUS] slave on port %u, %u regs\r\n",
                   MODBUS_TCP_PORT, MODBUS_REG_COUNT);
        }

        /* ★ 2026-11-23 新增：HTTP 服务器
         * 做什么：在 socket 2~4 上开 80 端口，浏览器能看到实时数据
         * 为什么放在这里：和 Modbus 同理，必须等 PHY 链路 UP 之后再开 socket
         * 影响什么：占 socket 2~4 三个，页面分块发，正文不进 RAM
         * 怎么验证：浏览器打开 http://192.168.1.100/ ，串口出现 [WEB] GET /
         */
        if (Web_SrvInit() != 0)
        {
            printf("[WEB] init FAIL\r\n");
        }
        else
        {
            printf("[WEB] http server on port %u\r\n", WEB_SRV_PORT);
        }

        /* ★ 2026-11-30 加：UDP 5002 发现应答
         * 做什么：socket 5 开 UDP 5002，上位机广播 GW? 1 时单播回一行 GW!。
         * 为什么放在 Web_SrvInit 之后：只依赖 W5500 和静态网络参数，
         *   而 Net_TcpInit 已经等过 PHY 链路，这里不能再等 5 s。
         * 影响什么：多占 socket 5，不动 0/1/2~4/7 的分配。
         * 怎么验证：PC 侧 discover() 返回 1 台；DISC 回 sr=34。 */
        (void)Net_DiscoveryInit();
    }
    else
    {
        printf("[W5500] init FAIL at step %u\r\n",
               (unsigned)W5500_PortLastStep());
    }

    lv_port_init();
    Ui_Create();

    /* 临时诊断：量一下 LVGL 堆实际用了多少，测完删
     * LV_MEM_SIZE 现在配的是 64 KB，如果只用了几 KB 就能大幅缩减 */
    {
        lv_mem_monitor_t mon;

        lv_mem_monitor(&mon);
        printf("[MEM] total=%lu free=%lu used=%lu max=%lu %u%%\r\n",
               (unsigned long)mon.total_size,
               (unsigned long)mon.free_size,
               (unsigned long)(mon.total_size - mon.free_size),
               (unsigned long)mon.max_used,
               (unsigned)mon.used_pct);
    }
    printf("[LVGL] init ok, %dx%d\r\n", 240, 240);

    printf("[LOOP] running\r\n");

    printf("[LOOP] enter while\r\n");

    /* ★ 看门狗放在这里才启动
     * · 前面 W5500 和 LVGL 的初始化可能耗时较长，太早启动会把自己咬复位
     * · 初始化完成后启动，之后每一圈主循环末尾喂一次
     */
    /* 2026-11-27 加：SD 镜像账本初始化
     * 做什么：挂载 SD 卡、建 REC 目录、找文件号、打开文件
     * 为什么放在看门狗启动之前：首次挂载要扫目录，耗时不定，
     *   放在 Iwdg_Init 之后有被咬复位的风险
     * 影响什么：卡不在时不阻塞，只记 g_sdlog.mounted = 0，其它功能照常
     * 怎么验证：插卡上电后拔卡，0:\REC\GW0001.CSV 应该是刚写的
     */
    SdLog_Init();

    /* 2026-11-27 加：补传通道初始化
     * 做什么：建 0:\OK\ 和 0:\UP\、读游标
     * 为什么放在 SdLog_Init 后面：它要用已经挂好的文件系统，
     *   卡没挂上时它自己会退回"不启用"，不会拖住别的功能
     * 影响什么：只建两个目录、读一个几十字节的文件，几十毫秒
     * 怎么验证：PC 连 5001 端口应收到 H 帧，读 g_up.cur_no / cur_off
     */
    Net_UpInit();

    /* 2026-11-27 加：设备表清零
     * 做什么：把"接入了谁"这张表清空，等 CAN 帧进来自然登记
     * 为什么放在网络初始化之后：它不依赖文件系统和网卡，只依赖 HAL_GetTick
     * 怎么验证：上电后界面显示"等待设备接入"，收到第一帧就该冒出卡片 */
    GwDev_Init();

    /* ★ 2026-11-29 加：ESP32 双 UART 链路初始化
     *
     * ★ 做了什么
     *   开 USART6/USART2 与 PC6/PC7/PA2/PA3，按 115200 起两路，清空统计。
     *
     * ★ 为什么必须排在 SystemClock_Config 之后
     *   Link_Init 内部走 HAL 开串口，HAL 拿调用那一刻的 PCLK 算 BRR；
     *   SystemInit 不配 PLL，若在 SystemClock_Config 之前调，会按 HSI 16 MHz 算，
     *   切到 168 MHz 后实际波特率变成 10.5 倍（168/16），串口必然收错。
     *
     * ★ 影响什么
     *   占 PC6/PC7/PA2/PA3 四个引脚与 USART2/USART6 两个外设，
     *   不碰 usart.c 里 USART1 的初始化，不改其它外设。
     *
     * ★ 怎么验证
     *   上电串口出现 [LINK] init ok, data=115200 ctrl=115200；
     *   TCP 发 LNK 回 baud=115200 err=OK。
     */
    (void)Link_Init();
    Iwdg_Init();

    /* ★ 2026-11-28 R1：先建互斥量，再建 gw_main 和 gw_sd 两个任务
     * 做什么：gw_main 跑原主循环，gw_sd 只做 SD 落盘，s_fs_lock 保护 FatFs
     * 为什么建在启动前：任务和锁只在启动时创建一次，运行期不再分配
     * 影响什么：内核堆多占 4 KB 任务栈加一个互斥量，余量还有约 7 KB
     * 怎么验证：TCP 发 RTOS，nt=3，sd 的剩余栈应大于 1024
     */
    s_fs_lock = xSemaphoreCreateMutex();
    if (s_fs_lock == NULL)
    {
        printf("[RTOS] mutex create FAIL\r\n");
        for (;;)
        {
        }
    }

    if ((xTaskCreate(Gw_MainTask, "gw_main", GW_MAIN_TASK_STACK_WORDS,
                     NULL, 3u, NULL) != pdPASS) ||
        (xTaskCreate(Gw_SdTask, "gw_sd", GW_SD_TASK_STACK_WORDS,
                     NULL, 4u, NULL) != pdPASS))
    {
        printf("[RTOS] task create FAIL\r\n");
        for (;;)
        {
        }
    }

    printf("[RTOS] start scheduler, heap=%u B, stacks=%u+%u B\r\n",
           (unsigned)configTOTAL_HEAP_SIZE,
           (unsigned)(GW_MAIN_TASK_STACK_WORDS * 4u),
           (unsigned)(GW_SD_TASK_STACK_WORDS * 4u));

    vTaskStartScheduler();

    /* 正常情况下不会到这里：连空闲任务都建不起来时调度器才会返回 */
    printf("[RTOS] scheduler returned, reset by watchdog\r\n");
    for (;;)
    {
    }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState      = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState  = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM      = 8;
    RCC_OscInitStruct.PLL.PLLN      = 336;
    RCC_OscInitStruct.PLL.PLLP      = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ      = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
