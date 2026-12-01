/**
  ******************************************************************************
  * @file    lv_port.c
  * @brief   LVGL 移植层：ST7789 显示 + EC11 编码器输入
  ******************************************************************************
  * ★ 显示怎么接
  * · LVGL 把屏幕切成若干条带渲染，每条渲染完调一次 flush_cb
  * · flush_cb 里用 LCD_SetAddress 定窗口，再用 LCD_WriteBuff 整块发出去
  * · 底层驱动在 LCD_WriteBuff 里把 SPI 切成 16 位模式，正好是 RGB565 大端序，
  *   所以不需要额外做字节交换
  *
  * ★ 缓冲为什么用 40 行
  * · 240 x 40 x 2 字节 = 19.2 KB，占 SRAM 的 10%
  * · 条带太短 → flush 次数多，SPI 启动开销占比高
  * · 条带太长 → 单次刷新阻塞时间变长，界面响应变钝
  *
  * ★ 编码器怎么接
  * · TIM4 编码器模式 TI12 四倍频，PB6/PB7
  * · 一格 = 4 个计数，换算成 1 个档位交给 LVGL 的 enc_diff
  *
  * ★ 怎么验证
  * · 屏幕出现 LVGL 画的控件
  * · 转旋钮能切换焦点高亮
  ******************************************************************************
  */

#include "lv_port.h"
#include "lcd_spi_154.h"
#include "stm32f4xx_hal.h"

/* ★ 这个函数在 lcd_spi_154.c 里实现了，但没写进头文件
 * · 不声明的话编译器按隐式声明处理，参数和返回值都对不上
 * · 这里补一个 extern，避免改驱动头文件
 */
extern void LCD_WriteBuff(uint16_t *DataBuff, uint16_t DataSize);

/* ★ 显示缓冲：单缓冲 40 条带
 * · 双缓冲能进一步提速，但要多占 19.2 KB，第一版先不上
 */
#define DISP_HOR_RES     240
#define DISP_VER_RES     240
#define DISP_BUF_LINES   40

/* ★ 按键接在哪个脚，只改这三行
 *  · 当前配成 PE2，和 PA15（JTDI）、PB13（原 W5500 SPI2 时钟）都无关
 *  · 端口必须和时钟宏一起改，GPIOA 配成 GPIOB 是配不通的
 *  · 绝不能接 PB5，那是 LCD 的数据线，接上去屏幕立刻全黑
 *  · 也不能接 PB6/PB7，那是编码器的 A/B 相，接了会互相干扰
 */
#define ENC_KEY_PORT    GPIOE
#define ENC_KEY_PIN     GPIO_PIN_2
#define ENC_KEY_CLK()   __HAL_RCC_GPIOE_CLK_ENABLE()

static lv_disp_draw_buf_t s_draw_buf;
static lv_color_t        s_buf1[DISP_HOR_RES * DISP_BUF_LINES];

/* ★ 编码器硬件 */
static TIM_HandleTypeDef s_htim4;
static int32_t           s_enc_last  = 0;
static int32_t           s_enc_accum = 0;
static uint32_t          s_enc_tick  = 0;

/* ★ 编码器噪声闸门的两个观测量，给 RTOS 命令读
 *
 * 做什么：g_enc_noise 记闸门关掉了几次，g_enc_peak 记见过最大的原始增量。
 *
 * 为什么：旋钮接触不良时芯片不会崩、也不会报错，只会悄悄变慢。
 * 有了这两个数，就能在整机卡死之前看出「这个旋钮开始出问题」。
 *
 * 影响什么：只写不读，两个 uint32 占 8 字节 RAM，不参与控制逻辑。
 *
 * 怎么验证：正常转动时 g_enc_noise 恒为 0；把 PB6 悬空再转，它开始涨。
 */
volatile uint32_t g_enc_noise = 0u;
volatile uint32_t g_enc_peak  = 0u;

/* ★ 刷新回调
 * · 这里是同步阻塞发送，一帧最多 19.2 KB / (21 MHz / 16) ≈ 14.6 ms
 * · 后面要提性能的话可以改成 SPI DMA，这里是第一版先跑通
 */
static void disp_flush(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_p)
{
    uint16_t w = (uint16_t)(area->x2 - area->x1 + 1);
    uint16_t h = (uint16_t)(area->y2 - area->y1 + 1);

    LCD_SetAddress((uint16_t)area->x1, (uint16_t)area->y1,
                   (uint16_t)area->x2, (uint16_t)area->y2);
    LCD_WriteBuff((uint16_t *)color_p, (uint16_t)(w * h));

    lv_disp_flush_ready(drv);
}

/* ★ 按键消抖
 * 做什么：连续 10 毫秒读数一致，才承认按键状态真的变了
 * 为什么：EC11 的按键是机械触点，按下和松开都会弹跳 5 到 10 毫秒，
 *         不去抖的话按一次会被 LVGL 当成按了好几次
 * 影响什么：最多多 10 毫秒响应延迟，短按不会显得拖沓
 * 怎么验证：按一次，屏幕上的计数只加 1
 */
static uint8_t Enc_KeyStable(void)
{
    static uint8_t  s_stable = 0u;
    static uint8_t  s_cand   = 0u;
    static uint32_t s_tick   = 0u;

    uint8_t raw = (HAL_GPIO_ReadPin(ENC_KEY_PORT, ENC_KEY_PIN) == GPIO_PIN_RESET)
                  ? 1u : 0u;

    if (raw != s_cand)
    {
        s_cand = raw;
        s_tick = HAL_GetTick();
    }
    else if ((HAL_GetTick() - s_tick) >= 10u)
    {
        s_stable = s_cand;
    }

    return s_stable;
}

/* ★ 读一次 TIM4，换算成档位，带噪声闸门
 *
 * 做什么
 *   取计数器差值，判它是不是人类转得出来的量，是就累加进档位。
 *
 * 为什么
 *   EC11 掉电或接触不良时 PB6/PB7 会悬空抖动，TIM4 的编码器模式是
 *   四倍频计数，会把抖动当成旋转，一次读能算出几千个计数。原代码
 *   直接把这个数交给 LVGL，于是每帧要执行上千次焦点切换加重画，
 *   主循环从 287 圈每秒掉到 60，看门狗四秒咬一次。
 *   （2026-11-29 实测：卡死时 CPU 停在 lv_obj_set_state，
 *     R12 指向字模查找函数，说明正在批量重画文字。）
 *
 * 影响什么
 *   正常转动完全不受影响：上限是每毫秒两个计数，等于每秒五百格，
 *   而人手最快每秒也就两百格左右。真出现噪声时手感变成「转不动」，
 *   但界面不会卡死，主循环也不会被拖慢。
 *
 * 怎么验证
 *   RTOS 回包里的 enoise 正常恒为 0，emax 是个位或十位数。
 *   把 PB6 从板上拔掉再转旋钮，enoise 开始涨、emax 变成几千，
 *   同时 lmax 不变大，说明闸门挡住了。
 */
static int16_t enc_read_steps(void)
{
    int32_t  now    = (int32_t)(int16_t)__HAL_TIM_GET_COUNTER(&s_htim4);
    int32_t  delta  = now - s_enc_last;
    uint32_t now_ms = HAL_GetTick();
    uint32_t dt_ms  = now_ms - s_enc_tick;
    int32_t  limit;
    int32_t  steps;

    s_enc_last = now;
    s_enc_tick = now_ms;

    if (dt_ms == 0u)
    {
        dt_ms = 1u;
    }

    /* 上限随两次读的间隔伸缩。间隔越长本来就应该允许越多计数，
     * 否则主循环一忙，正常转动也会被误判成噪声丢掉。
     * 16 是短间隔的下限，512 是长间隔的上限，防止很久不读时闸门失效。 */
    limit = (int32_t)(dt_ms * 2u);
    if (limit < 16)
    {
        limit = 16;
    }
    if (limit > 512)
    {
        limit = 512;
    }

    if ((delta > limit) || (delta < -limit))
    {
        /* 计数器是 16 位的，两个值都在正负 32767 内，取绝对值不会溢出 */
        uint32_t mag = (uint32_t)((delta < 0) ? -delta : delta);

        if (mag > g_enc_peak)
        {
            g_enc_peak = mag;
        }
        g_enc_noise++;
        delta = 0;
    }

    s_enc_accum += delta;

    /* 一格四个计数；整数除法对负数也是向零取整，零头留着下次 */
    steps = (int16_t)(s_enc_accum / 4);
    s_enc_accum -= (int32_t)steps * 4;

    return steps;
}

/* ★ 编码器读取回调
 * · LVGL 每次刷新时来问"转了多少"，换算逻辑全在 enc_read_steps 里
 * · 按键当前接 PE2，按下读到低电平
 * · 这一行以前写死成 RELEASED，所以旋钮能转但按下去没反应，
 *   结果就是 LVGL 永远进不了菜单，只能来回切焦点
 */
static void encoder_read(lv_indev_drv_t *drv, lv_indev_data_t *data)
{
    (void)drv;

    data->enc_diff = enc_read_steps();
    data->state    = (Enc_KeyStable() != 0u) ? LV_INDEV_STATE_PRESSED
                                             : LV_INDEV_STATE_RELEASED;
}

/* ★ 编码器自带的按键：PA15
 *  · 模块丝印 KEY，按键另一端接 GND，按下读到低电平
 *  · 必须开内部上拉，否则松开时引脚悬空，读数会乱跳
 *  · PA15 是 JTDI，本工程用 SWD 烧录只占 PA13/PA14，两者不冲突
 */
static void encoder_key_hw_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    ENC_KEY_CLK();

    gpio.Pin   = ENC_KEY_PIN;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(ENC_KEY_PORT, &gpio);
}

/* ★ 编码器硬件初始化：TIM4 编码器模式 TI12
 * · PB6 = CH1、PB7 = CH2，AF2
 * · 上拉必须开：EC11 是机械触点，松开时靠上拉给出确定电平
 * · 输入滤波开到最强档 0x0F（按 fDTS/32 连续采八次一致才认边沿）。
 *   机械触点每次闭合都有几十微秒抖动，滤波关掉就全靠软件兜，
 *   而软件看到的只是四倍频之后的计数，分不清抖动和真转动
 */
static void encoder_hw_init(void)
{
    GPIO_InitTypeDef        gpio = {0};
    TIM_Encoder_InitTypeDef enc  = {0};

    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &gpio);

    s_htim4.Instance               = TIM4;
    s_htim4.Init.Prescaler         = 0u;
    s_htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim4.Init.Period            = 0xFFFFu;
    s_htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    enc.EncoderMode  = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity  = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter    = 0x0Fu;
    enc.IC2Polarity  = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter    = 0x0Fu;

    if (HAL_TIM_Encoder_Init(&s_htim4, &enc) != HAL_OK)
    {
        return;
    }

    HAL_TIM_Encoder_Start(&s_htim4, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(&s_htim4, 0u);
    s_enc_last  = 0;
    s_enc_accum = 0;
    s_enc_tick  = HAL_GetTick();
}

void lv_port_init(void)
{
    static lv_disp_drv_t  disp_drv;
    static lv_indev_drv_t indev_drv;

    lv_init();

    /* ---- 显示 ---- */
    lv_disp_draw_buf_init(&s_draw_buf, s_buf1, NULL,
                          DISP_HOR_RES * DISP_BUF_LINES);

    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res  = DISP_HOR_RES;
    disp_drv.ver_res  = DISP_VER_RES;
    disp_drv.flush_cb = disp_flush;
    disp_drv.draw_buf = &s_draw_buf;
    (void)lv_disp_drv_register(&disp_drv);

    /* ---- 输入 ---- */
    encoder_key_hw_init();
    encoder_hw_init();

    lv_indev_drv_init(&indev_drv);
    indev_drv.type    = LV_INDEV_TYPE_ENCODER;
    indev_drv.read_cb = encoder_read;
    (void)lv_indev_drv_register(&indev_drv);
}

/* ★ 取走本轮的旋转增量，单位挡位
 * · 和 LVGL 的回调共用 enc_read_steps，闸门和累加器都只有一份
 * · 注意：和编码器回调同时用会把同一段计数分给两个消费者，
 *   真要用得二选一，现在没有调用者
 */
int16_t lv_port_encoder_take(void)
{
    return enc_read_steps();
}
