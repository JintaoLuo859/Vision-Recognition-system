/**
 * MaixVision 赛题一 — 蜂鸣器驱动（非阻塞架构）
 *
 * 硬件：PB0, 低电平触发（有源蜂鸣器, NPN 三极管驱动）
 *
 * SysTick 时基：
 *   168MHz / 8 = 21MHz → 1ms = 21000 ticks → LOAD = 20999
 *   SysTick 中断每 1ms 触发一次，g_ulSystemTick 自增
 */

#include "bsp_buzzer.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_gpio.h"


/* ===================================================================
 * 全局 SysTick 毫秒计数器
 *
 * 由 SysTick_Handler (stm32f4xx_it.c) 每 1ms 递增一次。
 * 溢出周期：2^32 / 3600000 ≈ 1193 小时（约 49.7 天），远超出竞赛时长。
 * =================================================================== */
volatile uint32_t g_ulSystemTick = 0;


/* ===================================================================
 * 蜂鸣器内部状态
 * =================================================================== */
static uint32_t  s_beep_start_tick = 0;    // 启动时的 g_ulSystemTick 值
static uint32_t  s_beep_duration   = 0;    // 鸣叫时长（毫秒），0=关闭


/* ===================================================================
 * SysTick_TickInit — 将 SysTick 从 polling 模式切换为 1ms 中断模式
 *
 * 前置条件：delay_init() 已完成（SysTick 工作于 polling 模式）
 * 调用时机：Buzzer_Init() 内部调用，必须在所有 delay_ms() 调用之后
 *
 * 副作用：原有 delay_ms/delay_us 将不可用，后续延时请用 g_ulSystemTick
 * =================================================================== */
static void SysTick_TickInit(void)
{
    // 1. 先停掉原有的 polling 模式
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;

    // 2. 配置 1ms 周期：HCLK/8 = 21MHz, 21000 ticks = 1ms
    SysTick->LOAD = 21000 - 1;    // 24位寄存器，最大值 0xFFFFFF
    SysTick->VAL  = 0;            // 清空当前计数值

    // 3. 配置时钟源 = HCLK/8，使能中断 + 使能计数器
    SysTick->CTRL  = SysTick_CTRL_CLKSOURCE_Msk   // HCLK/8 = 21MHz
                   | SysTick_CTRL_TICKINT_Msk      // 使能中断
                   | SysTick_CTRL_ENABLE_Msk;       // 启动

    g_ulSystemTick = 0;           // 清零计数器
}


/* ===================================================================
 * Buzzer_Init — 初始化蜂鸣器 GPIO + SysTick 时基
 *
 * GPIO 配置：PB0, 推挽输出, 默认高电平（关闭蜂鸣器）
 *
 * 警告：此函数会重新配置 SysTick 为 1ms 中断模式，
 *       必须放在 LCD_Init() 之后、主循环之前调用。
 * =================================================================== */
void Buzzer_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* ---- GPIO 时钟使能 ---- */
    RCC_AHB1PeriphClockCmd(BUZZER_CLK, ENABLE);

    /* ---- PB0: 推挽输出, 默认高电平（蜂鸣器关闭） ---- */
    GPIO_InitStructure.GPIO_Pin   = BUZZER_PIN;           // PB0
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;        // 输出模式
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;        // 推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;     // 50MHz 翻转速率
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;         // 上拉（确保默认高电平）
    GPIO_Init(BUZZER_PORT, &GPIO_InitStructure);

    /* ---- 初始状态：关闭 ---- */
    Buzzer_Off();

    /* ---- 切换 SysTick 为 1ms 中断模式（替代 polling） ---- */
    SysTick_TickInit();
}


/* ===================================================================
 * Buzzer_On — 打开蜂鸣器（低电平有效）
 * =================================================================== */
void Buzzer_On(void)
{
    GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);  // PB0 → LOW, 蜂鸣器响
}


/* ===================================================================
 * Buzzer_Off — 关闭蜂鸣器（高电平）
 * =================================================================== */
void Buzzer_Off(void)
{
    GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);    // PB0 → HIGH, 蜂鸣器停
}


/* ===================================================================
 * Buzzer_Set_Beep — 启动一次指定时长的鸣叫（可重入）
 *
 * 参数 time_ms: 鸣叫时长（毫秒），0 = 立即关闭
 *
 * 若已在鸣叫中，本次调用会刷新剩余时间为新的 time_ms。
 * =================================================================== */
void Buzzer_Set_Beep(uint16_t time_ms)
{
    if (time_ms == 0)
    {
        // 立即关闭
        Buzzer_Off();
        s_beep_duration   = 0;
        s_beep_start_tick = 0;
    }
    else
    {
        // 启动/刷新鸣叫
        Buzzer_On();
        s_beep_start_tick = g_ulSystemTick;
        s_beep_duration   = time_ms;
    }
}


/* ===================================================================
 * Buzzer_Process — 非阻塞倒计时处理
 *
 * 每轮主循环调用一次。若 s_beep_duration > 0 且已超时，
 * 则自动关闭蜂鸣器。
 *
 * 耗时：O(1)，仅两次比较和一次 GPIO 操作。
 * =================================================================== */
void Buzzer_Process(void)
{
    if (s_beep_duration == 0)
    {
        return;     // 未在鸣叫，快速返回
    }

    // 检查是否超时
    if ((g_ulSystemTick - s_beep_start_tick) >= s_beep_duration)
    {
        Buzzer_Off();
        s_beep_duration   = 0;
        s_beep_start_tick = 0;
    }
}
