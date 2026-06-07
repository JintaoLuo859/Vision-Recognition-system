#ifndef __BSP_BUZZER_H
#define __BSP_BUZZER_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
// MaixVision 赛题一 — 蜂鸣器驱动（非阻塞架构）
//
// 硬件：
//   引脚：PB0，低电平触发（有源蜂鸣器）
//   限流：建议串接 1kΩ 电阻 + NPN 三极管驱动
//
// 使用流程：
//   1. Buzzer_Init()          — 初始化 GPIO + SysTick 1ms 时基
//   2. Buzzer_Set_Beep(ms)    — 业务逻辑中触发指定时长鸣叫
//   3. Buzzer_Process()       — main.c while(1) 中每循环调用一次
//
// 架构要点：
//   - 完全非阻塞：Buzzer_Process() 基于 g_ulSystemTick 自动关闭
//   - 可重触发：正在鸣叫时再次调用 Buzzer_Set_Beep 会刷新计时
//   - SysTick 1ms 时基自动初始化
//////////////////////////////////////////////////////////////////////////////////

/* ---- 蜂鸣器引脚定义 ---- */
#define BUZZER_PORT             GPIOB
#define BUZZER_PIN              GPIO_Pin_0                  // PB0, 低电平触发
#define BUZZER_CLK              RCC_AHB1Periph_GPIOB        // 与 LCD 背光 PB1 共用时钟

/* ---- 全局 SysTick 毫秒计数器（中断递增） ---- */
extern volatile uint32_t g_ulSystemTick;


/* ---- 蜂鸣器 API ---- */

void Buzzer_Init(void);
// 功能：初始化 GPIO（PB0 推挽输出，默认高电平=关闭）
//       并配置 SysTick 为 1ms 周期中断模式
// 注意：必须在 LCD_Init() 之后调用（LCD_Init 内部依赖 polling 模式 delay）

void Buzzer_On(void);
// 功能：立即打开蜂鸣器（PB0 输出低电平）

void Buzzer_Off(void);
// 功能：立即关闭蜂鸣器（PB0 输出高电平）

void Buzzer_Set_Beep(uint16_t time_ms);
// 功能：启动/刷新一次鸣叫
// 参数：time_ms — 鸣叫持续时间（毫秒），0 表示立即关闭
// 行为：若已在鸣叫中，则用新时间覆盖剩余时间

void Buzzer_Process(void);
// 功能：非阻塞倒计时处理，到达时间后自动关闭蜂鸣器
// 调用：每轮 main while(1) 循环调用一次，通常在 delay 之前


#endif
