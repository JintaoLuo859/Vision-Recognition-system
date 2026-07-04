/**
 ******************************************************************************
 * @file    task_runner.h — Keil MDK 重构版
 * @brief   任务调度器（SysTick 倒计时 + bsp_buzzer + 协作式 Task_Run）
 *
 * 与 CubeIDE 版差异：
 *   - 移除 TIM2 相关接口（倒计时已迁移至 SysTick_Handler）
 *   - 移除蜂鸣器 GPIO 宏（使用 bsp_buzzer.h 的 PB0）
 *   - Task_Runner_Init 不再初始化定时器和蜂鸣器 GPIO
 *   - Task 1 实现真实串口收数 + LCD 显示逻辑
 ******************************************************************************
 */

#ifndef __TASK_RUNNER_H
#define __TASK_RUNNER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"

/* ---- 公共 API ---- */
void    Task_Runner_Init(void);
void    Task_Runner_Start(uint8_t task_id);
void    Task_Runner_Stop(void);
void    Task_Runner_UpdateDisplay(void);
uint8_t Task_Run(uint8_t task_id);

/* ---- 蜂鸣器（非阻塞委托） ---- */
void    Buzzer_ShortBeep(void);      /* → Buzzer_Set_Beep(200)        */
void    Buzzer_LongBeep(void);       /* → Buzzer_Set_Beep(2000)       */
void    Buzzer_VictoryBeep(void);    /* → Buzzer_Set_Beep(20000)      */
void    Buzzer_TaskBeep(uint8_t id); /* 1~3=短, 4~5=20s, 6~7=长      */

/* ---- 激光控制 (PE5) ---- */
void    Laser_On(void);              /* PE5=0, 激光开                  */
void    Laser_Off(void);             /* PE5=1, 激光关                  */

/* ---- 共享状态（中断访问） ---- */
extern volatile uint32_t g_task_time_left;  /* 剩余秒数             */
extern volatile uint8_t  g_task_running;    /* 1=倒计时中           */

#ifdef __cplusplus
}
#endif

#endif
