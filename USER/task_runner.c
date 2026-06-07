/**
 ******************************************************************************
 * @file    task_runner.c — Keil MDK 重构版
 * @brief   任务调度器：SysTick 倒计时 + bsp_buzzer 非阻塞蜂鸣 + 协作式 Task_Run
 *
 * ==== 与 CubeIDE 版的关键差异 ====
 *   1. 彻底移除 TIM2 — 1Hz 倒计时迁移至 SysTick_Handler (stm32f4xx_it.c)
 *   2. 蜂鸣器不再使用 PE0 + delay_ms 阻塞，改用 bsp_buzzer.h 的非阻塞接口
 *   3. Task_Runner_Init 不再涉及任何硬件寄存器
 *   4. Task 1 写入真实逻辑：轮询 g_vision_frame 显示数字识别结果
 ******************************************************************************
 */

#include "task_runner.h"
#include "config.h"
#include "lcd.h"
#include "usart.h"           /* g_vision_frame                         */
#include "bsp_buzzer.h"       /* Buzzer_Set_Beep, Buzzer_Process        */
#include <stdio.h>

/* ========================== 共享状态 ========================== */
volatile uint32_t g_task_time_left = 0U;
volatile uint8_t  g_task_running   = 0U;

/* ========================== 内部状态 ========================== */
static uint32_t s_last_displayed_sec;
static uint8_t  s_current_task_id;

/* ========================== 初始化 ========================== */

void Task_Runner_Init(void)
{
    g_task_time_left     = 0U;
    g_task_running       = 0U;
    s_last_displayed_sec = 0xFFFFFFFFU;
    s_current_task_id    = 0U;
}

/* ========================== 启动 / 停止 ========================== */

void Task_Runner_Start(uint8_t task_id)
{
    s_current_task_id    = task_id;
    g_task_time_left     = TASK_TIMEOUT_SEC;
    s_last_displayed_sec = TASK_TIMEOUT_SEC + 1U;  /* force first redraw */
    g_task_running       = 1U;
}

void Task_Runner_Stop(void)
{
    g_task_running   = 0U;
    g_task_time_left = 0U;
    s_current_task_id = 0U;
}

/* ========================== 倒计时显示 ========================== */

void Task_Runner_UpdateDisplay(void)
{
    uint32_t sec = g_task_time_left;

    if (sec != s_last_displayed_sec)
    {
        char buf[8];
        uint16_t saved_point = POINT_COLOR;
        uint16_t saved_back  = BACK_COLOR;

        LCD_Fill(TIMER_DISPLAY_X, TIMER_DISPLAY_Y,
                 (uint16_t)(TIMER_DISPLAY_X + 48U),
                 (uint16_t)(TIMER_DISPLAY_Y + 20U), BACK_COLOR);

        POINT_COLOR = (sec <= 10U) ? RED : WHITE;
        sprintf(buf, "%02lu", (unsigned long)sec);
        LCD_ShowString(TIMER_DISPLAY_X, TIMER_DISPLAY_Y,
                       50U, 16U, 16U, (uint8_t *)buf);

        POINT_COLOR = saved_point;
        BACK_COLOR  = saved_back;
        s_last_displayed_sec = sec;
    }
}

/* ========================== 蜂鸣器（非阻塞委托给 bsp_buzzer） ========================== */

void Buzzer_ShortBeep(void) { Buzzer_Set_Beep(200);  }   /* 短鸣 200ms  */
void Buzzer_LongBeep(void)  { Buzzer_Set_Beep(2000); }   /* 长鸣 2s     */

void Buzzer_TaskBeep(uint8_t task_id)
{
    if (task_id >= 1U && task_id <= 3U)      Buzzer_ShortBeep();
    else if (task_id >= 4U && task_id <= 7U) Buzzer_LongBeep();
}

/* ===================================================================
 * Task_Run — 协作式任务执行
 *
 * Task 1 (数字识别)：真实逻辑 — 轮询 g_vision_frame 收数 + LCD 显示
 * Task 2~7：占位空壳，返回 TASK_RUNNING
 * =================================================================== */

uint8_t Task_Run(uint8_t task_id)
{
    switch (task_id)
    {

    /* ---- Task 1: 数字识别 (AI via MaixCAM) ---- */
    case 1U:
    {
        /*
         * 子状态机（static 变量在任务生命周期内保持）：
         *   0 = 等待 MaixCAM 数字识别结果
         *   1 = 显示结果 → 返回 SUCCESS
         *
         * g_vision_frame 由 USART1 中断填充（usart.c），
         * CMD=0x01 时 data[0]=真实数字 1~8。
         */
        static uint8_t t1_step = 0U;
        static uint8_t t1_last_digit = 0xFFU;

        switch (t1_step)
        {
        case 0U:   /* 等待有效帧 */
            if (g_vision_frame.fresh)
            {
                uint8_t cmd   = g_vision_frame.cmd;
                uint8_t digit = g_vision_frame.data[0];
                g_vision_frame.fresh = 0;

                if (cmd == 0x01U && digit >= 1U && digit <= 8U && digit != t1_last_digit)
                {
                    t1_last_digit = digit;

                    /* 显示在 LCD 结果区域 */
                    LCD_Fill(20, 120, 220, 200, BLACK);
                    POINT_COLOR = GREEN;
                    LCD_ShowString(20, 140, 200, 32, 16,
                                   (uint8_t *)"Digit:");
                    POINT_COLOR = RED;
                    LCD_ShowNum(140, 140, digit, 1, 24);

                    t1_step = 1U;
                }
            }
            return TASK_RUNNING;

        case 1U:   /* 显示完成 */
            t1_step = 0U;
            t1_last_digit = 0xFFU;
            return TASK_SUCCESS;

        default:
            t1_step = 0U;
            return TASK_RUNNING;
        }
    }

    /* ---- Task 2~7: 模拟占位（后续扩展） ---- */
    case 2U:
    case 3U:
    case 4U:
    case 5U:
    case 6U:
    case 7U:
    default:
        return TASK_RUNNING;   /* 空壳，等待用户 KEY_9 中止或超时退出 */
    }
}
