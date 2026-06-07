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
static uint8_t  s_task_just_started = 0U;  /* 1 = 新一轮任务刚启动, Task_Run 可消费 */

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
    s_task_just_started  = 1U;                     /* notify Task_Run: fresh start */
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
         * 行为：
         *   持续轮询 g_vision_frame，识别到新数字后立即显示在 LCD 上。
         *   任务不会自动退出 — 必须由用户按 KEY_9 手动中止，
         *   或等待 45 秒超时。
         *
         * 去重：t1_last_digit 记录上次显示的数字，同值不重复刷新。
         * 每次重新进入任务一时，s_task_just_started 清空去重记录。
         */
        static uint8_t t1_last_digit = 0xFFU;

        /* 新一轮任务启动 → 重置去重状态，允许再次显示同一数字 */
        if (s_task_just_started)
        {
            s_task_just_started = 0U;
            t1_last_digit      = 0xFFU;
        }

        if (g_vision_frame.fresh)
        {
            uint8_t cmd   = g_vision_frame.cmd;
            uint8_t digit = g_vision_frame.data[0];
            g_vision_frame.fresh = 0;

            if (cmd == 0x01U && digit >= 1U && digit <= 8U && digit != t1_last_digit)
            {
                t1_last_digit = digit;

                /* 识别成功 → 短暂蜂鸣提示 */
                Buzzer_Set_Beep(200);

                /* 显示在 LCD 结果区域 */
                LCD_Fill(20, 120, 220, 200, BLACK);
                POINT_COLOR = GREEN;
                LCD_ShowString(20, 140, 200, 32, 16,
                               (uint8_t *)"Digit:");
                POINT_COLOR = RED;
                LCD_ShowNum(140, 140, digit, 1, 24);

                /* 底部提示 */
                POINT_COLOR = GRAY;
                LCD_ShowString(20, 220, 200, 32, 16,
                               (uint8_t *)"Press KEY_9 to exit");
                POINT_COLOR = WHITE;
            }
        }
        return TASK_RUNNING;   /* 持续等待手动退出 */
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
