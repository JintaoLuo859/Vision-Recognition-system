/**
 ******************************************************************************
 * @file    task_runner.c — Keil MDK 重构版 v2
 * @brief   任务调度器：SysTick 倒计时 + bsp_buzzer + 协作式 Task_Run
 *
 * v2 新增：
 *   - TaskContext 结构体，统一管理各任务子步骤 (step)
 *   - USART1_SendBinaryFrame() 通用二进制帧发送（usart.c，所有任务复用）
 *   - task_flush_rx()    清空串口接收缓存（防历史残留）
 *   - Task 1 改为两步状态机：step0 发送唤醒指令 → step1 等待识别结果
 ******************************************************************************
 */

#include "task_runner.h"
#include "config.h"
#include "lcd.h"
#include "led.h"             /* LED0                                   */
#include "usart.h"           /* g_vision_frame, USART1 寄存器           */
#include "bsp_buzzer.h"       /* Buzzer_Set_Beep, Buzzer_Process        */
#include <stdio.h>

/* ========================== 共享状态 ========================== */
volatile uint32_t g_task_time_left = 0U;
volatile uint8_t  g_task_running   = 0U;

/* ========================== 内部状态 ========================== */
static uint32_t s_last_displayed_sec;
static uint8_t  s_current_task_id;
static uint8_t  s_task_just_started = 0U;

/*
 * 协作式任务上下文。
 * 后续扩展任务 2~7 时，可在此结构体中追加各任务专属子状态变量。
 */
typedef struct {
    uint8_t step;       /* 当前子步骤编号，Task_Runner_Start 时归零 */
} TaskContext;

static TaskContext s_task_ctx;


/* ===================================================================
 * task_flush_rx — 清空串口接收缓存（防止读到旧任务的残留数据）
 *
 * 操作：
 *   1. 清除 g_vision_frame.fresh 标志
 *   2. 反复读取 USART1->DR 直到 RXNE 标志清零
 * =================================================================== */
static void task_flush_rx(void)
{
    g_vision_frame.fresh = 0;
    while (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
    {
        (void)USART_ReceiveData(USART1);
    }
}


/* ========================== 初始化 ========================== */

void Task_Runner_Init(void)
{
    g_task_time_left     = 0U;
    g_task_running       = 0U;
    s_last_displayed_sec = 0xFFFFFFFFU;
    s_current_task_id    = 0U;
    s_task_ctx.step      = 0U;
}


/* ========================== 启动 / 停止 ========================== */

void Task_Runner_Start(uint8_t task_id)
{
    s_current_task_id    = task_id;
    g_task_time_left     = TASK_TIMEOUT_SEC;
    s_last_displayed_sec = TASK_TIMEOUT_SEC + 1U;
    g_task_running       = 1U;
    s_task_just_started  = 1U;

    /* 重置协作式子状态机 */
    s_task_ctx.step      = 0U;
}

void Task_Runner_Stop(void)
{
    g_task_running      = 0U;
    g_task_time_left    = 0U;
    s_current_task_id   = 0U;
    s_task_ctx.step     = 0U;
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

void Buzzer_ShortBeep(void) { Buzzer_Set_Beep(200);  }
void Buzzer_LongBeep(void)  { Buzzer_Set_Beep(2000); }

void Buzzer_TaskBeep(uint8_t task_id)
{
    if (task_id >= 1U && task_id <= 3U)      Buzzer_ShortBeep();
    else if (task_id >= 4U && task_id <= 7U) Buzzer_LongBeep();
}


/* ===================================================================
 * Task_Run — 协作式任务执行
 *
 * 模式（所有任务通用）：
 *   step 0  →  发送唤醒帧 + 清空 RX → step 1 → return TASK_RUNNING
 *   step 1  →  执行任务逻辑，等待 KEY_9 或超时退出
 * =================================================================== */

uint8_t Task_Run(uint8_t task_id)
{
    switch (task_id)
    {

    /* ================================================================
     * Task 1: 数字识别 (AI via MaixCAM)
     *
     * step 0: 发送唤醒指令 (CMD=0x01, data=全零)，清空串口接收缓存
     * step 1: 轮询 g_vision_frame，识别到数字后 LCD 显示 + 蜂鸣
     *          持续等待 KEY_9 手动中止或 45s 超时
     * ================================================================ */
    case 1U:
    {
        static uint8_t t1_last_digit = 0xFFU;

        /* ---- step 0: 循环发送唤醒帧，确保 MaixCAM 收到 ---- */
        if (s_task_ctx.step == 0U)
        {
            static uint32_t t1_send_tick  = 0U;    /* 0=首帧立即发送           */
            static uint8_t  t1_send_count = 0U;
            static uint8_t  t1_inited     = 0U;    /* 防止每轮重复初始化        */

            /* 一次性初始化（仅执行一次，不重置计时器） */
            if (t1_inited == 0U)
            {
                t1_inited = 1U;
                task_flush_rx();
                t1_last_digit = 0xFFU;
                LCD_Fill(0, 270, 239, 310, BLACK);
                POINT_COLOR = YELLOW;
                LCD_ShowString(5, 272, 230, 32, 16,
                               (uint8_t *)"T1: sending wakeup...");
                POINT_COLOR = WHITE;
            }

            /* 每 100ms 发送一帧（首帧 t1_send_tick=0 立即触发） */
            if ((g_ulSystemTick - t1_send_tick) >= 100U)
            {
                uint8_t frame[10] = {
                    0x55, 0xAA, 0x01,
                    0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x0A
                };

                t1_send_count++;
                {
                    char dbuf[24];
                    sprintf(dbuf, "sent %d/5", t1_send_count);
                    LCD_Fill(5, 280, 120, 300, BLACK);
                    POINT_COLOR = CYAN;
                    LCD_ShowString(5, 280, 120, 16, 16, (uint8_t *)dbuf);
                    POINT_COLOR = WHITE;
                }

                USART1_SendBinaryFrame(frame, 10);

                t1_send_tick = g_ulSystemTick;

                if (t1_send_count >= 5U)       /* 可靠链路，5帧(0.5秒)足够 */
                {
                    t1_send_count = 0U;
                    t1_inited     = 0U;              /* 重置供下次任务使用       */
                    s_task_ctx.step = 1U;
                    LCD_Fill(0, 270, 239, 310, BLACK);
                    POINT_COLOR = GREEN;
                    LCD_ShowString(5, 272, 230, 32, 16,
                                   (uint8_t *)"T1: waiting for RX...");
                    POINT_COLOR = WHITE;
                }
            }
            return TASK_RUNNING;
        }

        /* ---- step 1: 等待/处理数字识别结果 ---- */
        /*
         * 去重：t1_last_digit 记录上次显示的数字，同值不重复刷新。
         * s_task_just_started 作为二次启动时的补充重置保障。
         */
        if (s_task_just_started)
        {
            s_task_just_started = 0U;
            t1_last_digit       = 0xFFU;
        }

        if (g_vision_frame.fresh)
        {
            uint8_t cmd   = g_vision_frame.cmd;
            uint8_t digit = g_vision_frame.data[0];
            g_vision_frame.fresh = 0;

            if (cmd == 0x01U && digit >= 1U && digit <= 8U &&
                digit != t1_last_digit)
            {
                t1_last_digit = digit;

                /* 识别成功 → 蜂鸣提示 */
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
        return TASK_RUNNING;
    }


    /* ================================================================
     * Task 2: 形状与颜色识别 (AI via MaixCAM)
     *
     * step 0: 发送唤醒指令 (CMD=0x02)，清空串口接收缓存
     * step 1: 轮询 g_vision_frame，提取 Color + Shape 并 LCD 显示
     *          持续等待 KEY_9 手动中止或 45s 超时
     * ================================================================ */
    case 2U:
    {
        /* ---- step 0: 循环发送唤醒帧 ---- */
        if (s_task_ctx.step == 0U)
        {
            static uint32_t t2_send_tick  = 0U;
            static uint8_t  t2_send_count = 0U;
            static uint8_t  t2_inited     = 0U;

            if (t2_inited == 0U)
            {
                t2_inited = 1U;
                task_flush_rx();
                LCD_Fill(0, 270, 239, 310, BLACK);
                POINT_COLOR = YELLOW;
                LCD_ShowString(5, 272, 230, 32, 16,
                               (uint8_t *)"T2: sending wakeup...");
                POINT_COLOR = WHITE;
            }

            if ((g_ulSystemTick - t2_send_tick) >= 100U)
            {
                uint8_t frame[10] = {
                    0x55, 0xAA, 0x02,
                    0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x0A
                };

                t2_send_count++;
                {
                    char dbuf[24];
                    sprintf(dbuf, "sent %d/5", t2_send_count);
                    LCD_Fill(5, 280, 120, 300, BLACK);
                    POINT_COLOR = CYAN;
                    LCD_ShowString(5, 280, 120, 16, 16, (uint8_t *)dbuf);
                    POINT_COLOR = WHITE;
                }

                USART1_SendBinaryFrame(frame, 10);

                t2_send_tick = g_ulSystemTick;

                if (t2_send_count >= 5U)       /* 可靠链路，5帧(0.5秒)足够 */
                {
                    t2_send_count  = 0U;
                    t2_inited      = 0U;
                    s_task_ctx.step = 1U;
                    LCD_Fill(0, 270, 239, 310, BLACK);
                    POINT_COLOR = GREEN;
                    LCD_ShowString(5, 272, 230, 32, 16,
                                   (uint8_t *)"T2: waiting for RX...");
                    POINT_COLOR = WHITE;
                }
            }
            return TASK_RUNNING;
        }

        /* ---- step 1: 等待/处理形状颜色识别结果 ---- */
        {
            static uint8_t t2_last_cs = 0xFFU;  /* 去重: 上次显示的 color|shape */

            /* 颜色/形状字符串映射表 */
            static const char *color_names[] = {
                "None", "RED", "GREEN", "BLUE", "YELLOW"
            };
            static const char *shape_names[] = {
                "None", "CIRCLE", "TRIANGLE", "SQUARE"
            };

            /* 重新进入任务时重置去重 */
            if (s_task_just_started)
            {
                s_task_just_started = 0U;
                t2_last_cs = 0xFFU;
            }

            if (g_vision_frame.fresh)
            {
                uint8_t cmd   = g_vision_frame.cmd;
                uint8_t color = g_vision_frame.data[1];   /* [4] = Color  */
                uint8_t shape = g_vision_frame.data[2];   /* [5] = Shape  */
                g_vision_frame.fresh = 0;

                /* 校验：CMD 匹配 且 颜色/形状均有效 */
                if (cmd == 0x02U && color >= 1U && color <= 4U &&
                    shape >= 1U && shape <= 3U)
                {
                    uint8_t cur_cs = (uint8_t)((color << 4) | shape);

                    /* 只有颜色或形状变化时才蜂鸣（去重） */
                    if (cur_cs != t2_last_cs)
                    {
                        t2_last_cs = cur_cs;
                        Buzzer_Set_Beep(200);
                    }

                    /* 清空结果显示区域 */
                    LCD_Fill(20, 80, 220, 180, BLACK);

                    /* 显示颜色 */
                    POINT_COLOR = CYAN;
                    {
                        char buf[32];
                        sprintf(buf, "Color : %s", color_names[color]);
                        LCD_ShowString(20, 100, 200, 32, 16,
                                       (uint8_t *)buf);
                    }

                    /* 显示形状 */
                    POINT_COLOR = YELLOW;
                    {
                        char buf[32];
                        sprintf(buf, "Shape : %s", shape_names[shape]);
                        LCD_ShowString(20, 130, 200, 32, 16,
                                       (uint8_t *)buf);
                    }

                    /* 底部提示 */
                    POINT_COLOR = GRAY;
                    LCD_ShowString(20, 220, 200, 32, 16,
                                   (uint8_t *)"Press KEY_9 to exit");
                    POINT_COLOR = WHITE;
                }
            }
        }
        return TASK_RUNNING;
    }


    /* ---- Task 3~7: 模拟占位（后续扩展） ---- */
    case 3U:
    case 4U:
    case 5U:
    case 6U:
    case 7U:
    default:
        return TASK_RUNNING;
    }
}
