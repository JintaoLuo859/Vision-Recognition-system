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
#include "yaw_pitch.h"          /* 步进电机云台控制                       */
#include <stdio.h>
#include <stdlib.h>            /* abs()                                  */

/* Task 4 闭环追踪 — 双区变参 (Gain Scheduling) */
#define T4_DEADZONE_INNER      5    /* 进场严格阈值 (触发锁定)               */
#define T4_DEADZONE_TOLERANCE  15   /* 退场宽容阈值 (防视觉抖动清零)          */
#define T4_SLOWZONE_OUTER      20   /* 减速微调区 (±20像素)                  */
#define T4_KP_NORMAL_X     0.02f    /* X外环 Kp                              */
#define T4_KP_NORMAL_Y    -0.02f    /* Y外环 Kp (反向)                       */
#define T4_KP_FINE_X       0.01f   /* X内环 Kp                              */
#define T4_KP_FINE_Y      -0.01f   /* Y内环 Kp (反向)                       */
#define T4_MAX_DELTA_DEG   1.0f     /* 每帧最大修正角度                      */
#define T4_MIN_DELTA_DEG   0.1f     /* 强制最小步长 (抗整数截断死锁)          */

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
 * =================================================================== */
static void task_flush_rx(void)
{
    g_vision_frame.fresh = 0;
    while (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET)
    {
        (void)USART_ReceiveData(USART1);
    }
}


/*
 * 颜色/形状 ID → 字模索引 映射表
 *
 * Color: 1(红)→0, 2(绿)→1, 3(蓝)→5, 4(黄)→3
 * Shape: 1(圆)→6, 2(角)→2, 3(方)→4
 */
static const uint8_t t2_color_idx[5] = {0xFFU, 0U, 1U, 5U, 3U};  /* [color_id] */
static const uint8_t t2_shape_idx[4] = {0xFFU, 6U, 2U, 4U};       /* [shape_id] */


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
    /* Task 4 退出时急停步进电机 */
    if (s_current_task_id == 4U)
    {
        YawPitch_EmergencyStop();
    }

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

                    /* 清空结果显示区域并绘制汉字 */
                    LCD_Fill(20, 80, 220, 180, BLACK);

                    POINT_COLOR = CYAN;
                    LCD_ShowTask2Chinese(30, 110, t2_color_idx[color]);
                    LCD_ShowTask2Chinese(30 + 16, 110, t2_shape_idx[shape]);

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


    /* ================================================================
     * Task 3: 多数字 + 多图形识别
     * ================================================================ */
    case 3U:
    {
        /* ---- step 0: 发送唤醒帧 ---- */
        if (s_task_ctx.step == 0U)
        {
            static uint32_t t3_send_tick  = 0U;
            static uint8_t  t3_send_count = 0U;
            static uint8_t  t3_inited     = 0U;

            if (t3_inited == 0U)
            {
                t3_inited = 1U;
                task_flush_rx();
                LCD_Fill(0, 270, 239, 310, BLACK);
                POINT_COLOR = YELLOW;
                LCD_ShowString(5, 272, 230, 32, 16,
                               (uint8_t *)"T3: sending wakeup...");
                POINT_COLOR = WHITE;
            }

            if ((g_ulSystemTick - t3_send_tick) >= 100U)
            {
                uint8_t frame[10] = {
                    0x55, 0xAA, 0x03,
                    0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x0A
                };

                t3_send_count++;
                {
                    char dbuf[24];
                    sprintf(dbuf, "sent %d/5", t3_send_count);
                    LCD_Fill(5, 280, 120, 300, BLACK);
                    POINT_COLOR = CYAN;
                    LCD_ShowString(5, 280, 120, 16, 16, (uint8_t *)dbuf);
                    POINT_COLOR = WHITE;
                }

                USART1_SendBinaryFrame(frame, 10);

                t3_send_tick = g_ulSystemTick;

                if (t3_send_count >= 5U)
                {
                    t3_send_count  = 0U;
                    t3_inited      = 0U;
                    s_task_ctx.step = 1U;
                    LCD_Fill(0, 270, 239, 310, BLACK);
                    POINT_COLOR = GREEN;
                    LCD_ShowString(5, 272, 230, 32, 16,
                                   (uint8_t *)"T3: waiting for RX...");
                    POINT_COLOR = WHITE;
                }
            }
            return TASK_RUNNING;
        }

        /* ---- step 1: 解析 16 字节帧 + LCD 显示 ---- */
        {
            static uint8_t t3_last_data[11] = {0U}; /* 去重：上次显示的载荷    */
            static uint8_t t3_data_diff   = 1U;     /* 首次强制刷屏+蜂鸣        */
            /* 颜色 ID → 字模索引: 1(红)→0, 2(绿)→1, 3(蓝)→5, 4(黄)→3 */
            static const uint8_t color_font_map[5] = {0xFFU, 0U, 1U, 5U, 3U};

            /* 重新进入任务时重置去重 */
            if (s_task_just_started)
            {
                s_task_just_started = 0U;
                t3_data_diff = 1U;
            }

            if (g_vision_frame.fresh)
            {
                uint8_t cmd = g_vision_frame.cmd;
                uint8_t *p = g_vision_frame.data;   /* p[0..10] */
                g_vision_frame.fresh = 0;

                if (cmd == 0x03U && p[0] >= 1U)    /* scan 或 LOCK 均可显示 */
                {
                    uint8_t  nums[6], colors[6];
                    uint8_t  digit_cnt, i, c_idx;
                    uint16_t x_off;
                    char     num_buf[12];            /* "1 2 3 4 5 6" */

                    /* 去重：比较当前载荷与上次显示的 11 字节 */
                    {
                        uint8_t di;
                        t3_data_diff = 0U;
                        for (di = 0U; di < 11U; di++)
                        {
                            if (p[di] != t3_last_data[di])
                            {
                                t3_last_data[di] = p[di];
                                t3_data_diff = 1U;
                            }
                        }
                    }

                    /* ---- 解包 ---- */
                    nums[0] = p[1] >> 4;    nums[1] = p[1] & 0x0FU;
                    nums[2] = p[2] >> 4;    nums[3] = p[2] & 0x0FU;
                    nums[4] = p[3] >> 4;    nums[5] = p[3] & 0x0FU;

                    colors[0] = p[7]  >> 4;  colors[1] = p[7]  & 0x0FU;
                    colors[2] = p[8]  >> 4;  colors[3] = p[8]  & 0x0FU;
                    colors[4] = p[9]  >> 4;  colors[5] = p[9]  & 0x0FU;

                    /* 仅数据变化时才蜂鸣 */
                    if (t3_data_diff)
                        Buzzer_Set_Beep(200);

                    /* ---- 清空显示区域 ---- */
                    LCD_Fill(0, 70, 239, 250, BLACK);

                    /* ---- 第一行: 数字 (y=80) ---- */
                    x_off = 10U;
                    digit_cnt = 0U;
                    for (i = 0U; i < 6U; i++)
                    {
                        if (nums[i] != 0U && nums[i] <= 8U)
                        {
                            LCD_ShowNum(x_off, 80U, nums[i], 1, 24);
                            x_off += 24U;
                            digit_cnt++;
                        }
                    }
                    /* 用英文字符串显示数字计数 */
                    POINT_COLOR = CYAN;
                    sprintf(num_buf, "Digits: %d", digit_cnt);
                    LCD_ShowString(10U, 110U, 200U, 32U, 16U,
                                   (uint8_t *)num_buf);

                    /* ---- 第二行: 彩色汉字图形 (y=140) ---- */
                    x_off = 10U;
                    c_idx = 0U;

                    /* 三角形 (字模 2) */
                    for (i = 0U; i < p[4] && c_idx < 6U; i++, c_idx++)
                    {
                        if (colors[c_idx] >= 1U && colors[c_idx] <= 4U)
                        {
                            LCD_ShowTask2Chinese(x_off, 140U,
                                                 color_font_map[colors[c_idx]]);
                            LCD_ShowTask2Chinese(x_off + 16U, 140U, 2U);
                            x_off += 40U;
                        }
                    }
                    /* 方形 (字模 4) */
                    for (i = 0U; i < p[5] && c_idx < 6U; i++, c_idx++)
                    {
                        if (colors[c_idx] >= 1U && colors[c_idx] <= 4U)
                        {
                            LCD_ShowTask2Chinese(x_off, 140U,
                                                 color_font_map[colors[c_idx]]);
                            LCD_ShowTask2Chinese(x_off + 16U, 140U, 4U);
                            x_off += 40U;
                        }
                    }
                    /* 圆形 (字模 6) */
                    for (i = 0U; i < p[6] && c_idx < 6U; i++, c_idx++)
                    {
                        if (colors[c_idx] >= 1U && colors[c_idx] <= 4U)
                        {
                            LCD_ShowTask2Chinese(x_off, 140U,
                                                 color_font_map[colors[c_idx]]);
                            LCD_ShowTask2Chinese(x_off + 16U, 140U, 6U);
                            x_off += 40U;
                        }
                    }

                    /* ---- 底部提示 ---- */
                    POINT_COLOR = GRAY;
                    LCD_ShowString(20, 220, 200, 32, 16,
                                   (uint8_t *)"Press KEY_9 to exit");
                    POINT_COLOR = WHITE;
                }
            }
        }
        return TASK_RUNNING;
    }


    /* ================================================================
     * Task 4: 动物+激光追踪
     * ================================================================ */
    case 4U:
    {
        /* ---- step 0: 发送唤醒帧 + 开启激光 ---- */
        if (s_task_ctx.step == 0U)
        {
            static uint32_t t4_send_tick  = 0U;
            static uint8_t  t4_send_count = 0U;
            static uint8_t  t4_inited     = 0U;

            if (t4_inited == 0U)
            {
                t4_inited = 1U;

                task_flush_rx();
                LCD_Fill(0, 270, 239, 310, BLACK);
                POINT_COLOR = YELLOW;
                LCD_ShowString(5, 272, 230, 32, 16,
                               (uint8_t *)"T4: sending wakeup...");
                POINT_COLOR = WHITE;
            }

            if ((g_ulSystemTick - t4_send_tick) >= 100U)
            {
                uint8_t frame[10] = {
                    0x55, 0xAA, 0x04,
                    0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x0A
                };

                t4_send_count++;
                {
                    char dbuf[24];
                    sprintf(dbuf, "sent %d/5", t4_send_count);
                    LCD_Fill(5, 280, 120, 300, BLACK);
                    POINT_COLOR = CYAN;
                    LCD_ShowString(5, 280, 120, 16, 16, (uint8_t *)dbuf);
                    POINT_COLOR = WHITE;
                }

                USART1_SendBinaryFrame(frame, 10);
                t4_send_tick = g_ulSystemTick;

                if (t4_send_count >= 5U)
                {
                    t4_send_count  = 0U;
                    t4_inited      = 0U;
                    s_task_ctx.step = 1U;
                    LCD_Fill(0, 270, 239, 310, BLACK);
                    POINT_COLOR = GREEN;
                    LCD_ShowString(5, 272, 230, 32, 16,
                                   (uint8_t *)"T4: waiting for RX...");
                    POINT_COLOR = WHITE;
                }
            }
            /* 标记 Task 4 激活（用于退出时关闭激光） */
            s_current_task_id = 4U;
            return TASK_RUNNING;
        }

        /* ---- step 1: 视觉双目标闭环 P 控制器 ---- */
        {
            static uint32_t t4_lock_start = 0U;   /* 进入死区的时刻           */
            static uint8_t  t4_is_locked  = 0U;   /* 1=已在死区内             */

            /* 每次重新进入任务时复位 */
            if (s_task_just_started)
            {
                s_task_just_started = 0U;
                t4_is_locked  = 0U;
                t4_lock_start = 0U;
                YawPitch_SetHome();                /* 将当前位置设为绝对零点   */
            }

            if (g_vision_frame.fresh)
            {
                uint8_t cmd = g_vision_frame.cmd;
                uint8_t *p  = g_vision_frame.data;
                g_vision_frame.fresh = 0;

                if (cmd == 0x04U)
                {
                    uint8_t  p0       = p[0];
                    int      animal_x = p[1], animal_y = p[2];
                    int      laser_x  = p[3], laser_y  = p[4];
                    float    cur_yaw, cur_pitch;

                    YawPitch_GetCurrent(&cur_yaw, &cur_pitch);

                    /* ---- 状态 2: 两者均在视野 → 滞回 P 控制 ---- */
                    if (p0 == 2U)
                    {
                        int err_x = animal_x - laser_x;
                        int err_y = animal_y - laser_y;
                        int abs_err_x = abs(err_x);
                        int abs_err_y = abs(err_y);

                        LCD_Fill(20, 80, 220, 200, BLACK);
                        POINT_COLOR = CYAN;
                        {
                            char dbuf[40];
                            sprintf(dbuf, "Ex:%+d Ey:%+d  A(%d,%d)",
                                    err_x, err_y, animal_x, animal_y);
                            LCD_ShowString(20, 110, 200, 32, 16,
                                           (uint8_t *)dbuf);
                        }

                        /* 1. 滞回比较：已锁定则用宽容阈值, 否则用严格阈值 */
                        {
                            int threshold = t4_is_locked
                                          ? (int)T4_DEADZONE_TOLERANCE
                                          : (int)T4_DEADZONE_INNER;

                            if (abs_err_x <= threshold && abs_err_y <= threshold)
                            {
                                if (!t4_is_locked)
                                {
                                    t4_is_locked  = 1U;
                                    t4_lock_start = g_ulSystemTick;
                                    YawPitch_EmergencyStop();
                                    POINT_COLOR = GREEN;
                                    LCD_ShowString(20, 150, 200, 32, 16,
                                                   (uint8_t *)"T4: BODY LOCKED!");
                                }
                                else
                                {
                                    char dbuf[24];
                                    sprintf(dbuf, "lock: %d/2s",
                                            (int)((g_ulSystemTick -
                                                   t4_lock_start) / 1000U));
                                    POINT_COLOR = GREEN;
                                    LCD_ShowString(20, 150, 200, 32, 16,
                                                   (uint8_t *)dbuf);
                                    if ((g_ulSystemTick - t4_lock_start) >= 2000U)
                                    {
                                        Buzzer_LongBeep();
                                        return TASK_SUCCESS;
                                    }
                                }
                            }
                            else
                            {
                                /* 2. 脱离宽容区 → 解锁 + P 控制 */
                                t4_is_locked = 0U;

                                /* 3. 双区变参 */
                                float kp_x = T4_KP_NORMAL_X;
                                float kp_y = T4_KP_NORMAL_Y;
                                if (abs_err_x <= T4_SLOWZONE_OUTER)
                                    kp_x = T4_KP_FINE_X;
                                if (abs_err_y <= T4_SLOWZONE_OUTER)
                                    kp_y = T4_KP_FINE_Y;

                                /* 4. 计算理论增量 */
                                float delta_yaw   = (float)err_x * kp_x;
                                float delta_pitch = (float)err_y * kp_y;

                                /* 5. 轴分离 + 强制最小步长 (抗截断死锁) */
                                /* Yaw (X轴) */
                                if (abs_err_x > T4_DEADZONE_INNER) {
                                    if (delta_yaw > 0.0f && delta_yaw < T4_MIN_DELTA_DEG)
                                        delta_yaw = T4_MIN_DELTA_DEG;
                                    if (delta_yaw < 0.0f && delta_yaw > -T4_MIN_DELTA_DEG)
                                        delta_yaw = -T4_MIN_DELTA_DEG;
                                } else {
                                    delta_yaw = 0.0f;    /* X 已达标，抱死等 Y */
                                }

                                /* Pitch (Y轴) */
                                if (abs_err_y > T4_DEADZONE_INNER) {
                                    if (delta_pitch > 0.0f && delta_pitch < T4_MIN_DELTA_DEG)
                                        delta_pitch = T4_MIN_DELTA_DEG;
                                    if (delta_pitch < 0.0f && delta_pitch > -T4_MIN_DELTA_DEG)
                                        delta_pitch = -T4_MIN_DELTA_DEG;
                                } else {
                                    delta_pitch = 0.0f;   /* Y 已达标，抱死等 X */
                                }

                                /* 6. 最大增量限幅 (防外环暴走) */
                                if (delta_yaw   >  T4_MAX_DELTA_DEG) delta_yaw   =  T4_MAX_DELTA_DEG;
                                if (delta_yaw   < -T4_MAX_DELTA_DEG) delta_yaw   = -T4_MAX_DELTA_DEG;
                                if (delta_pitch >  T4_MAX_DELTA_DEG) delta_pitch =  T4_MAX_DELTA_DEG;
                                if (delta_pitch < -T4_MAX_DELTA_DEG) delta_pitch = -T4_MAX_DELTA_DEG;

                                /* 7. 执行运动 */
                                float target_yaw   = cur_yaw   + delta_yaw;
                                float target_pitch = cur_pitch + delta_pitch;
                                YawPitch_MoveTo(target_yaw, target_pitch);

                                /* 8. 屏幕调试 */
                                POINT_COLOR = YELLOW;
                                {
                                    char dbuf[40];
                                    sprintf(dbuf, "%s Y%.2f P%.2f",
                                            (kp_x == T4_KP_FINE_X) ? "FINE" : "NRM",
                                            (double)target_yaw,
                                            (double)target_pitch);
                                    LCD_ShowString(20, 150, 200, 32, 16,
                                                   (uint8_t *)dbuf);
                                }
                            }
                        }
                    }
                    /* ---- 状态 1: 仅动物, 激光丢失 ---- */
                    else if (p0 == 1U)
                    {
                        t4_is_locked = 0U;
                        /* 盲估：以画面中心 127 为参考，带增量限幅 */
                        {
                            float delta_yaw   = (float)(animal_x - 127) * 0.1f;
                            float delta_pitch = (float)(animal_y - 127) * 0.1f;

                            if (delta_yaw   >  T4_MAX_DELTA_DEG) delta_yaw   =  T4_MAX_DELTA_DEG;
                            if (delta_yaw   < -T4_MAX_DELTA_DEG) delta_yaw   = -T4_MAX_DELTA_DEG;
                            if (delta_pitch >  T4_MAX_DELTA_DEG) delta_pitch =  T4_MAX_DELTA_DEG;
                            if (delta_pitch < -T4_MAX_DELTA_DEG) delta_pitch = -T4_MAX_DELTA_DEG;

                            float target_yaw   = cur_yaw   + delta_yaw;
                            float target_pitch = cur_pitch + delta_pitch;
                            YawPitch_MoveTo(target_yaw, target_pitch);
                        }
                        LCD_Fill(20, 80, 220, 200, BLACK);
                        POINT_COLOR = YELLOW;
                        LCD_ShowString(20, 120, 200, 32, 16,
                                       (uint8_t *)"T4: Lost laser...");
                    }
                    /* ---- 状态 0: 都没看到 ---- */
                    else
                    {
                        t4_is_locked = 0U;
                        LCD_Fill(20, 80, 220, 200, BLACK);
                        POINT_COLOR = YELLOW;
                        LCD_ShowString(20, 120, 200, 32, 16,
                                       (uint8_t *)"T4: No target...");
                    }
                    POINT_COLOR = WHITE;
                }
            }
        }
        POINT_COLOR = GRAY;
        LCD_ShowString(20, 220, 200, 32, 16,
                       (uint8_t *)"Press KEY_9 to exit");
        POINT_COLOR = WHITE;
        return TASK_RUNNING;
    }


    /* ================================================================
     * Task 8: 激光光斑调试
     * ================================================================ */
    case 8U:
    {
        /* ---- step 0: 发送唤醒帧 + 开启激光 ---- */
        if (s_task_ctx.step == 0U)
        {
            static uint32_t t8_send_tick  = 0U;
            static uint8_t  t8_send_count = 0U;
            static uint8_t  t8_inited     = 0U;

            if (t8_inited == 0U)
            {
                t8_inited = 1U;
                task_flush_rx();
                LCD_Fill(0, 270, 239, 310, BLACK);
                POINT_COLOR = YELLOW;
                LCD_ShowString(5, 272, 230, 32, 16,
                               (uint8_t *)"T8: Laser Debug...");
                POINT_COLOR = WHITE;
            }

            if ((g_ulSystemTick - t8_send_tick) >= 100U)
            {
                uint8_t frame[10] = {
                    0x55, 0xAA, 0x08,
                    0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x0A
                };
                t8_send_count++;
                USART1_SendBinaryFrame(frame, 10);
                t8_send_tick = g_ulSystemTick;
                if (t8_send_count >= 5U)
                {
                    t8_send_count  = 0U; t8_inited = 0U;
                    s_task_ctx.step = 1U;
                }
            }
            s_current_task_id = 8U;
            return TASK_RUNNING;
        }

        /* ---- step 1: 等待激光识别结果 ---- */
        {
            POINT_COLOR = GRAY;
            LCD_ShowString(20, 220, 200, 32, 16,
                           (uint8_t *)"Press KEY_9 to exit");
            POINT_COLOR = WHITE;
        }
        return TASK_RUNNING;
    }


    /* ---- Task 5~7: 模拟占位（后续扩展） ---- */
    case 5U:
    case 6U:
    case 7U:
    default:
        return TASK_RUNNING;
    }
}
