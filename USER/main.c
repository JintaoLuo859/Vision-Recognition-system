/**
 ******************************************************************************
 * @file    main.c — Keil MDK 统一状态机版 (final)
 * @brief   MaixVision 赛题系统 大一统超级循环
 *
 * 架构：
 *   前后台非阻塞 super-loop + 4 状态 switch-case 状态机
 *   最高优先级后台轮询：Buzzer_Process() 在 switch 之前每循环必调
 *
 * 状态流转：
 *   STATE_SELFTEST → STATE_MENU_SHOW ⇄ STATE_TASK_RUN → STATE_ERROR
 *
 * 硬件引脚（与原有 Keil 工程完全一致）：
 *   USART1 : PA9(TX) / PA10(RX)
 *   Buzzer : PB0 (低电平触发)
 *   LED0   : PA6
 *   LED1   : PA7
 *   FSMC LCD : PD0~PD15 / PE7~PE15 / PB1(背光)
 *   矩阵键盘 : PB12~PB15(行) / PC0~PC3(列)
 *
 * 严禁事项：
 *   - 未修改 lcd.h / lcd.c（volatile 指针优化问题）
 *   - 任务循环中不使用 delay_ms 做长延时（蜂鸣器使用非阻塞接口）
 ******************************************************************************
 */

#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "led.h"
#include "lcd.h"
#include "bsp_buzzer.h"
#include "key.h"
#include "config.h"
#include "errors.h"
#include "menu.h"
#include "task_runner.h"
#include "self_test.h"
#include "yaw_pitch.h"
#include "calibration.h"


/* ========================== 状态机枚举 ========================== */

typedef enum {
    STATE_SELFTEST  = 0,
    STATE_MENU_SHOW = 1,
    STATE_TASK_RUN  = 2,
    STATE_ERROR     = 3
} SystemState;


/* ========================== 全局状态变量 ========================== */

static volatile SystemState g_state;
static volatile uint8_t     g_task_id;
static volatile uint8_t     g_error_code;

/* 主循环节拍（ms） */
#define MAIN_LOOP_TICK_MS   5U


/* ===================================================================
 * main — 入口
 * =================================================================== */
int main(void)
{
    /* ==================== 阶段一：底层外设初始化 ==================== */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    delay_init(168);            /* SysTick polling 模式 (LCD_Init 需要)       */
    uart_init(115200);          /* USART1: PA9/PA10, RXNE 中断, 115200bps    */
    LED_Init();                 /* LED0=PA6, LED1=PA7                         */
    LCD_Init();                 /* FSMC LCD, 内部调用 delay_ms               */

    Buzzer_Init();              /* PB0 + 切换 SysTick 为 1ms 中断模式          */
                                /* ⚠ 此后 delay_ms 不再可用                   */

    YawPitch_Init();            /* 步进电机 GPIO + TIM2 初始化                  */
    YawPitch_SetHome();         /* 将当前位置设为绝对零度 (0,0)                */

    Key_Init();                 /* 4x4 矩阵键盘: PB12~15(行) + PC0~3(列)      */

    /* 激光继电器 GPIO: PE5, 推挽输出, 默认高电平(关), S16 按键切换 */
    {
        GPIO_InitTypeDef G;
        RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
        G.GPIO_Pin   = GPIO_Pin_5;
        G.GPIO_Mode  = GPIO_Mode_OUT;
        G.GPIO_OType = GPIO_OType_PP;
        G.GPIO_Speed = GPIO_Speed_2MHz;
        G.GPIO_PuPd  = GPIO_PuPd_UP;
        GPIO_Init(GPIOE, &G);
        GPIO_SetBits(GPIOE, GPIO_Pin_5);
    }

    Menu_Init();                /* 菜单内部状态归零                            */
    Task_Runner_Init();         /* 倒计时变量归零 (不再涉及 TIM2)              */

    /* printf("\r\n=== MaixVision Full State Machine ===\r\n"); */

    /* ==================== 阶段二：进入状态机 ==================== */

    g_state = STATE_SELFTEST;

    while (1)
    {
        /* ---- 每轮扫描一次按键，全状态共享 ---- */
        uint8_t global_key = Key_Scan();

        /* ---- 最高优先级后台轮询 ---- */
        Buzzer_Process();
        YawPitch_Poll();

        /* ---- 激光控制: S16 (键码 16 = ROW4×COL4) 按下切换 PE5 ---- */
        {
            static uint8_t s_laser_state = 0U;
            static uint8_t s_laser_deb   = 0U;
            if (global_key == 16U)
            {
                if (s_laser_deb == 0U)
                {
                    s_laser_deb = 1U;
                    s_laser_state = (uint8_t)(s_laser_state ? 0U : 1U);
                    if (s_laser_state)
                        { GPIO_ResetBits(GPIOE, GPIO_Pin_5); Buzzer_ShortBeep(); }
                    else
                        { GPIO_SetBits(GPIOE, GPIO_Pin_5); }
                }
            }
            else { s_laser_deb = 0U; }
        }

        /* ---- S15: 零点标定模式切换 ---- */
        {
            static uint8_t s_calib_deb = 0U;
            if (global_key == KEY_S15)
            {
                if (s_calib_deb == 0U)
                {
                    s_calib_deb = 1U;
                    if (Calib_IsActive())
                        Calib_Exit();
                    else
                        Calib_Enter();
                }
            }
            else { s_calib_deb = 0U; }
        }

        /* ---- S14: 一键自动复位到零点 ---- */
        {
            static uint8_t s_reset_deb = 0U;
            if (global_key == KEY_S14)
            {
                if (s_reset_deb == 0U)
                {
                    s_reset_deb = 1U;
                    Calib_GoHome();
                }
            }
            else { s_reset_deb = 0U; }
        }

        /* ---- S13: 重置视觉端掩膜位置 (全局有效) ---- */
        {
            static uint8_t s_mask_deb = 0U;
            if (global_key == KEY_S13)
            {
                if (s_mask_deb == 0U)
                {
                    s_mask_deb = 1U;
                    {
                        uint8_t frame[10] = {
                            0x55, 0xAA, 0xDD,
                            0x00, 0x00, 0x00, 0x00,
                            0x00, 0xDD, 0x0A
                        };
                        USART1_SendBinaryFrame(frame, 10);
                    }
                    LCD_Fill(50, 150, 200, 180, BLACK);
                    POINT_COLOR = CYAN;
                    LCD_ShowString(50, 155, 180, 32, 16,
                                   (uint8_t *)"Mask Reset OK");
                    POINT_COLOR = WHITE;
                }
            }
            else { s_mask_deb = 0U; }
        }

        /* ==================== 标定模式（劫持主循环） ==================== */
        if (Calib_IsActive())
        {
            Calib_ProcessKeys(global_key);
            Calib_UpdateDisplay();
            Calib_TickWait();
            continue;
        }

        /* ==================== 前台业务状态机 ==================== */
        switch (g_state)
        {

        /* ========== STATE_SELFTEST ========== */
        case STATE_SELFTEST:
        {
            static uint8_t  st_step  = 0U;
            static uint32_t st_tick  = 0U;
            static uint8_t  st_phase = 0U;  /* 0=draw, 1=run, 2=hold, 3=done */

            switch (st_phase)
            {
            case 0U:   /* 绘制自检标题和占位符 */
                SelfTest_Init();
                SelfTest_DrawHeader();
                st_step  = 0U;
                st_phase = 1U;
                break;

            case 1U:   /* 逐步执行自检（每轮一步） */
                {
                    uint8_t r = SelfTest_RunStep(st_step);
                    /* printf("SelfTest step %d: %s\r\n",
                              st_step, (r == SELFTEST_PASS) ? "PASS" : "FAIL"); */
                    st_step++;
                    if (st_step >= SELFTEST_STEP_COUNT)
                    {
                        SelfTest_DrawFooter();
                        st_tick  = 0U;
                        st_phase = 2U;
                    }
                    else
                    {
                        /* 步间延时：用 g_ulSystemTick 非阻塞实现 */
                        {
                            uint32_t t0 = g_ulSystemTick;
                            while ((g_ulSystemTick - t0) < (SELFTEST_STEP_DELAY_MS))
                                Buzzer_Process();
                        }
                    }
                }
                break;

            case 2U:   /* 保持结果画面 */
                st_tick++;
                if (st_tick >= (SELFTEST_HOLD_MS / MAIN_LOOP_TICK_MS))
                    st_phase = 3U;
                break;

            case 3U:   /* 转移到菜单 */
                st_phase = 0U; st_step = 0U; st_tick = 0U;
                BACK_COLOR  = WHITE;
                POINT_COLOR = BLACK;
                Menu_DoRedraw();
                LED0 = !LED0;
                g_state = STATE_MENU_SHOW;
                break;

            default:
                st_phase = 0U;
                break;
            }
            break;
        }

        /* ========== STATE_MENU_SHOW ========== */
        case STATE_MENU_SHOW:
        {
            MenuAction action = Menu_ProcessKey(global_key);

            switch (action)
            {
            case MENU_ACTION_REDRAW:
                Menu_DoRedraw();
                LED0 = !LED0;
                break;

            case MENU_ACTION_START_TASK:
                g_task_id = Menu_GetSelectedTask();
                /* printf("=== Start Task %d ===\r\n", g_task_id); */

                /* 绘制任务运行画面 */
                LCD_Clear(BLACK);
                BACK_COLOR  = BLACK;
                POINT_COLOR = WHITE;
                LCD_ShowString(10, 10, 220, 32, 16,
                               (uint8_t *)"Running Task");

                POINT_COLOR = CYAN;
                {
                    char buf[4];
                    sprintf(buf, "%d", g_task_id);
                    LCD_ShowString(190, 10, 40, 32, 16, (uint8_t *)buf);
                }

                Task_Runner_Start(g_task_id);
                g_state = STATE_TASK_RUN;
                break;

            case MENU_ACTION_NONE:
            default:
                break;
            }

            /* 兜底重绘 */
            if (Menu_NeedsRedraw())
            {
                Menu_DoRedraw();
                LED0 = !LED0;
            }
            break;
        }

        /* ========== STATE_TASK_RUN ========== */
        case STATE_TASK_RUN:
        {
            uint8_t result;

            /* KEY_9: 用户主动中止 */
            if (global_key == KEY_9)
            {
                Task_Runner_Stop();
                /* printf("Task %d ABORTED by user\r\n", g_task_id); */
                goto back_to_menu;
            }

            /* 倒计时到 0 → 超时 */
            if (g_task_time_left == 0U && g_task_running == 0U)
            {
                Task_Runner_Stop();
                /* printf("Task %d TIMEOUT!\r\n", g_task_id); */

                LCD_ShowString(50, 140, 150, 32, 16,
                               (uint8_t *)"TIMEOUT");
                g_error_code = ERROR_TASK_TIMEOUT;
                g_state      = STATE_ERROR;
                break;
            }

            /* 刷新右上角倒计时 */
            Task_Runner_UpdateDisplay();

            /* 执行一步任务 */
            result = Task_Run(g_task_id);

            if (result == TASK_SUCCESS)
            {
                Task_Runner_Stop();
                Buzzer_TaskBeep(g_task_id);
                /* printf("Task %d SUCCESS (+beep)\r\n", g_task_id); */

                LCD_Fill(0, 120, 239, 200, BLACK);
                POINT_COLOR = GREEN;
                LCD_ShowString(50, 140, 150, 32, 16,
                               (uint8_t *)"SUCCESS");

                /* 成功画面停留 */
                {
                    uint32_t t0 = g_ulSystemTick;
                    while ((g_ulSystemTick - t0) < SUCCESS_DISPLAY_MS)
                        Buzzer_Process();
                }
                goto back_to_menu;
            }
            else if (result != TASK_RUNNING)
            {
                /* 任务返回错误码 */
                Task_Runner_Stop();
                /* printf("Task %d ERROR: %d\r\n", g_task_id, result); */

                LCD_Fill(0, 120, 239, 200, BLACK);
                POINT_COLOR = RED;
                LCD_ShowString(50, 140, 150, 32, 16,
                               (uint8_t *)"ERROR");
                g_error_code = (uint8_t)result;
                g_state      = STATE_ERROR;
                break;
            }

            break;

        back_to_menu:
            /* 公共出口：统一恢复菜单颜色并重绘 */
            BACK_COLOR  = WHITE;
            POINT_COLOR = BLACK;
            Menu_DoRedraw();
            g_state = STATE_MENU_SHOW;
            break;
        }

        /* ========== STATE_ERROR ========== */
        case STATE_ERROR:
        {
            if (g_error_code == ERROR_NONE)
                g_error_code = ERROR_UNKNOWN;

            LCD_Clear(BLACK);
            BACK_COLOR  = BLACK;

            POINT_COLOR = RED;
            LCD_ShowString(10, 40, 220, 32, 16, (uint8_t *)"ERROR");

            POINT_COLOR = YELLOW;
            {
                const char *err_str = Error_GetString(g_error_code);
                LCD_ShowString(10, 80, 220, 32, 16, (uint8_t *)err_str);
                /* printf("STATE_ERROR: %s (code=%d)\r\n", err_str, g_error_code); */
            }

            POINT_COLOR = GRAY;
            LCD_ShowString(10, 200, 220, 32, 16,
                           (uint8_t *)"Returning to menu...");

            /* 错误画面停留 3 秒（用 g_ulSystemTick 非阻塞） */
            {
                uint32_t t0 = g_ulSystemTick;
                while ((g_ulSystemTick - t0) < (ERROR_DISPLAY_SEC * 1000U))
                    Buzzer_Process();
            }

            BACK_COLOR  = WHITE;
            POINT_COLOR = BLACK;
            Menu_DoRedraw();
            g_state = STATE_MENU_SHOW;
            break;
        }

        /* ========== Fallback ========== */
        default:
            g_state = STATE_MENU_SHOW;
            break;

        } /* end switch(g_state) */

        /* ---- 防空转节拍 ---- */
        /* 用 g_ulSystemTick 差值代替 delay_ms（SysTick 中断模式下 delay_ms 不可用） */
        {
            uint32_t t_start = g_ulSystemTick;
            while ((g_ulSystemTick - t_start) < MAIN_LOOP_TICK_MS)
            {
                /* 等待期间继续处理蜂鸣器 */
                Buzzer_Process();
            }
        }

    } /* end while(1) */
}
