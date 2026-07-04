/**
 ******************************************************************************
 * @file    calibration.c
 * @brief   二维云台零点标定模块 — 实现
 *
 * 按键：
 *   S15 — 标定模式切换（进入/退出并 SetHome）
 *   S14 — 一键复位 YawPitch_MoveTo(0,0)
 *   2/8 — Pitch ±步进量
 *   4/6 — Yaw ±步进量
 *
 * LCD 显示：
 *   RESET MODE / Adjust Laser
 *   实时 Yaw/Pitch 角度
 *   操作提示
 ******************************************************************************
 */

#include "calibration.h"
#include "yaw_pitch.h"
#include "lcd.h"
#include "bsp_buzzer.h"
#include "task_runner.h"
#include "config.h"
#include "menu.h"
#include "key.h"

#include <stdio.h>


/* ========================== 模块静态状态 ========================== */

static uint8_t s_is_active   = 0U;   /* 1=标定模式, 0=正常                 */
static uint8_t s_need_redraw = 1U;   /* LCD 重绘触发标志                   */


/* ================================================================== */

void Calib_Init(void)
{
    s_is_active   = 0U;
    s_need_redraw = 1U;
}

/* ================================================================== */

uint8_t Calib_IsActive(void)
{
    return s_is_active;
}

/* ================================================================== */

void Calib_Enter(void)
{
    s_is_active   = 1U;
    s_need_redraw = 1U;
    Buzzer_ShortBeep();

    LCD_Clear(BLACK);
    BACK_COLOR  = BLACK;
    POINT_COLOR = WHITE;
}

/* ================================================================== */

void Calib_Exit(void)
{
    s_is_active   = 0U;
    s_need_redraw = 1U;

    /* 将当前物理位置永久记为 (0, 0) 绝对零点 */
    Buzzer_LongBeep();
    YawPitch_SetHome();

    /* 恢复菜单颜色并重绘 */
    BACK_COLOR  = WHITE;
    POINT_COLOR = BLACK;
    Menu_DoRedraw();
}

/* ================================================================== */

void Calib_GoHome(void)
{
    YawPitch_MoveTo(0.0f, 0.0f);
}

/* ================================================================== */

void Calib_ProcessKeys(uint8_t key)
{
    float yaw_deg, pitch_deg;
    uint8_t moved = 0U;

    YawPitch_GetCurrent(&yaw_deg, &pitch_deg);

    if (key == KEY_2) { pitch_deg += CALIB_STEP_DEG; moved = 1U; }
    if (key == KEY_8) { pitch_deg -= CALIB_STEP_DEG; moved = 1U; }
    if (key == KEY_4) { yaw_deg   -= CALIB_STEP_DEG; moved = 1U; }
    if (key == KEY_6) { yaw_deg   += CALIB_STEP_DEG; moved = 1U; }

    if (moved)
    {
        /* 机械限幅 */
        if (yaw_deg   >  90.0f) yaw_deg   =  90.0f;
        if (yaw_deg   < -90.0f) yaw_deg   = -90.0f;
        if (pitch_deg >  60.0f) pitch_deg =  60.0f;
        if (pitch_deg < -60.0f) pitch_deg = -60.0f;

        YawPitch_MoveTo(yaw_deg, pitch_deg);
        s_need_redraw = 1U;
    }
}

/* ================================================================== */

void Calib_UpdateDisplay(void)
{
    static uint32_t s_last_draw = 0U;

    if (!(s_need_redraw || (g_ulSystemTick - s_last_draw) >= 500U))
        return;

    s_need_redraw = 0U;
    s_last_draw   = g_ulSystemTick;

    float yaw_deg, pitch_deg;
    YawPitch_GetCurrent(&yaw_deg, &pitch_deg);

    LCD_Fill(0, 0, 239, 319, BLACK);

    /* ---- 标题 ---- */
    POINT_COLOR = CYAN;
    LCD_ShowString(10, 10,  220, 32, 16, (uint8_t *)"RESET MODE");
    LCD_ShowString(10, 40,  220, 32, 16, (uint8_t *)"Adjust Laser");

    /* ---- 实时角度 (×10 整数拼接, 避免 MicroLIB 无 %f) ---- */
    POINT_COLOR = WHITE;
    {
        char    buf[32];
        int16_t deg10;
        int16_t a;

        deg10 = (int16_t)(yaw_deg * 10.0f);
        a = (deg10 >= 0) ? deg10 : (-deg10);
        sprintf(buf, "Yaw : %c%d.%d deg",
                (deg10 >= 0) ? '+' : '-', a / 10, a % 10);
        LCD_ShowString(10, 80, 220, 32, 16, (uint8_t *)buf);

        deg10 = (int16_t)(pitch_deg * 10.0f);
        a = (deg10 >= 0) ? deg10 : (-deg10);
        sprintf(buf, "Pitch: %c%d.%d deg",
                (deg10 >= 0) ? '+' : '-', a / 10, a % 10);
        LCD_ShowString(10, 110, 220, 32, 16, (uint8_t *)buf);
    }

    /* ---- 操作提示 ---- */
    POINT_COLOR = YELLOW;
    LCD_ShowString(10, 150, 220, 32, 16,
                   (uint8_t *)"2/8:Pitch  4/6:Yaw");

    POINT_COLOR = GREEN;
    LCD_ShowString(10, 200, 220, 32, 16,
                   (uint8_t *)"S15:Save Home");
    LCD_ShowString(10, 230, 220, 32, 16,
                   (uint8_t *)"S14: Go Home");
}

/* ================================================================== */

void Calib_TickWait(void)
{
    uint32_t t_start = g_ulSystemTick;
    while ((g_ulSystemTick - t_start) < 5U)
        Buzzer_Process();
}
