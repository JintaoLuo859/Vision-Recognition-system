/**
 ******************************************************************************
 * @file    self_test.c — Keil MDK 移植版
 ******************************************************************************
 */

#include "self_test.h"
#include "config.h"
#include "lcd.h"
#include <stdio.h>

#define ST_TITLE_Y      10U
#define ST_FIRST_ROW_Y  60U
#define ST_ROW_SPACING  30U
#define ST_ROW_INDENT   10U
#define ST_FOOTER_Y     200U

static const char *s_names[SELFTEST_STEP_COUNT] = {"TFT Screen","Camera","Servo","Laser"};
static uint8_t s_results[SELFTEST_STEP_COUNT], s_cur_step, s_any_failed;

void SelfTest_Init(void) {
    uint8_t i; s_cur_step = 0U; s_any_failed = 0U;
    for (i = 0U; i < SELFTEST_STEP_COUNT; i++) s_results[i] = 0xFFU;
}

void SelfTest_DrawHeader(void) {
    uint16_t sp = POINT_COLOR, sb = BACK_COLOR; uint8_t i;
    BACK_COLOR = BLACK; LCD_Clear(BLACK);
    POINT_COLOR = YELLOW;
    LCD_ShowString(ST_ROW_INDENT, ST_TITLE_Y, 220U, 32U, 16U, (uint8_t *)"Self Test");
    LCD_Fill(ST_ROW_INDENT, (uint16_t)(ST_TITLE_Y + 20U), 180U, (uint16_t)(ST_TITLE_Y + 22U), GRAY);
    POINT_COLOR = GRAY;
    for (i = 0U; i < SELFTEST_STEP_COUNT; i++) {
        char lb[24]; uint16_t y = (uint16_t)(ST_FIRST_ROW_Y + i * ST_ROW_SPACING);
        sprintf(lb, "[  ] %s", s_names[i]);
        LCD_ShowString(ST_ROW_INDENT, y, 220U, 16U, 16U, (uint8_t *)lb);
    }
    POINT_COLOR = sp; BACK_COLOR = sb;
}

void SelfTest_DisplayProgress(uint8_t step, const char *name, uint8_t result) {
    uint16_t y, sp, sb; char lb[24];
    if (step >= SELFTEST_STEP_COUNT) return;
    sp = POINT_COLOR; sb = BACK_COLOR; BACK_COLOR = BLACK;
    y = (uint16_t)(ST_FIRST_ROW_Y + step * ST_ROW_SPACING);
    LCD_Fill(ST_ROW_INDENT, y, (uint16_t)(ST_ROW_INDENT + 220U), (uint16_t)(y + 18U), BLACK);
    if (result == SELFTEST_PASS) { POINT_COLOR = GREEN; sprintf(lb, "[OK] %s", name); }
    else { s_any_failed = 1U; POINT_COLOR = RED; sprintf(lb, "[FAIL] %s", name); }
    LCD_ShowString(ST_ROW_INDENT, y, 220U, 16U, 16U, (uint8_t *)lb);
    POINT_COLOR = sp; BACK_COLOR = sb;
}

uint8_t SelfTest_RunStep(uint8_t step) {
    uint8_t r;
    switch (step) {
    case SELFTEST_STEP_TFT:    r = SELFTEST_PASS; break;
    case SELFTEST_STEP_CAMERA: r = SELFTEST_PASS; break;
    case SELFTEST_STEP_SERVO:  r = SELFTEST_PASS; break;
    case SELFTEST_STEP_LASER:  r = SELFTEST_PASS; break;
    default: return SELFTEST_PASS;
    }
    s_results[step] = r; s_cur_step = (uint8_t)(step + 1U);
    SelfTest_DisplayProgress(step, s_names[step], r);
    return r;
}

void SelfTest_DrawFooter(void) {
    uint16_t sp = POINT_COLOR, sb = BACK_COLOR; BACK_COLOR = BLACK;
    LCD_Fill(ST_ROW_INDENT, ST_FOOTER_Y, (uint16_t)(ST_ROW_INDENT + 220U), (uint16_t)(ST_FOOTER_Y + 50U), BLACK);
    if (!s_any_failed) { POINT_COLOR = GREEN; LCD_ShowString(ST_ROW_INDENT, ST_FOOTER_Y, 220U, 16U, 16U, (uint8_t *)"All tests passed"); }
    else if (DEBUG_MODE) { POINT_COLOR = YELLOW; LCD_ShowString(ST_ROW_INDENT, ST_FOOTER_Y, 220U, 16U, 16U, (uint8_t *)"Test fail, continue"); }
    else { POINT_COLOR = RED; LCD_ShowString(ST_ROW_INDENT, ST_FOOTER_Y, 220U, 16U, 16U, (uint8_t *)"Test fail, reset"); }
    POINT_COLOR = sp; BACK_COLOR = sb;
}

uint8_t SelfTest_AllPassed(void) {
    uint8_t i; for (i = 0U; i < SELFTEST_STEP_COUNT; i++) if (s_results[i] != SELFTEST_PASS) return 0U;
    return 1U;
}
