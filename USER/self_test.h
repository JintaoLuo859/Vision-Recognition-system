/**
 ******************************************************************************
 * @file    self_test.h — Keil MDK 移植版
 ******************************************************************************
 */

#ifndef __SELF_TEST_H
#define __SELF_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"

#define SELFTEST_STEP_TFT      0U
#define SELFTEST_STEP_CAMERA   1U
#define SELFTEST_STEP_SERVO    2U
#define SELFTEST_STEP_LASER    3U
#define SELFTEST_STEP_COUNT    4U
#define SELFTEST_PASS          0U
#define SELFTEST_FAIL          1U

void    SelfTest_Init(void);
uint8_t SelfTest_RunStep(uint8_t step);
void    SelfTest_DisplayProgress(uint8_t step, const char *name, uint8_t result);
void    SelfTest_DrawHeader(void);
void    SelfTest_DrawFooter(void);
uint8_t SelfTest_AllPassed(void);

#ifdef __cplusplus
}
#endif

#endif
