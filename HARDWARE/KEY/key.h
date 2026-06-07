/**
 ******************************************************************************
 * @file    key.h — Keil MDK 移植版
 * @brief   4x4 矩阵键盘驱动头文件（引脚与 CubeIDE 版完全一致）
 ******************************************************************************
 */

#ifndef __KEY_H
#define __KEY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"

/* ---- 行引脚 (推挽输出) ---- */
#define KEY_ROW1_PORT         GPIOB
#define KEY_ROW1_PIN          GPIO_Pin_12
#define KEY_ROW2_PORT         GPIOB
#define KEY_ROW2_PIN          GPIO_Pin_13
#define KEY_ROW3_PORT         GPIOB
#define KEY_ROW3_PIN          GPIO_Pin_14
#define KEY_ROW4_PORT         GPIOB
#define KEY_ROW4_PIN          GPIO_Pin_15

/* ---- 列引脚 (上拉输入) ---- */
#define KEY_COL1_PORT         GPIOC
#define KEY_COL1_PIN          GPIO_Pin_0
#define KEY_COL2_PORT         GPIOC
#define KEY_COL2_PIN          GPIO_Pin_1
#define KEY_COL3_PORT         GPIOC
#define KEY_COL3_PIN          GPIO_Pin_2
#define KEY_COL4_PORT         GPIOC
#define KEY_COL4_PIN          GPIO_Pin_3

#define KEY_MATRIX_ROWS       4U
#define KEY_MATRIX_COLS       4U

#define KEY_NONE              0U
#define KEY_1                 1U
#define KEY_2                 2U
#define KEY_3                 3U
#define KEY_4                 4U
#define KEY_5                 5U
#define KEY_6                 6U
#define KEY_7                 7U
#define KEY_8                 8U
#define KEY_9                 9U
#define KEY_10                10U

void Key_Init(void);
uint8_t Key_Scan(void);

#ifdef __cplusplus
}
#endif

#endif
