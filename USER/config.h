/**
 ******************************************************************************
 * @file    config.h
 * @brief   全局配置宏 —— Keil MDK 移植版
 ******************************************************************************
 */

#ifndef __CONFIG_H
#define __CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ========================== 系统模式 ========================== */
#define DEBUG_MODE              1U

/* ========================== 任务超时 ========================== */
#define TASK_TIMEOUT_SEC        45U

/* ========================== 按键参数 ========================== */
#define KEY_SCAN_PERIOD_MS      10U

/* 矩阵键盘扩展键码 (4x4, 键码 1~16) */
#define KEY_S13                 13U    /* S13: 重置掩膜位置                 */
#define KEY_S14                 14U    /* S14: 一键自动复位到零点 */
#define KEY_S15                 15U    /* S15: 零点标定模式切换   */

/* ========================== 屏幕显示 ========================== */
#define SELFTEST_DISPLAY_SEC    3U
#define SELFTEST_STEP_DELAY_MS  500U
#define SELFTEST_HOLD_MS        3000U
#define ERROR_DISPLAY_SEC       3U
#define SUCCESS_DISPLAY_MS      1000U

/* ========================== 菜单参数 ========================== */
#define MENU_ITEMS_PER_PAGE     4U
#define TASK_COUNT              8U        /* 1~7 赛题 + 8 调试            */
#define MENU_ITEM_NAME_MAX      24U

/* ========================== 蜂鸣器 ========================== */
#define BUZZER_SHORT_MS         200U
#define BUZZER_LONG_MS          2000U

/* ========================== 通信超时 ========================== */
#define CAMERA_COMM_TIMEOUT_MS  1000U

/* ========================== 倒计时显示坐标 ========================== */
#define TIMER_DISPLAY_X         190U
#define TIMER_DISPLAY_Y         2U

/* ========================== 任务返回值约定 ========================== */
#define TASK_RUNNING            0xFFU
#define TASK_SUCCESS            0x00U

#ifdef __cplusplus
}
#endif

#endif /* __CONFIG_H */
