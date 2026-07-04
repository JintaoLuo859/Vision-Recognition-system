/**
 ******************************************************************************
 * @file    calibration.h
 * @brief   二维云台零点标定模块 — 接口头文件
 *
 * 功能：
 *   - S15 按键切换标定模式（进入/退出）
 *   - S14 按键一键复位到 (0,0) 零点
 *   - 2/8/4/6 方向键手动微调 Yaw/Pitch
 *   - 标定画面 LCD 实时显示
 *
 * 按键分配：
 *   S15 (键码 15) — 标定模式切换
 *   S14 (键码 14) — 一键复位
 *   KEY_2       — Pitch 正转
 *   KEY_8       — Pitch 反转
 *   KEY_4       — Yaw 负转
 *   KEY_6       — Yaw 正转
 ******************************************************************************
 */

#ifndef __CALIBRATION_H
#define __CALIBRATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"

/* ---- 标定方向键步进量 (度/次) ---- */
#define CALIB_STEP_DEG       0.5f

/* ---- 公共接口 ---- */

void    Calib_Init(void);
/* 初始化标定模块内部状态（进入/退出标记归零） */

uint8_t Calib_IsActive(void);
/* 返回 1=当前处于标定模式, 0=正常 */

void    Calib_Enter(void);
/* 进入标定模式：清屏、蜂鸣器短鸣 */

void    Calib_Exit(void);
/* 退出标定模式：SetHome、蜂鸣器长鸣、恢复菜单 */

void    Calib_GoHome(void);
/* 一键复位：调用 YawPitch_MoveTo(0, 0) */

void    Calib_ProcessKeys(uint8_t key);
/* 标定模式下方向键微调处理（KEY_2/8/4/6） */

void    Calib_UpdateDisplay(void);
/* 检测是否需要刷新 LCD，执行画面绘制 */

void    Calib_TickWait(void);
/* 节拍等待 + Buzzer_Process（每 tick 调用一次） */

#ifdef __cplusplus
}
#endif

#endif /* __CALIBRATION_H */
