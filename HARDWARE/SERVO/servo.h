#ifndef __SERVO_H
#define __SERVO_H

#include "sys.h"

/*
 * 双轴云台舵机控制模块（标准库版本）
 *
 * 当前引脚分配：
 *   顶部 180 度摇臂舵机：PA1 -> TIM2_CH2
 *   底部 360 度连续旋转舵机：PB7 -> TIM4_CH2
 *
 * PWM 参数：
 *   频率：50Hz
 *   周期：20ms
 *   定时器计数单位：1us
 */

/* ================= 顶部 180 度舵机校准参数 =================
 * 这些参数来自你实测的 WHEELTEC S20F 180 度档：
 *   300us  -> 0 度
 *   1300us -> 90 度
 *   2300us -> 180 度
 *
 * 如果装上云台后 0/180 度会顶住机械结构，可以只改
 * SERVO_TOP_SAFE_ANGLE_MIN / SERVO_TOP_SAFE_ANGLE_MAX。
 */
#define SERVO_TOP_PULSE_MIN_US       300
#define SERVO_TOP_PULSE_MAX_US       2300
#define SERVO_TOP_ANGLE_MIN          0
#define SERVO_TOP_ANGLE_MAX          180
#define SERVO_TOP_SAFE_ANGLE_MIN     10
#define SERVO_TOP_SAFE_ANGLE_MAX     170
#define SERVO_TOP_DEFAULT_ANGLE      90

/* ================= 底部 360 度连续旋转舵机参数 =================
 * 1500us：停止
 * 1000us：反向最大速度
 * 2000us：正向最大速度
 */
#define SERVO_BASE_PULSE_STOP_US     1500
#define SERVO_BASE_PULSE_MIN_US      1000
#define SERVO_BASE_PULSE_MAX_US      2000
#define SERVO_BASE_SPEED_MIN         (-100)
#define SERVO_BASE_SPEED_MAX         100
#define SERVO_BASE_DEFAULT_SPEED     0

/* 每次调用 Servo_Task() 时的平滑步进量。
 * 你队友 main.c 当前主循环是 10ms 一次，因此顶部约 1 度/10ms，
 * 底部速度约 5%/10ms 逐步变化。
 */
#define SERVO_TOP_STEP_DEG           1
#define SERVO_BASE_STEP_PERCENT      5

void Servo_Init(void);
void Servo_Task(void);

void Servo_TopSetTargetAngle(int angle);
void Servo_TopSetAngleImmediately(int angle);
int Servo_TopGetCurrentAngle(void);
int Servo_TopGetTargetAngle(void);

void Servo_BaseSetTargetSpeedPercent(int speed_percent);
void Servo_BaseSetSpeedImmediately(int speed_percent);
void Servo_BaseStop(void);
int Servo_BaseGetCurrentSpeedPercent(void);
int Servo_BaseGetTargetSpeedPercent(void);

#endif
