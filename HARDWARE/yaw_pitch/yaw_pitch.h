/**
 ******************************************************************************
 * @file    yaw_pitch.h
 * @brief   2-axis stepper gimbal control module — interface & configuration
 *
 * @details Drives two 42BYGH34-401A stepper motors via TB6600 drivers
 *          (common-anode, 16 microsteps) for yaw & pitch gimbal control.
 *
 *  Pin Assignment Table:
 *  ┌─────────────┬──────────┬────────────────────┐
 *  │ Signal      │ GPIO     │ Timer Channel      │
 *  ├─────────────┼──────────┼────────────────────┤
 *  │ YAW_PUL     │ PB10     │ TIM2_CH3 (OC)      │
 *  │ YAW_DIR     │ PC6      │ GPIO (PP output)   │
 *  │ PITCH_PUL   │ PB11     │ TIM2_CH4 (OC)      │
 *  │ PITCH_DIR   │ PC7      │ GPIO (PP output)   │
 *  └─────────────┴──────────┴────────────────────┘
 *
 *  Timer Selection: TIM2 (32-bit), clock = 84 MHz, prescaler = 84-1
 *    → counter @ 1 MHz (1 us per tick), CH3+CH4 for independent pulse trains
 *
 *  Coordinate System:
 *    Yaw:   0° = facing target center, + = clockwise, range ±90.0°
 *    Pitch: 0° = laser level forward,  + = upward,    range ±60.0°
 ******************************************************************************
 */

#ifndef __YAW_PITCH_H
#define __YAW_PITCH_H

#include "stm32f4xx.h"

#ifdef __cplusplus
extern "C" {
#endif

/*===========================================================================
 * 1. Configurable Parameters (macro-defined, adjust as needed)
 *===========================================================================*/

#define MICROSTEPS              16U
#define FULL_STEPS_PER_REV      200U
#define STEPS_PER_REV           (FULL_STEPS_PER_REV * MICROSTEPS)  /* 3200 */
#define MAX_SPEED_PPS           800U      /* 降至 1/4，平滑追踪             */
#define ACCEL_TIME_MS           200U
#define START_SPEED_PPS         100U      /* 降至 1/4，消除起步顿挫         */
#define SPEED_TABLE_SIZE        100U

#define YAW_LIMIT_MIN_DEG10     (-900)
#define YAW_LIMIT_MAX_DEG10     ( 900)
#define PITCH_LIMIT_MIN_DEG10   (-600)
#define PITCH_LIMIT_MAX_DEG10   ( 600)

#define YAW_DIR_POSITIVE        0U
#define PITCH_DIR_POSITIVE      0U

/* ---- Yaw axis ---- */
#define YAW_PUL_PORT            GPIOB
#define YAW_PUL_PIN             GPIO_Pin_10
#define YAW_PUL_CLK             RCC_AHB1Periph_GPIOB
#define YAW_PUL_AF              GPIO_AF_TIM2
#define YAW_PUL_PINSOURCE       GPIO_PinSource10

#define YAW_DIR_PORT            GPIOC
#define YAW_DIR_PIN             GPIO_Pin_6
#define YAW_DIR_CLK             RCC_AHB1Periph_GPIOC

/* ---- Pitch axis ---- */
#define PITCH_PUL_PORT          GPIOB
#define PITCH_PUL_PIN           GPIO_Pin_11
#define PITCH_PUL_CLK           RCC_AHB1Periph_GPIOB
#define PITCH_PUL_AF            GPIO_AF_TIM2
#define PITCH_PUL_PINSOURCE     GPIO_PinSource11

#define PITCH_DIR_PORT          GPIOC
#define PITCH_DIR_PIN           GPIO_Pin_7
#define PITCH_DIR_CLK           RCC_AHB1Periph_GPIOC

/* ---- Timer ---- */
#define PULSE_TIMER             TIM2
#define PULSE_TIMER_CLK         RCC_APB1Periph_TIM2
#define PULSE_TIMER_IRQn        TIM2_IRQn
#define PULSE_TIMER_IRQHandler  TIM2_IRQHandler
#define PULSE_TIMER_PRESCALER   (84U - 1U)

#define YAW_TIM_CH              3U
#define YAW_CCR_REG             CCR3
#define YAW_CCR_INT             TIM_IT_CC3
#define PITCH_TIM_CH            4U
#define PITCH_CCR_REG           CCR4
#define PITCH_CCR_INT           TIM_IT_CC4

/* ---- Axis state ---- */
typedef enum {
    AXIS_IDLE = 0,
    AXIS_ACCEL,
    AXIS_CONSTANT,
    AXIS_DECEL
} AxisState_t;

/* ---- Callback ---- */
typedef void (*MotionDoneCallback)(void);

/* ---- Public API ---- */
void YawPitch_Init(void);
void YawPitch_SetHome(void);
void YawPitch_MoveTo(float yaw_deg, float pitch_deg);
void YawPitch_GetCurrent(float *yaw_deg, float *pitch_deg);
void YawPitch_EmergencyStop(void);
uint8_t YawPitch_IsMoving(void);
void YawPitch_SetMotionDoneCallback(MotionDoneCallback cb);
void YawPitch_TestRoutine(void);
void YawPitch_Poll(void);

#ifdef __cplusplus
}
#endif

#endif /* __YAW_PITCH_H */
