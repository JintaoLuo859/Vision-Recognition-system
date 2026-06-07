/**
 ******************************************************************************
 * @file    errors.h
 * @brief   统一错误码定义 —— Keil MDK 移植版
 ******************************************************************************
 */

#ifndef __ERRORS_H
#define __ERRORS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"

typedef enum {
    ERROR_NONE                = 0,
    ERROR_CAMERA_FAIL         = 1,
    ERROR_RECOGNITION_TIMEOUT = 2,
    ERROR_SERVO_FAULT         = 3,
    ERROR_COMM_TIMEOUT        = 4,
    ERROR_TASK_TIMEOUT        = 5,
    ERROR_UNKNOWN             = 99
} ErrorCode;

const char* Error_GetString(uint8_t error_code);

#ifdef __cplusplus
}
#endif

#endif /* __ERRORS_H */
