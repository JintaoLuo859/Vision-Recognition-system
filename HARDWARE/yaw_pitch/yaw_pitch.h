#ifndef __YAW_PITCH_H
#define __YAW_PITCH_H

#include "stm32f4xx.h"

void     YawPitch_Init(void);
void     YawPitch_SetHome(void);
void     YawPitch_Poll(void);
void     YawPitch_SetTarget(int16_t yaw_deg, int16_t pitch_deg);
uint8_t  YawPitch_IsDone(void);

#endif
