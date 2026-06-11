#include "yaw_pitch.h"

/*
 * 占位模块 — 步进电机云台驱动
 *
 * 当前为编译占位，所有运动函数返回"已完成"。
 * 后续替换为真实的步进电机脉冲控制逻辑。
 */

static uint8_t s_done = 1U;   /* 占位: 始终为已完成状态 */

void YawPitch_Init(void)
{
    /* TODO: 初始化步进电机 GPIO 和 TIM2 通道 */
}

void YawPitch_SetHome(void)
{
    /* TODO: 将当前物理位置记为 (0°, 0°) */
}

void YawPitch_Poll(void)
{
    /* TODO: 非阻塞脉冲步进逻辑，每轮主循环调用 */
}

void YawPitch_SetTarget(int16_t yaw_deg, int16_t pitch_deg)
{
    /* TODO: 设定目标角度，启动步进脉冲序列 */
    (void)yaw_deg; (void)pitch_deg;
    s_done = 1U;   /* 占位: 立即完成 */
}

uint8_t YawPitch_IsDone(void)
{
    /* TODO: 返回脉冲序列是否已执行完毕 */
    return s_done;
}
