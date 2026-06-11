/**
 ******************************************************************************
 * @file    yaw_pitch.c
 * @brief   2-axis stepper gimbal control — implementation
 *
 * @details TIM2 CH3 (PB10) → Yaw pulse, CH4 (PB11) → Pitch pulse.
 *          PC6 = Yaw dir, PC7 = Pitch dir.  Trapezoidal speed profile with
 *          automatic triangle-mode fallback for short moves.
 ******************************************************************************
 */

#include "yaw_pitch.h"
#include <string.h>
#include <math.h>

/*========== Globals ==========*/
static uint16_t  g_speed_table[SPEED_TABLE_SIZE];
static uint32_t  g_accel_steps;
static uint32_t  g_accel_edges;

typedef struct {
    volatile int32_t  edge_count;
    volatile int32_t  total_edges;
    volatile int32_t  accel_edges;
    volatile int32_t  const_edges;
    volatile int32_t  decel_edges;
    volatile int32_t  phase_start;
    volatile int8_t   phase;
    volatile uint8_t  run;
    int8_t            dir_sign;
    int8_t            dir_level;
    float             step_deg;
    float             current_deg;
    float             target_deg;
    GPIO_TypeDef     *pul_port;
    uint16_t          pul_pin;
    GPIO_TypeDef     *dir_port;
    uint16_t          dir_pin;
    volatile uint32_t max_tbl_idx;
    uint8_t           pad[2];
} Axis_t;

static Axis_t g_yaw;
static Axis_t g_pitch;
static MotionDoneCallback g_done_cb = NULL;
static volatile uint8_t g_motion_done_flag = 0;

/*========== Speed-table build ==========*/
static void BuildSpeedTable(void)
{
    uint32_t steps = 0;
    float dt_us = (float)(ACCEL_TIME_MS * 1000UL) / (float)SPEED_TABLE_SIZE;
    int i;
    for (i = 0; i < SPEED_TABLE_SIZE; i++)
    {
        float speed = (float)START_SPEED_PPS +
            ((float)(MAX_SPEED_PPS - START_SPEED_PPS) * i) /
            (float)(SPEED_TABLE_SIZE - 1);
        g_speed_table[i] = (uint16_t)(500000.0f / speed);
        steps += (uint32_t)(speed * dt_us / 1000000.0f);
    }
    g_accel_steps = steps;
    g_accel_edges = steps * 2U;
}

/*========== Helpers ==========*/
static int16_t ClampAngle(float deg, int16_t min10, int16_t max10)
{
    int16_t v = (int16_t)(deg * 10.0f);
    if      (v < min10) v = min10;
    else if (v > max10) v = max10;
    return v;
}

static int32_t AngleToEdges(float delta_deg)
{
    float f = delta_deg * (float)STEPS_PER_REV / 360.0f;
    if (f < 0.0f) f = -f;
    return (int32_t)(f * 2.0f + 0.5f);
}

static void HaltAxis(Axis_t *ax, uint16_t cc_int)
{
    ax->run   = 0;
    ax->phase = AXIS_IDLE;
    TIM_ITConfig(PULSE_TIMER, cc_int, DISABLE);
}

static uint32_t GetCurrentSpeedIdx(const Axis_t *ax)
{
    int32_t rel;
    if (!ax->run) return 0;
    rel = ax->edge_count - ax->phase_start;
    if (ax->phase == (int8_t)AXIS_ACCEL)
    {
        if (ax->accel_edges > 0)
            return (uint32_t)rel * ax->max_tbl_idx / (uint32_t)ax->accel_edges;
        return ax->max_tbl_idx;
    }
    else if (ax->phase == (int8_t)AXIS_CONSTANT)
        return (uint32_t)(SPEED_TABLE_SIZE - 1);
    else
    {
        int32_t remaining = ax->decel_edges - rel;
        if (ax->decel_edges > 0 && remaining >= 0)
            return (uint32_t)remaining * ax->max_tbl_idx / (uint32_t)ax->decel_edges;
        return 0;
    }
}

static void PlanMotion(Axis_t *ax, int8_t dir, uint8_t was_running)
{
    int32_t total_e = ax->total_edges;
    ax->dir_sign = dir;
    if (total_e == 0) { ax->run = 0; ax->phase = AXIS_IDLE; ax->edge_count = 0; return; }

    if (!was_running || !ax->run)
    {
        if (total_e <= (int32_t)(g_accel_edges * 2U))
        {
            ax->accel_edges = total_e / 2;
            ax->decel_edges = total_e - ax->accel_edges;
            ax->const_edges = 0;
            float ratio = sqrtf((float)total_e / (2.0f * (float)g_accel_edges));
            ax->max_tbl_idx = (uint32_t)(ratio * (float)(SPEED_TABLE_SIZE - 1));
            if (ax->max_tbl_idx == 0) ax->max_tbl_idx = 1;
        }
        else
        {
            ax->accel_edges = (int32_t)g_accel_edges;
            ax->decel_edges = (int32_t)g_accel_edges;
            ax->const_edges = total_e - ax->accel_edges - ax->decel_edges;
            ax->max_tbl_idx = (uint32_t)(SPEED_TABLE_SIZE - 1);
        }
        ax->edge_count = 0;
        ax->phase = AXIS_ACCEL;
        ax->phase_start = 0;
        ax->run = 1;
    }
    else
    {
        uint32_t carry = GetCurrentSpeedIdx(ax);
        int32_t done = ax->edge_count;
        int32_t new_total = total_e + done;
        int32_t target_accel = (int32_t)g_accel_edges;
        int32_t target_decel = (int32_t)g_accel_edges;

        ax->max_tbl_idx = (carry >= (uint32_t)(SPEED_TABLE_SIZE - 1))
                          ? (uint32_t)(SPEED_TABLE_SIZE - 1) : carry + 1;

        if (new_total <= target_accel + target_decel)
        {
            int32_t half = new_total / 2;
            if (done >= half)
            {
                ax->accel_edges = 0; ax->const_edges = 0;
                ax->decel_edges = new_total - done;
                ax->phase = (int8_t)AXIS_DECEL;
                if (ax->max_tbl_idx == 0) ax->max_tbl_idx = 1;
            }
            else
            {
                ax->accel_edges = half - done; ax->const_edges = 0;
                ax->decel_edges = new_total - half;
                ax->phase = (int8_t)AXIS_ACCEL;
            }
        }
        else
        {
            ax->const_edges = new_total - done - target_decel;
            if (ax->const_edges < 0) ax->const_edges = 0;
            ax->decel_edges = target_decel;
            ax->accel_edges = target_accel - done;
            if (ax->accel_edges < 0) ax->accel_edges = 0;
            ax->max_tbl_idx = (uint32_t)(SPEED_TABLE_SIZE - 1);
            if (done < target_accel) ax->phase = (int8_t)AXIS_ACCEL;
            else if (ax->const_edges > 0) ax->phase = (int8_t)AXIS_CONSTANT;
            else ax->phase = (int8_t)AXIS_DECEL;
        }
        ax->total_edges = new_total;
        ax->edge_count  = done;
        ax->phase_start = done;
    }
}

/*========== ISR edge processor ==========*/
static inline uint32_t ISR_ProcessEdge(Axis_t *ax)
{
    uint32_t odr = ax->pul_port->ODR;
    if (odr & ax->pul_pin)
        ax->pul_port->BSRRH = ax->pul_pin;
    else
        ax->pul_port->BSRRL = ax->pul_pin;

    ax->edge_count++;
    int32_t rel = ax->edge_count - ax->phase_start;

    if (ax->phase == (int8_t)AXIS_ACCEL && rel >= ax->accel_edges)
    {
        ax->phase_start = ax->edge_count;
        ax->phase = (ax->const_edges > 0) ? (int8_t)AXIS_CONSTANT : (int8_t)AXIS_DECEL;
        rel = 0;
    }
    if (ax->phase == (int8_t)AXIS_CONSTANT && rel >= ax->const_edges)
    {
        ax->phase_start = ax->edge_count;
        ax->phase = (int8_t)AXIS_DECEL;
        rel = 0;
    }

    uint32_t tbl_idx;
    if (ax->phase == (int8_t)AXIS_ACCEL)
    {
        if (ax->accel_edges > 0)
            tbl_idx = (uint32_t)rel * ax->max_tbl_idx / (uint32_t)ax->accel_edges;
        else tbl_idx = ax->max_tbl_idx;
        if (tbl_idx > ax->max_tbl_idx) tbl_idx = ax->max_tbl_idx;
    }
    else if (ax->phase == (int8_t)AXIS_CONSTANT)
        tbl_idx = (uint32_t)(SPEED_TABLE_SIZE - 1);
    else
    {
        int32_t remaining = ax->decel_edges - rel;
        if (ax->decel_edges > 0 && remaining >= 0)
            tbl_idx = (uint32_t)remaining * ax->max_tbl_idx / (uint32_t)ax->decel_edges;
        else tbl_idx = 0;
        if (tbl_idx > ax->max_tbl_idx) tbl_idx = ax->max_tbl_idx;
    }

    if (ax->edge_count & 1U)
        ax->current_deg += (float)ax->dir_sign * ax->step_deg;

    if (ax->edge_count >= ax->total_edges)
    {
        ax->current_deg = ax->target_deg;
        ax->run = 0; ax->phase = AXIS_IDLE;
        return 0;
    }
    return PULSE_TIMER->CNT + (uint32_t)g_speed_table[tbl_idx];
}

/*========== TIM2 IRQ ==========*/
void PULSE_TIMER_IRQHandler(void)
{
    uint8_t yaw_done = 0, pitch_done = 0;

    if (TIM_GetITStatus(PULSE_TIMER, YAW_CCR_INT) != RESET)
    {
        TIM_ClearITPendingBit(PULSE_TIMER, YAW_CCR_INT);
        if (g_yaw.run)
        {
            uint32_t next = ISR_ProcessEdge(&g_yaw);
            if (next) PULSE_TIMER->CCR3 = next;
            else { TIM_ITConfig(PULSE_TIMER, YAW_CCR_INT, DISABLE); yaw_done = 1; }
        }
    }
    if (TIM_GetITStatus(PULSE_TIMER, PITCH_CCR_INT) != RESET)
    {
        TIM_ClearITPendingBit(PULSE_TIMER, PITCH_CCR_INT);
        if (g_pitch.run)
        {
            uint32_t next = ISR_ProcessEdge(&g_pitch);
            if (next) PULSE_TIMER->CCR4 = next;
            else { TIM_ITConfig(PULSE_TIMER, PITCH_CCR_INT, DISABLE); pitch_done = 1; }
        }
    }
    if ((yaw_done && !g_pitch.run) || (pitch_done && !g_yaw.run))
        g_motion_done_flag = 1;
}

/*========== Init ==========*/
void YawPitch_Init(void)
{
    GPIO_InitTypeDef  gpio;
    TIM_TimeBaseInitTypeDef  tim_base;
    TIM_OCInitTypeDef tim_oc;
    NVIC_InitTypeDef  nvic;

    RCC_AHB1PeriphClockCmd(YAW_PUL_CLK | PITCH_PUL_CLK | YAW_DIR_CLK | PITCH_DIR_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(PULSE_TIMER_CLK, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Pin   = YAW_DIR_PIN;
    GPIO_Init(YAW_DIR_PORT, &gpio);
    YAW_DIR_PORT->BSRRH = YAW_DIR_PIN;
    gpio.GPIO_Pin   = PITCH_DIR_PIN;
    GPIO_Init(PITCH_DIR_PORT, &gpio);
    PITCH_DIR_PORT->BSRRH = PITCH_DIR_PIN;

    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    gpio.GPIO_Pin   = YAW_PUL_PIN;
    GPIO_Init(YAW_PUL_PORT, &gpio);
    YAW_PUL_PORT->BSRRH = YAW_PUL_PIN;
    gpio.GPIO_Pin   = PITCH_PUL_PIN;
    GPIO_Init(PITCH_PUL_PORT, &gpio);
    PITCH_PUL_PORT->BSRRH = PITCH_PUL_PIN;

    TIM_TimeBaseStructInit(&tim_base);
    tim_base.TIM_Prescaler     = PULSE_TIMER_PRESCALER;
    tim_base.TIM_CounterMode   = TIM_CounterMode_Up;
    tim_base.TIM_Period        = 0xFFFFFFFF;
    tim_base.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(PULSE_TIMER, &tim_base);

    TIM_OCStructInit(&tim_oc);
    tim_oc.TIM_OCMode      = TIM_OCMode_Timing;
    tim_oc.TIM_Pulse       = 0;
    tim_oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC3Init(PULSE_TIMER, &tim_oc);
    TIM_OC4Init(PULSE_TIMER, &tim_oc);
    TIM_OC3PreloadConfig(PULSE_TIMER, TIM_OCPreload_Disable);
    TIM_OC4PreloadConfig(PULSE_TIMER, TIM_OCPreload_Disable);
    TIM_ITConfig(PULSE_TIMER, YAW_CCR_INT,   DISABLE);
    TIM_ITConfig(PULSE_TIMER, PITCH_CCR_INT, DISABLE);
    TIM_ClearITPendingBit(PULSE_TIMER, YAW_CCR_INT | PITCH_CCR_INT);

    nvic.NVIC_IRQChannel                   = PULSE_TIMER_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(PULSE_TIMER, ENABLE);
    BuildSpeedTable();
    memset(&g_yaw,   0, sizeof(g_yaw));
    memset(&g_pitch, 0, sizeof(g_pitch));

    g_yaw.pul_port  = YAW_PUL_PORT;  g_yaw.pul_pin   = YAW_PUL_PIN;
    g_yaw.dir_port  = YAW_DIR_PORT;  g_yaw.dir_pin   = YAW_DIR_PIN;
    g_yaw.dir_level = (YAW_DIR_POSITIVE) ? Bit_SET : Bit_RESET;
    g_yaw.step_deg  = 360.0f / (float)STEPS_PER_REV;

    g_pitch.pul_port  = PITCH_PUL_PORT; g_pitch.pul_pin   = PITCH_PUL_PIN;
    g_pitch.dir_port  = PITCH_DIR_PORT; g_pitch.dir_pin   = PITCH_DIR_PIN;
    g_pitch.dir_level = (PITCH_DIR_POSITIVE) ? Bit_SET : Bit_RESET;
    g_pitch.step_deg  = 360.0f / (float)STEPS_PER_REV;

    g_done_cb = NULL; g_motion_done_flag = 0;
}

/*========== Motion control ==========*/
void YawPitch_SetHome(void)
{
    __disable_irq();
    g_yaw.current_deg = 0.0f;   g_yaw.target_deg = 0.0f;
    g_pitch.current_deg = 0.0f; g_pitch.target_deg = 0.0f;
    __enable_irq();
}

void YawPitch_GetCurrent(float *yaw_deg, float *pitch_deg)
{
    __disable_irq();
    *yaw_deg = g_yaw.current_deg; *pitch_deg = g_pitch.current_deg;
    __enable_irq();
}

void YawPitch_MoveTo(float yaw_deg, float pitch_deg)
{
    int16_t y10 = ClampAngle(yaw_deg,   YAW_LIMIT_MIN_DEG10,   YAW_LIMIT_MAX_DEG10);
    int16_t p10 = ClampAngle(pitch_deg, PITCH_LIMIT_MIN_DEG10, PITCH_LIMIT_MAX_DEG10);
    float yt = (float)y10 * 0.1f, pt = (float)p10 * 0.1f;

    __disable_irq();

    float   y_delta = yt - g_yaw.current_deg;
    int8_t  y_dir   = (y_delta >= 0.0f) ? 1 : -1;
    g_yaw.target_deg  = yt;
    g_yaw.total_edges = AngleToEdges(y_delta);
    if ((y_dir > 0) ^ (g_yaw.dir_level == Bit_RESET))
        GPIO_SetBits(YAW_DIR_PORT, YAW_DIR_PIN);
    else GPIO_ResetBits(YAW_DIR_PORT, YAW_DIR_PIN);
    uint8_t yaw_was_running = g_yaw.run;
    PlanMotion(&g_yaw, y_dir, yaw_was_running);

    float   p_delta = pt - g_pitch.current_deg;
    int8_t  p_dir   = (p_delta >= 0.0f) ? 1 : -1;
    g_pitch.target_deg  = pt;
    g_pitch.total_edges = AngleToEdges(p_delta);
    if ((p_dir > 0) ^ (g_pitch.dir_level == Bit_RESET))
        GPIO_SetBits(PITCH_DIR_PORT, PITCH_DIR_PIN);
    else GPIO_ResetBits(PITCH_DIR_PORT, PITCH_DIR_PIN);
    uint8_t pitch_was_running = g_pitch.run;
    PlanMotion(&g_pitch, p_dir, pitch_was_running);

    if (g_yaw.run && !yaw_was_running)
    {
        uint32_t now = PULSE_TIMER->CNT;
        PULSE_TIMER->CCR3 = now + g_speed_table[0];
        TIM_ITConfig(PULSE_TIMER, YAW_CCR_INT, ENABLE);
    }
    if (g_pitch.run && !pitch_was_running)
    {
        uint32_t now = PULSE_TIMER->CNT;
        PULSE_TIMER->CCR4 = now + g_speed_table[0];
        TIM_ITConfig(PULSE_TIMER, PITCH_CCR_INT, ENABLE);
    }
    g_motion_done_flag = (!g_yaw.run && !g_pitch.run) ? 1 : 0;
    __enable_irq();
}

/*========== Status & control ==========*/
uint8_t YawPitch_IsMoving(void) { return (g_yaw.run || g_pitch.run) ? 1U : 0U; }

void YawPitch_EmergencyStop(void)
{
    __disable_irq();
    HaltAxis(&g_yaw, YAW_CCR_INT); HaltAxis(&g_pitch, PITCH_CCR_INT);
    g_motion_done_flag = 1;
    __enable_irq();
}

void YawPitch_SetMotionDoneCallback(MotionDoneCallback cb) { g_done_cb = cb; }

/*========== Poll ==========*/
void YawPitch_Poll(void)
{
    if (g_motion_done_flag)
    {
        g_motion_done_flag = 0;
        if (g_done_cb != NULL) g_done_cb();
    }
}

/*========== Test routine ==========*/
#define TEST_STEPS  5
static const float g_test_targets[TEST_STEPS][2] = {
    { 30.0f, 0.0f}, {-30.0f, 0.0f}, {0.0f, 20.0f}, {0.0f, -20.0f}, {0.0f, 0.0f}
};
static int8_t g_test_step = -1;

static void TestCb(void)
{
    if (g_test_step < 0) return;
    g_test_step++;
    if (g_test_step >= TEST_STEPS) { g_test_step = -1; g_done_cb = NULL; }
}

void YawPitch_TestRoutine(void)
{
    if (g_test_step < 0) { g_test_step = 0; YawPitch_MoveTo(g_test_targets[0][0], g_test_targets[0][1]); YawPitch_SetMotionDoneCallback(TestCb); return; }
    if (g_test_step >= TEST_STEPS) return;
    if (YawPitch_IsMoving()) return;
    YawPitch_MoveTo(g_test_targets[g_test_step][0], g_test_targets[g_test_step][1]);
}
