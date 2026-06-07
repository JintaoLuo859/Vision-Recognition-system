#include "servo.h"

/* 定时器 1us 计数，20ms 周期。 */
#define SERVO_TIMER_PRESCALER        (84 - 1)
#define SERVO_TIMER_PERIOD_US        (20000 - 1)

static int g_top_current_angle = SERVO_TOP_DEFAULT_ANGLE;
static int g_top_target_angle  = SERVO_TOP_DEFAULT_ANGLE;
static int g_base_current_speed = SERVO_BASE_DEFAULT_SPEED;
static int g_base_target_speed  = SERVO_BASE_DEFAULT_SPEED;

static int Servo_LimitInt(int value, int min_value, int max_value)
{
    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}

static uint16_t Servo_TopAngleToPulseUs(int angle)
{
    int pulse;

    /* 先做安全角度限幅，防止装上云台后打到机械结构。 */
    angle = Servo_LimitInt(angle, SERVO_TOP_SAFE_ANGLE_MIN, SERVO_TOP_SAFE_ANGLE_MAX);

    /*
     * 按完整 0~180 度标定线性换算。
     * 注意：即使安全范围限制为 10~170 度，这里仍然用 180 作分母，
     * 这样 90 度仍然严格对应 1300us。
     */
    pulse = SERVO_TOP_PULSE_MIN_US +
            (angle - SERVO_TOP_ANGLE_MIN) *
            (SERVO_TOP_PULSE_MAX_US - SERVO_TOP_PULSE_MIN_US) /
            (SERVO_TOP_ANGLE_MAX - SERVO_TOP_ANGLE_MIN);

    return (uint16_t)pulse;
}

static uint16_t Servo_BaseSpeedToPulseUs(int speed_percent)
{
    int pulse;

    speed_percent = Servo_LimitInt(speed_percent,
                                   SERVO_BASE_SPEED_MIN,
                                   SERVO_BASE_SPEED_MAX);

    /*
     * 连续旋转舵机不是“角度控制”，而是“速度控制”：
     *   0      -> 1500us 停止
     *   +100   -> 2000us 正向最大速度
     *   -100   -> 1000us 反向最大速度
     */
    pulse = SERVO_BASE_PULSE_STOP_US + speed_percent * 5;

    return (uint16_t)Servo_LimitInt(pulse,
                                    SERVO_BASE_PULSE_MIN_US,
                                    SERVO_BASE_PULSE_MAX_US);
}

static void Servo_PWM_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);

    /* 顶部舵机：PA1 -> TIM2_CH2 */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM2);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 底部舵机：PB7 -> TIM4_CH2 */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_TIM4);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

static void Servo_PWM_Timer_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM4, ENABLE);

    /*
     * STM32F407 常用 168MHz 时钟配置下：
     * APB1 = 42MHz，APB1 定时器时钟 = 84MHz。
     * 84MHz / 84 = 1MHz，因此计数器每增加 1 就是 1us。
     */
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period = SERVO_TIMER_PERIOD_US;
    TIM_TimeBaseStructure.TIM_Prescaler = SERVO_TIMER_PRESCALER;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);

    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = Servo_TopAngleToPulseUs(SERVO_TOP_DEFAULT_ANGLE);
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM_OC2Init(TIM2, &TIM_OCInitStructure);
    TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);

    TIM_OCInitStructure.TIM_Pulse = Servo_BaseSpeedToPulseUs(SERVO_BASE_DEFAULT_SPEED);
    TIM_OC2Init(TIM4, &TIM_OCInitStructure);
    TIM_OC2PreloadConfig(TIM4, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM2, ENABLE);
    TIM_ARRPreloadConfig(TIM4, ENABLE);

    TIM_Cmd(TIM2, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
}

void Servo_Init(void)
{
    Servo_PWM_GPIO_Init();
    Servo_PWM_Timer_Init();

    g_top_current_angle = SERVO_TOP_DEFAULT_ANGLE;
    g_top_target_angle = SERVO_TOP_DEFAULT_ANGLE;
    g_base_current_speed = SERVO_BASE_DEFAULT_SPEED;
    g_base_target_speed = SERVO_BASE_DEFAULT_SPEED;

    TIM_SetCompare2(TIM2, Servo_TopAngleToPulseUs(g_top_current_angle));
    TIM_SetCompare2(TIM4, Servo_BaseSpeedToPulseUs(g_base_current_speed));
}

void Servo_Task(void)
{
    /* 顶部舵机平滑逼近目标角度。 */
    if (g_top_current_angle < g_top_target_angle)
    {
        g_top_current_angle += SERVO_TOP_STEP_DEG;
        if (g_top_current_angle > g_top_target_angle)
        {
            g_top_current_angle = g_top_target_angle;
        }
        TIM_SetCompare2(TIM2, Servo_TopAngleToPulseUs(g_top_current_angle));
    }
    else if (g_top_current_angle > g_top_target_angle)
    {
        g_top_current_angle -= SERVO_TOP_STEP_DEG;
        if (g_top_current_angle < g_top_target_angle)
        {
            g_top_current_angle = g_top_target_angle;
        }
        TIM_SetCompare2(TIM2, Servo_TopAngleToPulseUs(g_top_current_angle));
    }

    /* 底部连续旋转舵机平滑改变速度，避免突然加速。 */
    if (g_base_current_speed < g_base_target_speed)
    {
        g_base_current_speed += SERVO_BASE_STEP_PERCENT;
        if (g_base_current_speed > g_base_target_speed)
        {
            g_base_current_speed = g_base_target_speed;
        }
        TIM_SetCompare2(TIM4, Servo_BaseSpeedToPulseUs(g_base_current_speed));
    }
    else if (g_base_current_speed > g_base_target_speed)
    {
        g_base_current_speed -= SERVO_BASE_STEP_PERCENT;
        if (g_base_current_speed < g_base_target_speed)
        {
            g_base_current_speed = g_base_target_speed;
        }
        TIM_SetCompare2(TIM4, Servo_BaseSpeedToPulseUs(g_base_current_speed));
    }
}

void Servo_TopSetTargetAngle(int angle)
{
    g_top_target_angle = Servo_LimitInt(angle,
                                        SERVO_TOP_SAFE_ANGLE_MIN,
                                        SERVO_TOP_SAFE_ANGLE_MAX);
}

void Servo_TopSetAngleImmediately(int angle)
{
    g_top_current_angle = Servo_LimitInt(angle,
                                         SERVO_TOP_SAFE_ANGLE_MIN,
                                         SERVO_TOP_SAFE_ANGLE_MAX);
    g_top_target_angle = g_top_current_angle;
    TIM_SetCompare2(TIM2, Servo_TopAngleToPulseUs(g_top_current_angle));
}

int Servo_TopGetCurrentAngle(void)
{
    return g_top_current_angle;
}

int Servo_TopGetTargetAngle(void)
{
    return g_top_target_angle;
}

void Servo_BaseSetTargetSpeedPercent(int speed_percent)
{
    g_base_target_speed = Servo_LimitInt(speed_percent,
                                         SERVO_BASE_SPEED_MIN,
                                         SERVO_BASE_SPEED_MAX);
}

void Servo_BaseSetSpeedImmediately(int speed_percent)
{
    g_base_current_speed = Servo_LimitInt(speed_percent,
                                          SERVO_BASE_SPEED_MIN,
                                          SERVO_BASE_SPEED_MAX);
    g_base_target_speed = g_base_current_speed;
    TIM_SetCompare2(TIM4, Servo_BaseSpeedToPulseUs(g_base_current_speed));
}

void Servo_BaseStop(void)
{
    Servo_BaseSetTargetSpeedPercent(0);
}

int Servo_BaseGetCurrentSpeedPercent(void)
{
    return g_base_current_speed;
}

int Servo_BaseGetTargetSpeedPercent(void)
{
    return g_base_target_speed;
}
