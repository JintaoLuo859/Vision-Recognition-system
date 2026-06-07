/**
 ******************************************************************************
 * @file    key.c — Keil MDK 移植版（已修复 SysTick 冲突）
 * @brief   4x4 矩阵键盘 —— 逐行拉低扫描 + 消抖 + 防连击
 *
 * 注意：不使用 delay_us() — 该函数会关闭 SysTick，与 Buzzer_Init
 *       设置的 1ms 中断模式冲突。改用本地 __NOP 忙等待进行电平稳定。
 ******************************************************************************
 */

#include "key.h"

/*
 * 本地微秒级忙等待：纯 CPU 空转，不触碰任何外设寄存器。
 * 168MHz 下约 42 次 __NOP 循环 ≈ 1µs（含循环开销）。
 * 键盘扫描对延时精度不敏感，近似值即可。
 */
static void key_delay_us(volatile uint32_t us)
{
    while (us--)
    {
        volatile uint32_t i;
        for (i = 0U; i < 42U; i++)
        {
            __NOP();
        }
    }
}

typedef struct { GPIO_TypeDef* port; uint16_t pin; } RowPin;
typedef struct { GPIO_TypeDef* port; uint16_t pin; } ColPin;

static const RowPin s_rows[KEY_MATRIX_ROWS] = {
    {KEY_ROW1_PORT, KEY_ROW1_PIN}, {KEY_ROW2_PORT, KEY_ROW2_PIN},
    {KEY_ROW3_PORT, KEY_ROW3_PIN}, {KEY_ROW4_PORT, KEY_ROW4_PIN},
};
static const ColPin s_cols[KEY_MATRIX_COLS] = {
    {KEY_COL1_PORT, KEY_COL1_PIN}, {KEY_COL2_PORT, KEY_COL2_PIN},
    {KEY_COL3_PORT, KEY_COL3_PIN}, {KEY_COL4_PORT, KEY_COL4_PIN},
};

static uint8_t s_last_raw_key, s_prev_key, s_debounce_cnt;

void Key_Init(void)
{
    GPIO_InitTypeDef G;
    uint8_t i;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOC, ENABLE);

    G.GPIO_Mode  = GPIO_Mode_OUT;
    G.GPIO_OType = GPIO_OType_PP;
    G.GPIO_Speed = GPIO_Speed_2MHz;
    G.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    for (i = 0; i < KEY_MATRIX_ROWS; i++) {
        G.GPIO_Pin = s_rows[i].pin;
        GPIO_Init(s_rows[i].port, &G);
        GPIO_SetBits(s_rows[i].port, s_rows[i].pin);
    }

    G.GPIO_Mode  = GPIO_Mode_IN;
    G.GPIO_PuPd  = GPIO_PuPd_UP;
    for (i = 0; i < KEY_MATRIX_COLS; i++) {
        G.GPIO_Pin = s_cols[i].pin;
        GPIO_Init(s_cols[i].port, &G);
    }
    s_last_raw_key = KEY_NONE; s_prev_key = KEY_NONE; s_debounce_cnt = 0;
}

static void rows_all_high(void) {
    uint8_t i; for (i = 0; i < KEY_MATRIX_ROWS; i++)
        GPIO_SetBits(s_rows[i].port, s_rows[i].pin);
}
static void row_activate(uint8_t r) {
    uint8_t i; for (i = 0; i < KEY_MATRIX_ROWS; i++)
        (i == r) ? GPIO_ResetBits(s_rows[i].port, s_rows[i].pin)
                 : GPIO_SetBits(s_rows[i].port, s_rows[i].pin);
}
static uint8_t read_cols(void) {
    uint8_t bits = 0, i;
    for (i = 0; i < KEY_MATRIX_COLS; i++)
        if (GPIO_ReadInputDataBit(s_cols[i].port, s_cols[i].pin) == Bit_RESET)
            bits |= (1U << i);
    return bits;
}

uint8_t Key_Scan(void)
{
    uint8_t row, raw_key = KEY_NONE;

    for (row = 0; row < KEY_MATRIX_ROWS; row++) {
        uint8_t col_bits, col_idx;
        row_activate(row); key_delay_us(2U);   /* 不使用 delay_us：会关闭 SysTick */
        col_bits = read_cols();
        GPIO_SetBits(s_rows[row].port, s_rows[row].pin);
        if (col_bits) {
            for (col_idx = 0; col_idx < KEY_MATRIX_COLS; col_idx++)
                if (col_bits & (1U << col_idx))
                    { raw_key = (uint8_t)(row * 4 + col_idx + 1); break; }
            break;
        }
    }
    rows_all_high();

    if (raw_key == s_last_raw_key) {
        if (raw_key != KEY_NONE) {
            if (++s_debounce_cnt >= 2U && s_prev_key == KEY_NONE)
                { s_prev_key = raw_key; return raw_key; }
            return KEY_NONE;
        } else { s_debounce_cnt = 0; s_prev_key = KEY_NONE; }
    } else { s_debounce_cnt = 0; }
    s_last_raw_key = raw_key;
    return KEY_NONE;
}
