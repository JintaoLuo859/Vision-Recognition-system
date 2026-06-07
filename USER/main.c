/**
 * MaixVision 赛题一 — STM32F407 串口接收 & LCD 显示 & 蜂鸣器 (FSMC版)
 *
 * 功能：
 *   1. USART1 中断接收 MaixCAM 发送的 10 字节定长帧
 *      (55 AA CMD D0 D1 D2 D3 D4 CRC 0A)
 *   2. 解析数字识别结果 (CMD=0x01, D0=真实数字)
 *   3. 在 LCD 上显示识别结果，同值只显示一次（去重）
 *   4. 数字识别成功后蜂鸣器响 200ms 提示音
 *
 * 与 SPI 版的主要差异：
 *   - LCD 通过 FSMC 16位并行总线驱动（地址映射访问，速度更快）
 *   - LCD 显示函数使用全局 POINT_COLOR 而非传参指定颜色
 *   - LED 使用 LED0 (PA6) 而非 LED2
 *   - 无 GBK 字库，全部使用 ASCII 英文显示
 *   - 新增蜂鸣器提示
 */

#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "led.h"
#include "lcd.h"
#include "bsp_buzzer.h"             // 蜂鸣器驱动（含 g_ulSystemTick 时基）


/* ---- 主循环节拍（毫秒），约 100Hz ---- */
#define MAIN_LOOP_TICK_MS   10


/* ===================================================================
 * 主函数
 *
 * 去重机制：last_digit 记录上次显示的数字
 *   - 首次识别：last_digit=0xFF, digit!=0xFF → 更新 LCD + 蜂鸣器
 *   - 同值重复：digit==last_digit → 跳过（避免 10Hz 持续刷新闪烁）
 *   - 数字变化：digit!=last_digit → 更新 LCD + 蜂鸣器
 *
 * 初始化顺序（严格）：
 *   delay_init → uart_init → LED_Init → LCD_Init → Buzzer_Init
 *                                       ↑                 ↑
 *                        依赖 polling 延迟   切换 SysTick 为中断模式
 *                        (delay_ms 可用)     (此后需用 g_ulSystemTick)
 * =================================================================== */
int main(void)
{
    uint8_t last_digit = 0xFF;          // 上次显示的数字（0xFF=无效初始值）

    /* ---- 阶段一：硬件初始化（使用 polling 模式 delay） ---- */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    delay_init(168);            // SysTick: 168MHz / 8 = 21MHz polling 基准
    uart_init(115200);          // USART1: 115200bps, RXNE 中断使能
    LED_Init();                 // LED 初始化 (LED0=PA6, LED1=PA7)
    LCD_Init();                 // LCD FSMC 初始化 (240×320) — 内部依赖 delay_ms

    /* ---- 阶段二：蜂鸣器初始化（⚠ 必须放在 LCD_Init 之后） ---- */
    // Buzzer_Init 内部会调用 SysTick_TickInit，将 SysTick 从 polling 模式
    // 切换为 1ms 周期中断模式。此后 delay_ms/delay_us 不再可用。
    Buzzer_Init();              // PF8 推挽输出 + SysTick 1ms 中断使能

    /* ---- 阶段三：初始等待界面（纯英文，无需 GBK 字库） ---- */
    LCD_Clear(WHITE);

    POINT_COLOR = MAGENTA;
    LCD_ShowString(48, 32, 210, 24, 24, (u8 *)"MaixVision");

    POINT_COLOR = BLUE;
    LCD_ShowString(24, 80, 200, 16, 16, (u8 *)"Q1: Digit Identify");

    POINT_COLOR = GRAY;
    LCD_ShowString(24, 110, 200, 16, 12, (u8 *)"Waiting for Data...");

    LED0 = 0;                   // 初始化 LED 熄灭

    /* ===================================================================
     * 主循环 — 轮询 g_vision_frame.fresh + 非阻塞蜂鸣器处理
     *
     * 时序：
     *   MaixCAM 以 10Hz (每 100ms) 发送数字帧
     *   主循环以 ~100Hz (10ms 节拍) 轮询，不会丢帧
     *   Buzzer_Process 每循环调用一次，自动管理鸣叫时长
     *
     * 注意：delay_ms 在此阶段不可用（SysTick 已切换为中断模式），
     *       使用 g_ulSystemTick 差值实现节拍控制。
     * =================================================================== */
    while (1)
    {
        uint32_t tick_start = g_ulSystemTick;   // 记录本轮起始时刻

        /* ---- ① 处理收到的视觉数据帧 ---- */
        if (g_vision_frame.fresh)
        {
            // 快照数据，再清除标志（防止中断覆盖）
            uint8_t cmd   = g_vision_frame.cmd;
            uint8_t data0 = g_vision_frame.data[0];
            g_vision_frame.fresh = 0;

            switch (cmd)
            {
            case VISION_CMD_DIGIT:          // CMD = 0x01 → 数字识别结果
            {
                uint8_t digit = data0;

                /* 去重：只有数字变化时才更新 LCD + 蜂鸣器 */
                if (digit != last_digit && digit >= 1 && digit <= 8)
                {
                    last_digit = digit;

                    /* 擦除上次结果区域 */
                    LCD_Fill(24, 120, 216, 200, WHITE);

                    /* 绘制新结果 */
                    POINT_COLOR = BLUE;
                    LCD_ShowString(24, 130, 200, 16, 16, (u8 *)"Result:");

                    POINT_COLOR = RED;
                    LCD_ShowNum(100, 160, digit, 1, 24);

                    /* LED + 蜂鸣器 双重提示 */
                    LED0 = !LED0;
                    Buzzer_Set_Beep(200);           // 鸣叫 200ms
                }
                break;
            }

            default:
                break;      // 未知命令，静默忽略
            }
        }

        /* ---- ② 非阻塞蜂鸣器倒计时处理（核心！每次循环必调） ---- */
        Buzzer_Process();

        /* ---- ③ 主循环节拍：等待 ~10ms 后再进入下一轮 ---- */
        // 用 g_ulSystemTick 实现非阻塞延时（delay_ms 在此阶段不可用）
        while ((g_ulSystemTick - tick_start) < MAIN_LOOP_TICK_MS)
        {
            // 等待期间也可以继续处理蜂鸣器（使关闭时机更精确）
        }
    }
}
