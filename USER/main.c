/**
 * MaixVision 赛题一 — STM32F407 串口接收 & LCD 显示 (FSMC版)
 *
 * 功能：
 *   1. USART1 中断接收 MaixCAM 发送的 10 字节定长帧
 *      (55 AA CMD D0 D1 D2 D3 D4 CRC 0A)
 *   2. 解析数字识别结果 (CMD=0x01, D0=真实数字)
 *   3. 在 LCD 上显示识别结果，同值只显示一次，不重复刷新
 *
 * 与 SPI 版的主要差异：
 *   - LCD 通过 FSMC 16位并行总线驱动（地址映射访问，速度更快）
 *   - LCD 显示函数使用全局 POINT_COLOR 而非传参指定颜色
 *   - LED 使用 LED0 (PA6) 而非 LED2
 *   - 无 GBK 字库，全部使用 ASCII 英文显示
 */

#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "led.h"
#include "lcd.h"


/* ===================================================================
 * 主函数
 *
 * 去重机制：last_digit 记录上次显示的数字
 *   - 首次识别：last_digit=0xFF, digit!=0xFF → 更新 LCD
 *   - 同值重复：digit==last_digit → 跳过（避免 10Hz 持续刷新闪烁）
 *   - 数字变化：digit!=last_digit → 更新 LCD
 * =================================================================== */
int main(void)
{
    uint8_t last_digit = 0xFF;          // 上次显示的数字（0xFF=无效初始值）

    /* ---- 硬件初始化 ---- */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);  // 2位抢占, 2位响应

    delay_init(168);            // SysTick: 168MHz / 8 = 21MHz 基准
    uart_init(115200);          // USART1: 115200bps, RXNE 中断使能
    LED_Init();                 // LED 初始化 (LED0=PA6, LED1=PA7)
    LCD_Init();                 // LCD FSMC 初始化 (240×320)

    /* ---- 初始等待界面（纯英文，无需 GBK 字库） ---- */
    LCD_Clear(WHITE);

    POINT_COLOR = MAGENTA;      // 设置画笔颜色（FSMC 版 LCD API 使用全局变量）
    LCD_ShowString(48, 32, 210, 24, 24, (u8 *)"MaixVision");

    POINT_COLOR = BLUE;
    LCD_ShowString(24, 80, 200, 16, 16, (u8 *)"Q1: Digit Identify");

    POINT_COLOR = GRAY;
    LCD_ShowString(24, 110, 200, 16, 12, (u8 *)"Waiting for Data...");

    LED0 = 0;                   // 初始化 LED 熄灭

    /* ===================================================================
     * 主循环 — 轮询 g_vision_frame.fresh
     *
     * 时序说明：
     *   MaixCAM 以 10Hz (每 100ms) 持续发送数字帧
     *   STM32 中断收到有效帧后设置 g_vision_frame.fresh = 1
     *   主循环在 delay_ms(10) 的间歇中检查该标志（~100Hz 轮询）
     *   比发送频率高 10 倍，不会丢帧
     * =================================================================== */
    while (1)
    {
        /* ---- 检查是否有新的有效帧 ---- */
        if (g_vision_frame.fresh)
        {
            /*
             * 先复制数据到局部变量，再清除 fresh 标志。
             * 避免在读取过程中中断覆盖全局结构体。
             *
             * 注意：若中断恰好在快照和清除之间写入新帧，该帧的
             * fresh 标志会被错误清零。但 MaixCAM 以 10Hz 持续发送，
             * 丢失的帧在 100ms 后被下一帧自动补偿。
             */
            uint8_t cmd   = g_vision_frame.cmd;
            uint8_t data0 = g_vision_frame.data[0];
            g_vision_frame.fresh = 0;       // 快照完成，安全清除

            /* ---- 命令分支处理 ---- */
            switch (cmd)
            {
            case VISION_CMD_DIGIT:          // CMD = 0x01 → 数字识别结果
            {
                uint8_t digit = data0;              // D0 = 真实数字 1~8

                /* 去重：只有数字变化时才刷新 LCD */
                if (digit != last_digit && digit >= 1 && digit <= 8)
                {
                    last_digit = digit;

                    /* 擦除上次结果区域 (y=120 ~ y=200) */
                    LCD_Fill(24, 120, 216, 200, WHITE);

                    /* 绘制新结果 — 使用 POINT_COLOR 全局变量指定颜色 */
                    POINT_COLOR = BLUE;
                    LCD_ShowString(24, 130, 200, 16, 16, (u8 *)"Result:");

                    POINT_COLOR = RED;
                    LCD_ShowNum(100, 160, digit, 1, 24);  // FSMC版无 color 参数

                    /* LED 状态指示：收到新数字 */
                    LED0 = !LED0;
                }
                break;
            }

            default:
                // 未知命令字，静默忽略（预留其他 CMD 扩展）
                break;
            }
        }

        delay_ms(10);   // 主循环节拍 ~100Hz
    }
}
