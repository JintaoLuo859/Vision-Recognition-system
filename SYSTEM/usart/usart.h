#ifndef __USART_H
#define __USART_H
#include "stdio.h"
#include "stm32f4xx_conf.h"
#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
// MaixVision 赛题一 — 10字节定长帧串口通信协议
//
// 帧格式（小端序，共10字节）：
//   Byte 0:     帧头1    0x55
//   Byte 1:     帧头2    0xAA
//   Byte 2:     CMD      命令字（0x01=识别数字）
//   Byte 3~7:   D0~D4    数据载荷（5字节，CMD=0x01时 D0=真实数字1~8）
//   Byte 8:     CRC      校验和 = (CMD + D0 + D1 + D2 + D3 + D4) & 0xFF
//   Byte 9:     帧尾     0x0A
//////////////////////////////////////////////////////////////////////////////////

#define USART_REC_LEN           200     // 保留兼容
#define EN_USART1_RX            1       // USART1 接收使能

/*
 * 调试打印开关：0=静默(仅二进制), 1=printf 输出到 USART1
 * 编译级控制，fputc 空函数体零开销
 */
#define ENABLE_DEBUG_PRINT      0

/* ---- 二进制帧协议常量 ---- */
#define VISION_FRAME_LEN        10
#define VISION_HEAD1            0x55
#define VISION_HEAD2            0xAA
#define VISION_TAIL             0x0A
#define VISION_CMD_DIGIT        0x01    // 命令字：识别数字结果

/* ---- 解析后的视觉帧数据结构 ---- */
#define VISION_DATA_LEN   11            // 载荷字节数（v2 16字节帧协议）
typedef struct {
    uint8_t cmd;                        // 命令字
    uint8_t data[VISION_DATA_LEN];      // 数据载荷 p0~p10
    volatile uint8_t fresh;             // 新数据标志：1=有新的有效帧待处理
} vision_frame_t;

extern vision_frame_t g_vision_frame;   // 全局解析结果（中断写入，主循环读取）

/* ---- 保留兼容声明 ---- */
extern u8  USART_RX_BUF[USART_REC_LEN];
extern u16 USART_RX_STA;

void uart_init(u32 bound);

/*
 * 发送二进制字节数组（纯硬件层操作，无关 printf）。
 * 每字节前等待 TXE，循环结束后等待 TC 确保最后一字节完全移出。
 */
void USART1_SendBinaryFrame(uint8_t *data, uint16_t len);

#endif
