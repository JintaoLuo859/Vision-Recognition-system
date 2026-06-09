#include "sys.h"
#include "usart.h"

//////////////////////////////////////////////////////////////////////////////////
// MaixVision 赛题一 — STM32F4 USART1 驱动 (FSMC版)
//
// 功能：
//   1. printf 重定向到 USART1（调试用，lcd.c 初始化时打印 LCD ID）
//   2. 中断接收状态机：解析 10 字节定长帧协议
//      55 AA CMD D0 D1 D2 D3 D4 CRC 0A
//////////////////////////////////////////////////////////////////////////////////

/*
 * printf 重定向 — 由 ENABLE_DEBUG_PRINT 宏在编译级控制
 *
 *   ENABLE_DEBUG_PRINT = 1 → printf 正常输出到 USART1 TX (PA9)
 *   ENABLE_DEBUG_PRINT = 0 → fputc 空函数体，零串口输出
 *
 * 与 task_send_frame / USART1_SendBinaryFrame 的独立性：
 *   这两个二进制发送函数直接调用 USART_SendData，完全绕过 fputc，
 *   不受本开关影响。
 */
#pragma import(__use_no_semihosting)
struct __FILE { int handle; };
FILE __stdout;
void _sys_exit(int x) { x = x; }

int fputc(int ch, FILE *f)
{
#if ENABLE_DEBUG_PRINT == 1
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {}
    USART_SendData(USART1, (uint8_t)ch);
#else
    (void)ch;
    (void)f;
#endif
    return ch;
}


/*
 * USART1_SendBinaryFrame — 发送二进制字节数组
 *
 * 使用 StdPeriph API，每字节前阻塞等待 TXE，全部发送完后等待 TC。
 * 每个等待循环均有超时保护（cnt 计数器），防止硬件异常导致死循环。
 */
void USART1_SendBinaryFrame(uint8_t *data, uint16_t len)
{
    uint16_t i;
    volatile uint32_t cnt;

    for (i = 0U; i < len; i++)
    {
        cnt = 0xFFFFFU;
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET && cnt > 0U) { cnt--; }
        USART_SendData(USART1, data[i]);
    }

    /* 等待最后一字节完全移出 */
    cnt = 0xFFFFFU;
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET && cnt > 0U) { cnt--; }
}


/* ===================================================================
 * 二进制帧协议 — 字节级中断状态机
 * =================================================================== */

// 状态枚举（v2 扩展：支持 11 字节载荷的 16 字节帧）
enum {
    S_WAIT_HEAD1 = 0,   // 等待帧头 0x55
    S_WAIT_HEAD2,       // 等待帧头 0xAA
    S_WAIT_CMD,         // 接收命令字
    S_DATA_0,  S_DATA_1,  S_DATA_2,  S_DATA_3,  S_DATA_4,
    S_DATA_5,  S_DATA_6,  S_DATA_7,  S_DATA_8,  S_DATA_9,  S_DATA_10,
    S_CHECKSUM,         // 校验 CRC
    S_TAIL,             // 等待帧尾 0x0A
};

// 状态机内部变量
static uint8_t  rx_state     = S_WAIT_HEAD1;
static uint8_t  rx_checksum  = 0;
static uint8_t  rx_cmd       = 0;
static uint8_t  rx_data[VISION_DATA_LEN] = {0};

// 全局解析结果（主循环读取）
vision_frame_t g_vision_frame = {0};


/* ---- 保留兼容变量 ---- */
#if EN_USART1_RX
u8  USART_RX_BUF[USART_REC_LEN];
u16 USART_RX_STA = 0;
#endif


/* ===================================================================
 * uart_init — 初始化 USART1 + GPIO + NVIC
 * =================================================================== */
void uart_init(u32 bound)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9,  GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = bound;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_Cmd(USART1, ENABLE);
    USART_ClearFlag(USART1, USART_FLAG_TC);

#if EN_USART1_RX
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 3;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    rx_state    = S_WAIT_HEAD1;
    rx_checksum = 0;
#endif
}


/* ===================================================================
 * USART1_IRQHandler — 字节级状态机（单字节/单中断，无阻塞）
 * =================================================================== */
void USART1_IRQHandler(void)
{
    uint8_t byte;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        byte = USART_ReceiveData(USART1);

        switch (rx_state)
        {
        case S_WAIT_HEAD1:
            if (byte == VISION_HEAD1)
                rx_state = S_WAIT_HEAD2;
            break;

        case S_WAIT_HEAD2:
            if (byte == VISION_HEAD2)
                rx_state = S_WAIT_CMD;
            else if (byte != VISION_HEAD1)  // 乱码 → 复位
                rx_state = S_WAIT_HEAD1;
            // 收到 0x55 → 保持 HEAD2（帧头重叠容错）
            break;

        case S_WAIT_CMD:
            rx_cmd      = byte;
            rx_checksum = byte;
            rx_state    = S_DATA_0;
            break;

        case S_DATA_0:  rx_data[0]  = byte; rx_checksum += byte; rx_state = S_DATA_1;  break;
        case S_DATA_1:  rx_data[1]  = byte; rx_checksum += byte; rx_state = S_DATA_2;  break;
        case S_DATA_2:  rx_data[2]  = byte; rx_checksum += byte; rx_state = S_DATA_3;  break;
        case S_DATA_3:  rx_data[3]  = byte; rx_checksum += byte; rx_state = S_DATA_4;  break;
        case S_DATA_4:  rx_data[4]  = byte; rx_checksum += byte; rx_state = S_DATA_5;  break;
        case S_DATA_5:  rx_data[5]  = byte; rx_checksum += byte; rx_state = S_DATA_6;  break;
        case S_DATA_6:  rx_data[6]  = byte; rx_checksum += byte; rx_state = S_DATA_7;  break;
        case S_DATA_7:  rx_data[7]  = byte; rx_checksum += byte; rx_state = S_DATA_8;  break;
        case S_DATA_8:  rx_data[8]  = byte; rx_checksum += byte; rx_state = S_DATA_9;  break;
        case S_DATA_9:  rx_data[9]  = byte; rx_checksum += byte; rx_state = S_DATA_10; break;
        case S_DATA_10: rx_data[10] = byte; rx_checksum += byte; rx_state = S_CHECKSUM; break;

        case S_CHECKSUM:
            rx_state = (byte == (rx_checksum & 0xFF)) ? S_TAIL : S_WAIT_HEAD1;
            break;

        case S_TAIL:
            if (byte == VISION_TAIL)
            {
                uint8_t di;
                g_vision_frame.cmd = rx_cmd;
                for (di = 0U; di < VISION_DATA_LEN; di++)
                    g_vision_frame.data[di] = rx_data[di];
                g_vision_frame.fresh = 1;
            }
            rx_state = S_WAIT_HEAD1;
            break;

        default:
            rx_state = S_WAIT_HEAD1;
            break;
        }
    }
}
