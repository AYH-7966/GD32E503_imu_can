#ifndef BSP_USART_H
#define BSP_USART_H

#include <stdint.h>

/* 初始化 USART1：PA2/TX、PA3/RX，AF0；460800 波特率，8 位数据、1 位停止位、无校验。 */
void bsp_usart_init(void);
/* 仅供 USART1 中断入口调用：读取硬件字节、处理错误并写入环形缓存，不解析协议。 */
void bsp_usart_irq_handler(void);
/*
 * 由主循环调用，data 指向用于保存一个字节的有效地址。
 * 返回 1：*data 已更新；0：缓存为空；-1：清除了不连续的接收数据，需要重置协议解析。
 * 返回 0 或 -1 时不要使用 *data，它没有被本次调用更新。
 */
int bsp_usart_read_byte(uint8_t *data);

/* 硬件错误事件次数：接收溢出、噪声、帧错误或校验错误；一次处理只累加一次。 */
extern volatile uint32_t g_usart_rx_errors;
/* 软件环形缓存已满、无法保存当前字节的次数，区别于 USART 硬件接收溢出。 */
extern volatile uint32_t g_usart_rx_overflows;
/* 无硬件错误的接收字节数，包含因软件缓存满而未能保存的字节。 */
extern volatile uint32_t g_usart_rx_bytes;

#endif
