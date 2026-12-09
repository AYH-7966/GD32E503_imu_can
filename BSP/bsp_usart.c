#include "bsp_usart.h"
#include "gd32f50x.h"

/* 缓存长度必须是 2 的幂，才能用按位与代替取模，实现索引回绕。 */
#define RX_BUFFER_SIZE 1024U
#define RX_BUFFER_MASK (RX_BUFFER_SIZE - 1U)

/* 接收中断写入字节，主循环读取字节；不用在中断中解析协议或等待 CAN。 */
static uint8_t rx_buffer[RX_BUFFER_SIZE];
/* head 指向下一个写入位置，由中断推进；tail 指向下一个读取位置，由主循环推进。 */
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
/* 中断置 1 表示接收流已不连续；主循环清缓存后清零，并通知协议层重新同步。 */
static volatile uint8_t rx_lost;
/* volatile 保证每次读取都访问内存；这些计数用于调试，分别统计硬件错误和软件缓存满。 */
volatile uint32_t g_usart_rx_errors;
volatile uint32_t g_usart_rx_overflows;
/* 无硬件错误的接收字节数；即使软件缓存已满，此计数也会增加，便于确认中断是否收到数据。 */
volatile uint32_t g_usart_rx_bytes;

/* 初始化板上 IMU 的串口：PA2 为 TX、PA3 为 RX，参数采用 YESENSE 默认 460800/8N1。 */
void bsp_usart_init(void)
{
    /* 先使能 GPIO 和串口时钟，随后才能配置对应寄存器。 */
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_USART1);
    /* GD32F503 的 PA2/PA3 使用 AF0；接收线空闲为高电平，配置内部上拉。 */
    gpio_af_set(GPIOA, GPIO_AF_0, GPIO_PIN_2 | GPIO_PIN_3);
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_2 | GPIO_PIN_3);
    /* TX 是输出，设置为推挽及较高输出速度；RX 不需要配置输出驱动。 */
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL3, GPIO_PIN_2);

    /* 清除串口旧配置，再设置 8 位数据、1 位停止位、无校验、无 RTS/CTS 流控。 */
    usart_deinit(USART1);
    usart_baudrate_set(USART1, 460800U);
    usart_word_length_set(USART1, USART_WL_8BIT);
    usart_stop_bit_set(USART1, USART_STB_1BIT);
    usart_parity_config(USART1, USART_PM_NONE);
    usart_hardware_flow_rts_config(USART1, USART_RTS_DISABLE);
    usart_hardware_flow_cts_config(USART1, USART_CTS_DISABLE);
    /* 收发通道均启用，但当前应用只接收 IMU 输出，没有下发配置指令。 */
    usart_transmit_config(USART1, USART_TRANSMIT_ENABLE);
    usart_receive_config(USART1, USART_RECEIVE_ENABLE);
    usart_enable(USART1);
    /* NVIC 允许 USART1 中断；RBNE 在收到字节时触发，ERR 用于处理接收错误。 */
    nvic_irq_enable(USART1_IRQn, 1U, 0U);
    usart_interrupt_enable(USART1, USART_INT_RBNE);
    usart_interrupt_enable(USART1, USART_INT_ERR);
}

/*
 * USART1 中断处理：取出一个硬件接收字节，写入环形缓存后立即返回。
 * 本函数只由 USART1_IRQHandler 调用；协议校验、数据换算和 CAN 发送在主循环完成。
 */
void bsp_usart_irq_handler(void)
{
    /* 先读 STAT0，保存这次中断的状态，后面的分支都基于同一份状态判断。 */
    uint32_t status = USART_STAT0(USART1);
    /*
     * 按位与提取四类硬件错误：
     * ORERR：上一字节尚未取走，又收到新字节，发生硬件接收溢出；
     * NERR：接收信号检测到噪声；FERR：帧格式错误，例如停止位异常；
     * PERR：奇偶校验错误。当前配置无校验，仍统一检查该状态位。
     * errors 非零表示至少出现一类错误，不是接收数据本身。
     */
    uint32_t errors = status & (USART_STAT0_ORERR | USART_STAT0_NERR |
                               USART_STAT0_FERR | USART_STAT0_PERR);
    uint8_t data;
    uint16_t next;

    /* RBNE 表示硬件数据寄存器有未读取字节；既无字节也无错误时，本函数无需处理。 */
    if((0U == (status & USART_STAT0_RBNE)) && (0U == errors)) {
        return;
    }
    /*
     * 前面已经读取 STAT0，这里再读 DATA，按硬件要求完成接收及错误标志的清除。
     * 即使发生错误，也要先读走数据，避免未清除的标志持续触发中断。
     * USART 配置为 8 位数据，因此只保留返回值的低 8 位。
     */
    data = (uint8_t)usart_data_receive(USART1);
    if(0U != errors) {
        /* 计数并丢弃当前字节；接收流可能已缺字节，不能继续拼接原来的协议帧。 */
        g_usart_rx_errors++;
        /* 主循环读到此标志后会清空缓存，并调用 yesense_reset() 重新寻找帧头。 */
        rx_lost = 1U;
        return;
    }

    g_usart_rx_bytes++;
    /* 计算写入后的索引；例如 head=1023 时，(1023+1)&1023 得到 0，回到缓存开头。 */
    next = (uint16_t)((rx_head + 1U) & RX_BUFFER_MASK);
    /*
     * next==tail 表示再写入就会追上读指针，缓存已满。
     * 特意保留一个空位置：head==tail 表示空，next==tail 表示满，实际容量为 1023 字节。
     * 这里不覆盖尚未读取的数据，只统计本次丢字节并通知主循环重新同步。
     */
    if(next == rx_tail) {
        g_usart_rx_overflows++;
        rx_lost = 1U;
        return;
    }
    /* 必须先把字节写到原 head 位置，再更新 head，让主循环看到新增的数据。 */
    rx_buffer[rx_head] = data;
    /* 数据内存屏障保证字节写入先于 head 的更新；它不关闭中断，也不等待协议处理。 */
    __DMB();
    rx_head = next;
}

/* 主循环每次取一个字节：1 为成功，0 为缓存空，-1 为接收中断报告过丢字节。 */
int bsp_usart_read_byte(uint8_t *data)
{
    if(0U != rx_lost) {
        /* 保存原中断屏蔽状态，稍后恢复原值，避免错误地打开调用前已经关闭的中断。 */
        uint32_t interrupt_state = __get_PRIMASK();
        /* 短暂关闭中断，保证清缓存和清 rx_lost 期间不会有接收中断插入。 */
        __disable_irq();
        /* tail 追到 head，相当于丢弃缓存里所有未读取字节，不修改缓存数组本身。 */
        rx_tail = rx_head;
        rx_lost = 0U;
        __set_PRIMASK(interrupt_state);
        /* 上层必须重置未完成的串口帧，而不是把丢字节前后的数据拼到一起。 */
        return -1;
    }
    /* 没有待读取字节时立即返回，主循环无需在串口接口里等待。 */
    if(rx_tail == rx_head) {
        return 0;
    }
    /* 先取出 tail 所指字节，之后才释放该位置给接收中断再次写入。 */
    *data = rx_buffer[rx_tail];
    /* 确保读取缓存的动作先于 tail 更新；中断看到新 tail 后才可复用已释放的位置。 */
    __DMB();
    rx_tail = (uint16_t)((rx_tail + 1U) & RX_BUFFER_MASK);
    return 1;
}
