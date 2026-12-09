#include "bsp_canfd.h"
#include "gd32f50x.h"
#include <string.h>

volatile uint8_t g_canfd_forward_enabled;
volatile uint8_t g_canfd_stop_requested;
volatile uint32_t g_canfd_rx0_count;

/* 配置 CAN0 为 ISO CAN FD：仲裁段 1 Mbps、数据段 5 Mbps，两阶段采样点约 88.235%。 */
int bsp_canfd_init(void)
{
    /* 分别保存仲裁段、FD 数据段及发送延迟补偿配置，库函数会把参数写入硬件寄存器。 */
    can_parameter_struct nominal;
    can_fdframe_struct data;
    can_fd_tdc_struct compensation;

    /* 波特率由外设时钟、分频和每位 TQ 数共同决定；本组参数只适用于 85 MHz CAN 时钟。 */
    if(85000000U != rcu_clock_freq_get(CK_APB2)) {
        /* 切换内部 RC 或修改系统分频后，需重新核对时钟，不能照搬下面的位时序。 */
        return 0;
    }
    /* PB8 为 CAN0_RX、PB9 为 CAN0_TX，均使用 AF1；只给 TX 配置推挽输出驱动。 */
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_CAN0);
    gpio_af_set(GPIOB, GPIO_AF_1, GPIO_PIN_8 | GPIO_PIN_9);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_8 | GPIO_PIN_9);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL3, GPIO_PIN_9);

    /* 复位 CAN0，使用库默认值填充结构体，再覆盖当前应用需要的选项。 */
    can_deinit(CAN0);
    can_struct_para_init(CAN_INIT_STRUCT, &nominal);
    /* 正常模式实际参与总线通信；发生总线关闭后允许控制器自动恢复。 */
    nominal.working_mode = CAN_NORMAL_MODE;
    nominal.auto_bus_off_recovery = ENABLE;
    /* 发送失败时由硬件自动重发；多个邮箱待发时按提交先后顺序发送。 */
    nominal.auto_retrans = ENABLE;
    nominal.trans_fifo_order = ENABLE;
    /*
     * TQ 是 CAN 位时间的基本单位。仲裁段每位为同步段 1 TQ + BS1 74 TQ + BS2 10 TQ。
     * 波特率 = 85 MHz / 分频 1 / 85 TQ = 1 Mbps。
     * 采样发生在 BS1 结束处，因此采样点 = (1+74)/85 = 88.235%。
     * 库的时间段字段填写 TQ 数减 1，prescaler 则填写实际分频值。
     */
    nominal.prescaler = 1U;
    nominal.time_segment_1 = 74U - 1U;
    nominal.time_segment_2 = CAN_BT_BS2_10TQ;
    /* SJW 允许控制器在重同步时最多调整 2 TQ，不应超过第二时间段的长度。 */
    nominal.resync_jump_width = CAN_BT_SJW_2TQ;
    /* 超过 16 TQ 的仲裁段长度需要先使能 FD 功能。 */
    can_fd_function_enable(CAN0);
    if(SUCCESS != can_init(CAN0, &nominal)) {
        /* 库等待初始化握手失败时返回错误，上层据此停止继续配置串口和发送。 */
        return 0;
    }

    /* FDEN 允许控制器处理 FD 帧；ISO 模式与 CAN FD 分析仪的 ISO 设置保持一致。 */
    can_struct_para_init(CAN_FD_FRAME_STRUCT, &data);
    data.fd_frame = ENABLE;
    data.iso_bosch = CAN_FDMOD_ISO;
    data.delay_compensation = ENABLE;
    /*
     * 5 Mbps 时一位仅 200 ns，TX 到 RX 的收发器延迟会影响发送位的自检。
     * 启用 TDC：硬件测量 TX→RX 延迟，再加 TDCO，确定发送器的第二采样点。
     * 当前分频为 1，TDCO=15 对应数据段采样位置；TDCF=0 不设置最小测量延迟门限。
     * 这项补偿不代替正常位时序，上板仍需检查实际收发器延迟和总线波形。
     */
    compensation.tdc_mode = CAN_TDCMOD_CALC_AND_OFFSET;
    compensation.tdc_filter = 0U;
    compensation.tdc_offset = 15U;
    /* can_fd_init() 在本次调用中读取补偿参数，不会异步使用这个局部结构体。 */
    data.p_delay_compensation = &compensation;
    /* 数据段每位为 1+14+2=17 TQ：85 MHz/1/17=5 Mbps，采样点 (1+14)/17=88.235%。 */
    data.data_prescaler = 1U;
    data.data_time_segment_1 = CAN_BT_BS1_14TQ;
    data.data_time_segment_2 = CAN_BT_BS2_2TQ;
    data.data_resync_jump_width = CAN_DBT_SWJ_2TQ;
    if(SUCCESS != can_fd_init(CAN0, &data)) {
        return 0;
    }
    /* 正式版只接收 IMU 启停扩展帧，不配置电机标准帧过滤器和 FIFO1 接收中断。 */
    can_filter_mask_mode_init(CANFD_CONTROL_ID, 0x1FFFFFFFU, CAN_EXTENDED_FIFO0, 0U);
    nvic_irq_enable(CAN0_RX0_IRQn, 1U, 0U);
    can_interrupt_enable(CAN0, CAN_INT_RFNE0);
    return 1;
}

void bsp_canfd_stop(void)
{
    uint32_t request = 0U;
    uint8_t mailbox;

    /* IMU 的 00 命令取消尚未完成的扩展帧；已经上总线的帧可能正常结束。
     * 发送只在主循环发生，读取邮箱与写入取消请求之间不会被其他发送者复用邮箱。
     */
    for(mailbox = 0U; mailbox < 3U; mailbox++) {
        if((CAN_TMI(CAN0, mailbox) & (CAN_TMI_TEN | CAN_TMI_FF)) ==
           (CAN_TMI_TEN | CAN_TMI_FF)) {
            request |= CAN_TSTAT_MST0 << (8U * mailbox);
        }
    }
    if(0U != request) {
        CAN_TSTAT(CAN0) = request;  /* 只写取消位，不读改写，不等待硬件完成 */
    }
}

int bsp_canfd_send_classic_standard(uint16_t id, const uint8_t *data, uint8_t length)
{
    can_transmit_message_struct frame;
    uint8_t mailbox;

    if((id > 0x7FFU) || (length > 8U) ||
       (SET == can_flag_get(CAN0, CAN_FLAG_BOERR))) {
        return -1;
    }
    can_struct_para_init(CAN_TX_MESSAGE_STRUCT, &frame);
    frame.tx_sfid = id;
    frame.tx_ff = CAN_FF_STANDARD;
    frame.tx_ft = CAN_FT_DATA;
    frame.tx_dlen = length;
    /* 电机查询与控制固定使用经典帧；共享 1 Mbps 仲裁位时序，不切换到 5 Mbps。 */
    frame.fd_flag = CAN_FDF_CLASSIC;
    frame.fd_brs = CAN_BRS_DISABLE;
    memcpy(frame.tx_data, data, length);
    mailbox = can_message_transmit(CAN0, &frame);
    return CAN_NOMAILBOX == mailbox ? -1 : (int)mailbox;
}

void bsp_canfd_cancel_standard(uint16_t id, uint8_t length, uint8_t mailbox)
{
    /* 查询发出后，邮箱可能已经被 IMU 复用；只在仍为该电机的标准数据帧且 TEN=1 时取消。
     * 邮箱号只使用查询提交时记录的 0~2；取消位分别位于 bit7、bit15、bit23。
     */
    if((CAN_TMI(CAN0, mailbox) == (((uint32_t)id << 21) | CAN_TMI_TEN)) &&
       ((CAN_TMP(CAN0, mailbox) & CAN_TMP_DLENC) == length)) {
        CAN_TSTAT(CAN0) = CAN_TSTAT_MST0 << (8U * mailbox);
    }
}

/* 由主循环提交一条已经按 YESENSE 格式打包好的报文；只提交邮箱，不等待总线发送完成。 */
int bsp_canfd_send(const canfd_message_t *message)
{
    can_transmit_message_struct frame;

    /* 总线关闭表示控制器因累计错误暂时退出通信；让上层保留报文，后续循环再试。 */
    if(SET == can_flag_get(CAN0, CAN_FLAG_BOERR)) {
        return 0;
    }
    /* 默认值会清空发送数据区，也给 FD 的 ESI 等未显式设置字段提供确定的初值。 */
    can_struct_para_init(CAN_TX_MESSAGE_STRUCT, &frame);
    /* YESENSE 使用 29 位扩展 ID，FT_DATA 表示数据帧，不是请求数据的远程帧。 */
    frame.tx_efid = message->id;
    frame.tx_ff = CAN_FF_EXTENDED;
    frame.tx_ft = CAN_FT_DATA;
    frame.tx_dlen = message->length;
    /* FD 标志选择 CAN FD 帧；BRS 标志使该帧从仲裁段速率切换到数据段速率。 */
    frame.fd_flag = CAN_FDF_FDFRAME;
    frame.fd_brs = CAN_BRS_ENABLE;
    /* 协议层保证有效长度为 6 或 8 字节；只复制本报文的有效数据。 */
    memcpy(frame.tx_data, message->data, message->length);
    /* 库返回所用邮箱编号；CAN_NOMAILBOX 表示三个邮箱都忙，当前报文尚未提交。 */
    return CAN_NOMAILBOX != can_message_transmit(CAN0, &frame);
}
