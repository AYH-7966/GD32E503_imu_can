#include "gd32f50x.h"
#include "systick.h"
#include "bsp_usart.h"
#include "bsp_canfd.h"
#include "yesense_protocol.h"

/* 这些计数可通过调试器观察；提交邮箱不代表总线已确认发送成功。 */
volatile uint32_t g_canfd_submitted;
volatile uint8_t g_canfd_init_failed;

int main(void)
{
    /* 一帧串口数据最多生成四条 CAN 报文。 */
    canfd_message_t messages[YESENSE_CAN_MESSAGES];
    /* count 为当前批次报文数，next 为下一条待提交的下标，next==count 表示已提交完。 */
    uint8_t count = 0U;
    uint8_t next = 0U;
    uint8_t byte;
    int received;

    /* 上电初始化 CAN，但默认不转发 IMU 数据，等待 CAN 接收中断解析 01/00 命令。 */
    g_canfd_submitted = 0U;
    g_canfd_init_failed = 0U;
    g_canfd_forward_enabled = 0U;
    g_canfd_stop_requested = 0U;
    /* 从当前硬件寄存器更新主频，再按实际主频设置 1 ms SysTick，避免延时计算失准。 */
    SystemCoreClockUpdate();
    systick_config();
    if(!bsp_canfd_init()) {
        /* CAN 时钟不匹配或初始化失败时留下调试标志，不继续接收无法转发的数据。 */
        g_canfd_init_failed = 1U;
        while(1) {
        }
    }
    /* 打开串口后，收到的字节由中断保存到环形缓存。 */
    bsp_usart_init();

    while(1) {
        /* 中断只解析命令；清除待发批次和取消邮箱放在主循环，不在中断里等待发送。 */
        if(0U != g_canfd_stop_requested) {
            g_canfd_stop_requested = 0U;
            count = 0U;
            next = 0U;
            bsp_canfd_stop();
        }
        if(0U == g_canfd_forward_enabled) {
            count = 0U;
            next = 0U;
        }
        /*
         * 还有报文未提交时，优先提交 messages[next]。
         * 邮箱忙就保持 next 不变，下一轮重试；这里只循环主程序，接收中断仍可执行。
         * 总线长期不通时缓存仍可能溢出，可通过 g_usart_rx_overflows 观察。
         */
        if(next < count) {
            if(bsp_canfd_send(&messages[next])) {
                /* 只有写入邮箱成功后才推进下标；计数是提交次数，不是总线发送成功次数。 */
                next++;
                g_canfd_submitted++;
            }
            /* 不解析下一帧，避免新结果覆盖尚未提交的当前批次。 */
            continue;
        }
        /* 缓存空时直接进入下一轮；关闭 IMU 转发时仍继续接收、解析和更新快照。 */
        received = bsp_usart_read_byte(&byte);
        if(received < 0) {
            /* 接收中断报告过丢字节：旧帧不完整，清除解析状态并重新寻找 59 53 帧头。 */
            yesense_reset();
        } else if(received > 0) {
            /* 输入一个字节；仅在组成完整且有效的帧时，解析器才返回待发送报文数。 */
            count = yesense_receive_byte(byte, messages);
            /* 关闭转发时仍持续解析并更新调试快照，但不保留待发批次。 */
            if(0U == g_canfd_forward_enabled) {
                count = 0U;
            }
            /* 新批次从第 0 条开始提交；count=0 时下一轮仍继续接收字节。 */
            next = 0U;
        }
    }
}
