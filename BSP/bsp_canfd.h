#ifndef BSP_CANFD_H
#define BSP_CANFD_H

#include <stdint.h>

/* 单独的启停命令 ID：加速度数据 ID 加 1，原有四个数据 ID 不变。 */
#define CANFD_CONTROL_ID 0x0CF02D5AU
/* CAN 中断更新运行时状态；停止请求单独锁存，避免紧接着的启动命令覆盖停止动作。 */
extern volatile uint8_t g_canfd_forward_enabled;
extern volatile uint8_t g_canfd_stop_requested;
/* IMU 命令接收中断实际取出的报文数，便于区分“没有收包”和“收到但协议不匹配”。 */
extern volatile uint32_t g_canfd_rx0_count;

/* 协议层与 CAN 驱动之间传递的报文，不包含硬件寄存器或邮箱状态。 */
typedef struct {
    /* YESENSE 原始 29 位扩展 ID，包括报文类型和源地址 0x59。 */
    uint32_t id;
    /* 有效数据长度，单位为字节：加速度、欧拉角为 6，角速度、四元数为 8。 */
    uint8_t length;
    /* 按 YESENSE 的小端格式打包后的数据；只发送前 length 字节。 */
    uint8_t data[8];
} canfd_message_t;

/* 初始化 CAN0：PB9/TX、PB8/RX，需 85 MHz 外设时钟；返回 1 成功，0 时钟或初始化失败。 */
int bsp_canfd_init(void);
/*
 * message 应指向有效的已打包报文，length 为 6 或 8。
 * 返回 1 只表示已复制到硬件邮箱，不表示总线 ACK 或发送成功；此后调用者可以复用报文。
 * 返回 0 表示邮箱忙或总线关闭，调用者需保留该报文，后续再试；本接口不会阻塞等待。
 */
int bsp_canfd_send(const canfd_message_t *message);
/* 取消尚未完成的 IMU 扩展帧；不等待取消，已上总线的帧可能正常结束。 */
void bsp_canfd_stop(void);
/* 发送 0~8 字节经典标准数据帧，FDF=0、BRS=0，用于电机查询及电流控制。
 * 返回邮箱号 0~2，-1 表示参数错误或暂时不能提交。
 * 电机查询、后续电流控制均可复用；返回邮箱号不代表已收到 ACK 或应用层应答。
 */
int bsp_canfd_send_classic_standard(uint16_t id, const uint8_t *data, uint8_t length);
/* 查询超时时，仅当邮箱仍匹配标准 ID、长度且待发时请求取消；不等待硬件完成。 */
void bsp_canfd_cancel_standard(uint16_t id, uint8_t length, uint8_t mailbox);

#endif
