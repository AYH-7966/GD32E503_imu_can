#ifndef ENCOS_CURRENT_H
#define ENCOS_CURRENT_H

#include <stdint.h>

/* 本轮手动测试限幅，已与用户确认；这不是电机额定电流。 */
#define ENCOS_CURRENT_LIMIT_A 1.0f

typedef enum {
    ENCOS_CURRENT_OFF = 0,
    ENCOS_CURRENT_RUNNING = 1,       /* 周期尝试发送，不代表电机实际已经执行 */
    ENCOS_CURRENT_ZERO_PENDING = 2,  /* 已停止旧指令，等待提交零电流 */
    ENCOS_CURRENT_INVALID = 3,       /* 输入超限或非有限数，自动关闭本路测试 */
    ENCOS_CURRENT_WAIT_START = 4     /* 尚未到上电后的 5 秒启动时间 */
} encos_current_state_t;

typedef struct {
    float target_a;                 /* Debug 输入：目标相电流，范围 -1~+1 A */
    uint8_t enable;                 /* Debug 输入：0 关闭，1 每 10 ms 刷新本路目标 */
    uint8_t state;
    uint8_t error_code;             /* 最近类型 2 反馈的电机错误码 */
    float sent_a;                   /* 最近提交的电流，已按 0.01 A 四舍五入 */
    float current_a;                /* 电机反馈相电流，不是供电母线电流 */
    float position_deg;             /* 输出端位置，单位度 */
    float temperature_c;            /* 电机反馈温度，单位摄氏度 */
    uint32_t tx_count;              /* 邮箱提交次数，不代表总线 ACK 或执行成功 */
    uint32_t rx_count;              /* 收到匹配类型 2 应答的次数 */
    uint8_t last_reply[8];
} encos_current_test_t;

/* 通用单帧接口：指定电机 ID + 目标相电流，发送经典 CAN，数据为 62 电流高字节 电流低字节。
 * 0.01 A/LSB，有符号大端 int16；请求反馈类型 2，不会自动打开抱闸或修改电机参数。
 * 返回邮箱号 0~2：提交成功；-1：暂时不能提交；-2：ID 非法或电流不在测试限幅内。
 * 只提交一帧，不保活；连续控制需周期调用。调用者应保证电机启动完成、抱闸已释放。
 */
int encos_current_send(uint16_t motor_id, float current_a);
/* 临时测试入口：主循环调用 poll，接收中断调用 receive；后续可整体移除本模块。 */
/* 返回 1 表示到期的电流/零电流尚未提交；主循环应暂缓提交 IMU，先让出可用邮箱。 */
int encos_current_poll(void);
void encos_current_receive(uint16_t motor_id, const uint8_t *data, uint8_t length);

/* 下标 0 对应 ID 11，下标 1 对应 ID 12。上电目标=0、enable=0，不自动发送控制指令。 */
extern volatile encos_current_test_t g_encos_current_test[2];

#endif
