#ifndef ENCOS_PROBE_H
#define ENCOS_PROBE_H

#include <stdint.h>

/* state 通用于指定 ID 查询和广播发现；收到应答只证明通信正常。 */
typedef enum {
    ENCOS_PROBE_IDLE = 0,
    ENCOS_PROBE_WAIT_MAILBOX = 1,
    ENCOS_PROBE_WAIT_REPLY = 2,
    ENCOS_PROBE_REPLIED = 3,
    ENCOS_PROBE_REPLY_TIMEOUT = 4,
    ENCOS_PROBE_SEND_TIMEOUT = 5,
    ENCOS_PROBE_FAILED = 6          /* 广播发现收到手册规定的失败应答 */
} encos_probe_state_t;

typedef struct {
    uint16_t motor_id;             /* 本结果实际对应的标准 ID，不附加任何偏置 */
    uint8_t state;
    uint8_t error_code;            /* 电机错误码：0 无错误；有应答不等于电机无故障 */
    float current_a;               /* 反馈相电流，单位 A，不是目标电流 */
    uint32_t tx_count;             /* 累计查询提交次数，不代表总线发送成功 */
    uint32_t reply_count;
    uint8_t last_reply[6];
} encos_probe_result_t;

typedef struct {
    uint16_t motor_id;             /* 广播发现读出的实际 ID，state=3 时有效 */
    uint8_t state;
    uint8_t length;                /* 最近应答长度，成功 5 字节、失败 4 字节 */
    uint32_t tx_count;
    uint32_t reply_count;
    uint8_t last_reply[5];
} encos_discovery_result_t;

typedef enum {
    ENCOS_SCAN_IDLE = 0,
    ENCOS_SCAN_RUNNING = 1,
    ENCOS_SCAN_DONE = 2,            /* 找到三个 ID，或者已遍历全部 ID */
    ENCOS_SCAN_SEND_FAILED = 3,     /* 500 ms 内无法提交查询 */
    ENCOS_SCAN_BUS_OFF = 4
} encos_scan_state_t;

typedef struct {
    uint16_t found_ids[3];         /* 有匹配电流应答的 ID，只有前 found_count 项有效 */
    uint16_t current_id;           /* 正在查询的 ID；启动等待期间为 0 */
    uint16_t tested_count;         /* 已结束查询的 ID 数量，不是发送成功次数 */
    uint8_t found_count;
    uint8_t state;                 /* 使用 ENCOS_SCAN_*，与单次查询的 state 含义不同 */
    uint32_t can_error;            /* CAN_ERR 原始值；以下四项是其拆解，主循环持续刷新 */
    uint8_t last_error;            /* 0 无错误，1 填充，2 格式，3 ACK，4/5 位，6 CRC，7 软件设置 */
    uint8_t tx_errors;             /* 发送错误计数 TEC */
    uint8_t rx_errors;             /* 接收错误计数 REC */
    uint8_t bus_off;               /* 1 表示控制器进入总线关闭状态 */
} encos_scan_result_t;

/* 可复用的应用接口，只在主循环调用。
 * encos_probe_start(id)：查询指定电机的当前电流，用应答确认通信；合法 ID 为 1~0x7FE。
 * encos_discover_start()：不知道 ID 时发送广播发现，使用时只连接一个电机。
 * 返回 1 表示已接受请求；0 表示参数非法、查询槽位不可用或正在进行互斥的查询/扫描。
 * 两者均不等待邮箱或应答；主循环须持续调用 encos_probe_poll() 推进发送和 500 ms 超时。
 * 指定 ID 查询最多同时进行两个，结果按 motor_id 在 g_encos_probe 中查找。
 */
int encos_probe_start(uint16_t motor_id);
int encos_discover_start(void);
/* 多电机同总线：等 1 秒后，逐个查询 1~0x7FE；每个 ID 等 50 ms 应答，最多记录三个。
 * 只读当前电流确认 ID，不广播、不设置电流、不修改 ID。返回 0 表示已有查询/扫描未结束。
 * 与上面两个 start 接口互斥；主循环仍只需持续调用 encos_probe_poll()。
 */
int encos_scan_start(void);
void encos_probe_poll(void);
/* 仅由 CAN 接收中断调用：按 0x7FF 或请求中的 ID 解析应答，不在这里发送或等待。 */
void encos_probe_receive(uint16_t id, const uint8_t *data, uint8_t length);

/* Debug 测试入口：先改 ids，再写 request=1；程序接受后自动清零。
 * main 上电 1 秒后只查询十进制 11、12，结果保存在 g_encos_probe；request 写 1 可重测。
 * scan_request 写 1 可手动扫描（最多记录三个 ID），结果保存在 g_encos_scan。
 * 扫描与指定 ID 查询互斥；discover_request 仅用于能单独连接一个电机的场景。
 */
extern volatile uint16_t g_encos_probe_ids[2];
extern volatile uint8_t g_encos_probe_request;
extern volatile uint8_t g_encos_probe_busy;
extern volatile uint8_t g_encos_discover_request;
extern volatile encos_probe_result_t g_encos_probe[2];
extern volatile encos_discovery_result_t g_encos_discovery;
extern volatile uint8_t g_encos_scan_request;
extern volatile encos_scan_result_t g_encos_scan;

#endif
