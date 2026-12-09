#include "encos_probe.h"
#include "bsp_canfd.h"
#include "systick.h"
#include "gd32f50x.h"
#include <string.h>

#define PROBE_TIMEOUT_MS 500U
#define SCAN_REPLY_TIMEOUT_MS 50U  /* 扫描用短等待；慢应答电机可能漏检，可按实际情况增加 */
#define SCAN_START_DELAY_MS 1000U  /* 上电先给电机留出启动时间 */
#define DISCOVERY_ID 0x7FFU

/* 协议原始字节：只读当前电流、广播读取 ID，均不控制电机运动或修改参数。 */
static const uint8_t current_query[2] = {0xE1U, 0x03U};
static const uint8_t discovery_query[4] = {0xFFU, 0xFFU, 0x00U, 0x82U};

volatile uint16_t g_encos_probe_ids[2] = {11U, 12U};
volatile uint8_t g_encos_probe_request;
volatile uint8_t g_encos_probe_busy;
volatile uint8_t g_encos_discover_request;
volatile encos_probe_result_t g_encos_probe[2] = {
    {.motor_id = 11U}, {.motor_id = 12U}
};
volatile encos_discovery_result_t g_encos_discovery;
volatile uint8_t g_encos_scan_request;
volatile encos_scan_result_t g_encos_scan;

static uint32_t started_ms[2];
static uint32_t reply_timeout_ms[2];
static uint8_t query_mailbox[2];
static uint32_t discovery_started_ms;
static uint8_t discovery_mailbox;
static uint32_t scan_started_ms;
static uint8_t scan_waiting;
static uint8_t scan_slot;

static int is_waiting(uint8_t state)
{
    return (ENCOS_PROBE_WAIT_MAILBOX == state) || (ENCOS_PROBE_WAIT_REPLY == state);
}

/* 内部返回槽号+1，0 表示拒绝；普通查询和逐 ID 扫描共用同一套收发与超时处理。 */
static int start_query(uint16_t motor_id, uint32_t reply_timeout)
{
    uint32_t mask;
    uint8_t i;
    uint8_t slot = 2U;

    if((0U == motor_id) || (motor_id >= DISCOVERY_ID)) {
        return 0;
    }
    /* 中断也会更新应答状态，选择槽位和发布请求必须作为一个整体完成。 */
    mask = __get_PRIMASK();
    __disable_irq();
    if(is_waiting(g_encos_discovery.state)) {
        __set_PRIMASK(mask);
        return 0;
    }
    for(i = 0U; i < 2U; i++) {
        if(g_encos_probe[i].motor_id == motor_id) {
            slot = i;
            break;
        }
    }
    if(2U == slot) {
        for(i = 0U; i < 2U; i++) {
            if(!is_waiting(g_encos_probe[i].state)) {
                slot = i;
                break;
            }
        }
    }
    if((2U == slot) || is_waiting(g_encos_probe[slot].state)) {
        __set_PRIMASK(mask);
        return 0;
    }
    /* 槽位用于另一个 ID 时清除旧结果，避免累计计数和反馈值混入新电机。 */
    if(g_encos_probe[slot].motor_id != motor_id) {
        memset((void *)&g_encos_probe[slot], 0, sizeof(g_encos_probe[slot]));
    }
    g_encos_probe[slot].motor_id = motor_id;
    started_ms[slot] = systick_millis();
    reply_timeout_ms[slot] = reply_timeout;
    g_encos_probe[slot].state = ENCOS_PROBE_WAIT_MAILBOX;
    g_encos_probe_busy = 1U;
    __set_PRIMASK(mask);
    return slot + 1;
}

int encos_probe_start(uint16_t motor_id)
{
    if(ENCOS_SCAN_RUNNING == g_encos_scan.state) {
        return 0;
    }
    return 0 != start_query(motor_id, PROBE_TIMEOUT_MS);
}

int encos_discover_start(void)
{
    uint32_t mask = __get_PRIMASK();
    uint8_t i;

    __disable_irq();
    if((ENCOS_SCAN_RUNNING == g_encos_scan.state) || is_waiting(g_encos_discovery.state)) {
        __set_PRIMASK(mask);
        return 0;
    }
    for(i = 0U; i < 2U; i++) {
        if(is_waiting(g_encos_probe[i].state)) {
            __set_PRIMASK(mask);
            return 0;
        }
    }
    g_encos_discovery.motor_id = 0U;
    discovery_started_ms = systick_millis();
    g_encos_discovery.state = ENCOS_PROBE_WAIT_MAILBOX;
    __set_PRIMASK(mask);
    return 1;
}

int encos_scan_start(void)
{
    uint8_t i;

    if((ENCOS_SCAN_RUNNING == g_encos_scan.state) || is_waiting(g_encos_discovery.state)) {
        return 0;
    }
    for(i = 0U; i < 2U; i++) {
        if(is_waiting(g_encos_probe[i].state)) {
            return 0;
        }
    }
    /* 扫描结果只有主循环写入；CAN 中断仍只更新原来的单次查询结果。 */
    memset((void *)&g_encos_scan, 0, sizeof(g_encos_scan));
    scan_started_ms = systick_millis();
    scan_waiting = 0U;
    g_encos_scan.state = ENCOS_SCAN_RUNNING;
    return 1;
}

static void scan_poll(void)
{
    uint8_t state;
    int slot;

    if(ENCOS_SCAN_RUNNING != g_encos_scan.state) {
        return;
    }
    if(0U != g_encos_scan.bus_off) {
        /* 先停止遍历；未完成的单次查询仍由原来的超时处理取消邮箱。 */
        g_encos_scan.state = ENCOS_SCAN_BUS_OFF;
        return;
    }
    if(0U == g_encos_scan.current_id) {
        if((uint32_t)(systick_millis() - scan_started_ms) < SCAN_START_DELAY_MS) {
            return;
        }
        g_encos_scan.current_id = 1U;
    }
    if(0U != scan_waiting) {
        state = g_encos_probe[scan_slot].state;
        if(is_waiting(state)) {
            return;
        }
        if(ENCOS_PROBE_SEND_TIMEOUT == state) {
            g_encos_scan.state = ENCOS_SCAN_SEND_FAILED;
            return;
        }
        if(ENCOS_PROBE_REPLIED == state) {
            /* 即使电机报告故障码，匹配应答仍能证明该 ID 存在；详细反馈留在单次结果里。 */
            g_encos_scan.found_ids[g_encos_scan.found_count] = g_encos_scan.current_id;
            g_encos_scan.found_count++;
        }
        g_encos_scan.tested_count++;
        if((3U == g_encos_scan.found_count) || (0x7FEU == g_encos_scan.current_id)) {
            g_encos_scan.state = ENCOS_SCAN_DONE;
            return;
        }
        g_encos_scan.current_id++;
        scan_waiting = 0U;
    }
    /* 上一个 ID 的应答或超时处理结束后才发布下一个请求，任意时刻只查询一个 ID。 */
    slot = start_query(g_encos_scan.current_id, SCAN_REPLY_TIMEOUT_MS);
    if(slot > 0) {
        scan_slot = (uint8_t)(slot - 1);
        scan_waiting = 1U;
    }
}

void encos_probe_receive(uint16_t id, const uint8_t *data, uint8_t length)
{
    uint8_t i;
    uint8_t byte;

    if(DISCOVERY_ID == id) {
        if(ENCOS_PROBE_WAIT_REPLY != g_encos_discovery.state) {
            return;
        }
        if((5U == length) && (0xFFU == data[0]) && (0xFFU == data[1]) && (1U == data[2])) {
            uint16_t found_id = ((uint16_t)data[3] << 8) | data[4];
            if((0U == found_id) || (found_id >= DISCOVERY_ID)) {
                return;
            }
            g_encos_discovery.motor_id = found_id;
        } else if(!((4U == length) && (0x80U == data[0]) && (0x80U == data[1]) &&
                    (1U == data[2]) && (0x80U == data[3]))) {
            return;
        }
        for(byte = 0U; byte < 5U; byte++) {
            g_encos_discovery.last_reply[byte] = byte < length ? data[byte] : 0U;
        }
        g_encos_discovery.length = length;
        g_encos_discovery.reply_count++;
        g_encos_discovery.state = 5U == length ? ENCOS_PROBE_REPLIED : ENCOS_PROBE_FAILED;
        return;
    }

    if((6U != length) || ((data[0] >> 5) != 5U) || (3U != data[1])) {
        return;
    }
    for(i = 0U; i < 2U; i++) {
        if((id == g_encos_probe[i].motor_id) && (ENCOS_PROBE_WAIT_REPLY == g_encos_probe[i].state)) {
            /* ENCOS 大端 float：先组合位模式再复制，避免别名和字节序问题。 */
            uint32_t bits = ((uint32_t)data[2] << 24) | ((uint32_t)data[3] << 16) |
                            ((uint32_t)data[4] << 8) | data[5];
            float current;
            memcpy(&current, &bits, sizeof(current));
            for(byte = 0U; byte < 6U; byte++) {
                g_encos_probe[i].last_reply[byte] = data[byte];
            }
            g_encos_probe[i].current_a = current;
            g_encos_probe[i].error_code = data[0] & 0x1FU;
            g_encos_probe[i].reply_count++;
            /* 最后发布 state=3，主循环及调试器此时看到的是完整结果。 */
            g_encos_probe[i].state = ENCOS_PROBE_REPLIED;
        }
    }
}

void encos_probe_poll(void)
{
    uint32_t now;
    uint32_t mask;
    uint8_t i;
    uint8_t busy = 0U;
    int mailbox;

    /* 保留可直接在 Watch 查看、无需计算寄存器位域的总线诊断信息。
     * 错误码只是控制器最近一次记录，不能单独证明接线或波特率的具体故障。
     */
    g_encos_scan.can_error = CAN_ERR(CAN0);
    g_encos_scan.last_error = (uint8_t)GET_ERR_ERRN(g_encos_scan.can_error);
    g_encos_scan.tx_errors = (uint8_t)GET_ERR_TECNT(g_encos_scan.can_error);
    g_encos_scan.rx_errors = (uint8_t)GET_ERR_RECNT(g_encos_scan.can_error);
    g_encos_scan.bus_off = 0U != (g_encos_scan.can_error & CAN_ERR_BOERR);
    if((0U != g_encos_scan_request) && encos_scan_start()) {
        g_encos_scan_request = 0U;
    }
    /* Debug 请求是上述公共接口的调用入口，不把查询 ID 写死在发送函数中。 */
    if((0U != g_encos_discover_request) && encos_discover_start()) {
        g_encos_discover_request = 0U;
    }
    if((0U != g_encos_probe_request) && (ENCOS_SCAN_RUNNING != g_encos_scan.state) &&
       (0U == g_encos_probe_busy) &&
       !is_waiting(g_encos_discovery.state)) {
        g_encos_probe_request = 0U;
        (void)encos_probe_start(g_encos_probe_ids[0]);
        (void)encos_probe_start(g_encos_probe_ids[1]);
    }

    for(i = 0U; i < 2U; i++) {
        if(!is_waiting(g_encos_probe[i].state)) {
            continue;
        }
        now = systick_millis();
        if((ENCOS_PROBE_WAIT_REPLY == g_encos_probe[i].state) &&
           ((uint32_t)(now - started_ms[i]) < reply_timeout_ms[i])) {
            busy = 1U;
            continue;
        }
        /* 提交报文与 state=2 一起发布，避免电机很快应答时被中断当作旧报文忽略。
         * 这里只做非阻塞发送和状态更新；不在关中断期间等待 ACK 或应答。
         */
        mask = __get_PRIMASK();
        __disable_irq();
        now = systick_millis();
        if(ENCOS_PROBE_WAIT_MAILBOX == g_encos_probe[i].state) {
            mailbox = bsp_canfd_send_classic_standard(g_encos_probe[i].motor_id, current_query, sizeof(current_query));
            if(mailbox >= 0) {
                query_mailbox[i] = (uint8_t)mailbox;
                started_ms[i] = now;
                g_encos_probe[i].tx_count++;
                g_encos_probe[i].state = ENCOS_PROBE_WAIT_REPLY;
            } else if((uint32_t)(now - started_ms[i]) >= PROBE_TIMEOUT_MS) {
                g_encos_probe[i].state = ENCOS_PROBE_SEND_TIMEOUT;
            }
        }
        if((ENCOS_PROBE_WAIT_REPLY == g_encos_probe[i].state) &&
           ((uint32_t)(now - started_ms[i]) >= reply_timeout_ms[i])) {
            bsp_canfd_cancel_standard(g_encos_probe[i].motor_id, sizeof(current_query), query_mailbox[i]);
            g_encos_probe[i].state = ENCOS_PROBE_REPLY_TIMEOUT;
        }
        if(is_waiting(g_encos_probe[i].state)) {
            busy = 1U;
        }
        __set_PRIMASK(mask);
    }
    g_encos_probe_busy = busy;
    scan_poll();

    if(!is_waiting(g_encos_discovery.state)) {
        return;
    }
    now = systick_millis();
    if((ENCOS_PROBE_WAIT_REPLY == g_encos_discovery.state) &&
       ((uint32_t)(now - discovery_started_ms) < PROBE_TIMEOUT_MS)) {
        return;
    }
    mask = __get_PRIMASK();
    __disable_irq();
    now = systick_millis();
    if(ENCOS_PROBE_WAIT_MAILBOX == g_encos_discovery.state) {
        mailbox = bsp_canfd_send_classic_standard(DISCOVERY_ID, discovery_query, sizeof(discovery_query));
        if(mailbox >= 0) {
            discovery_mailbox = (uint8_t)mailbox;
            discovery_started_ms = now;
            g_encos_discovery.tx_count++;
            g_encos_discovery.state = ENCOS_PROBE_WAIT_REPLY;
        } else if((uint32_t)(now - discovery_started_ms) >= PROBE_TIMEOUT_MS) {
            g_encos_discovery.state = ENCOS_PROBE_SEND_TIMEOUT;
        }
    }
    if((ENCOS_PROBE_WAIT_REPLY == g_encos_discovery.state) &&
       ((uint32_t)(now - discovery_started_ms) >= PROBE_TIMEOUT_MS)) {
        bsp_canfd_cancel_standard(DISCOVERY_ID, sizeof(discovery_query), discovery_mailbox);
        g_encos_discovery.state = ENCOS_PROBE_REPLY_TIMEOUT;
    }
    __set_PRIMASK(mask);
}
