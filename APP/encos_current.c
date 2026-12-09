#include "encos_current.h"
#include "bsp_canfd.h"
#include "systick.h"
#include <string.h>

#define CURRENT_PERIOD_MS 10U
#define MOTOR_READY_MS 5000U

static const uint16_t motor_ids[2] = {11U, 12U};
volatile encos_current_test_t g_encos_current_test[2];

static uint32_t last_tx_ms[2];
static uint8_t was_enabled[2];
static uint8_t zero_pending[2];
static uint8_t have_mailbox[2];
static uint8_t last_mailbox[2];
static uint8_t motors_ready;

static int current_valid(float current_a)
{
    /* NaN 无法通过这两个比较，正负无穷也会被拒绝，不把异常输入直接转换成整数。 */
    return (current_a >= -ENCOS_CURRENT_LIMIT_A) && (current_a <= ENCOS_CURRENT_LIMIT_A);
}

static int16_t current_raw(float current_a)
{
    /* 先完成限幅校验，再按最近的 0.01 A 取整；负数也采用对称的四舍五入。 */
    float scaled = current_a * 100.0f;
    return (int16_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

int encos_current_send(uint16_t motor_id, float current_a)
{
    uint8_t data[3];
    uint16_t raw;

    if((0U == motor_id) || (motor_id >= 0x7FFU) || !current_valid(current_a)) {
        return -2;
    }
    raw = (uint16_t)current_raw(current_a);
    /* bit7~5=3 电流模式，bit4~2=0 正常电流控制，bit1~0=2 请求类型 2 应答。
     * 电流为有符号 int16 的补码，高字节在前；不使用力矩模式或任何刹车控制模式。
     */
    data[0] = 0x62U;
    data[1] = (uint8_t)(raw >> 8);
    data[2] = (uint8_t)raw;
    return bsp_canfd_send_classic_standard(motor_id, data, sizeof(data));
}

static void cancel_old_current(uint8_t index)
{
    if(0U != have_mailbox[index]) {
        /* 长度 3 也是匹配条件，避免误取消同 ID 的 2 字节只读查询或其他报文。 */
        bsp_canfd_cancel_standard(motor_ids[index], 3U, last_mailbox[index]);
        have_mailbox[index] = 0U;
    }
}

static int submit_current(uint8_t index, float current_a)
{
    int mailbox = encos_current_send(motor_ids[index], current_a);

    if(mailbox < 0) {
        return 0;
    }
    last_mailbox[index] = (uint8_t)mailbox;
    have_mailbox[index] = 1U;
    g_encos_current_test[index].sent_a = (float)current_raw(current_a) * 0.01f;
    g_encos_current_test[index].tx_count++;
    return 1;
}

int encos_current_poll(void)
{
    uint32_t now = systick_millis();
    uint8_t i;
    int pending = 0;

    /* 手册要求驱动启动完成后再控制；只判断一次，避免毫秒计数回绕时再次等待 5 秒。 */
    if((0U == motors_ready) && (now >= MOTOR_READY_MS)) {
        motors_ready = 1U;
    }
    for(i = 0U; i < 2U; i++) {
        uint8_t enabled = 0U != g_encos_current_test[i].enable;
        float target = g_encos_current_test[i].target_a;

        if(enabled && !current_valid(target)) {
            /* 输入不合法时关闭本路；若此前已经控制过，还要发送零电流，不继续保持旧目标。 */
            g_encos_current_test[i].enable = 0U;
            g_encos_current_test[i].state = ENCOS_CURRENT_INVALID;
            enabled = 0U;
        }
        if(!enabled && (0U != was_enabled[i])) {
            cancel_old_current(i);
            was_enabled[i] = 0U;
            zero_pending[i] = 1U;
            last_tx_ms[i] = now - CURRENT_PERIOD_MS;  /* 停止动作立即尝试，不等下个周期 */
        }
        if(0U != zero_pending[i]) {
            if((uint32_t)(now - last_tx_ms[i]) >= CURRENT_PERIOD_MS) {
                if(submit_current(i, 0.0f)) {
                    last_tx_ms[i] = now;
                    zero_pending[i] = 0U;
                    if(ENCOS_CURRENT_INVALID != g_encos_current_test[i].state) {
                        g_encos_current_test[i].state = ENCOS_CURRENT_OFF;
                    }
                } else if(ENCOS_CURRENT_INVALID != g_encos_current_test[i].state) {
                    g_encos_current_test[i].state = ENCOS_CURRENT_ZERO_PENDING;
                }
            }
            if(0U != zero_pending[i]) {
                pending = 1;
            }
            /* 零电流未能提交时持续重试，不能被重新开启或其他目标覆盖。 */
            continue;
        }
        if(!enabled) {
            if(ENCOS_CURRENT_INVALID != g_encos_current_test[i].state) {
                g_encos_current_test[i].state = ENCOS_CURRENT_OFF;
            }
            continue;
        }
        if(0U == motors_ready) {
            g_encos_current_test[i].state = ENCOS_CURRENT_WAIT_START;
            continue;
        }
        was_enabled[i] = 1U;
        g_encos_current_test[i].state = ENCOS_CURRENT_RUNNING;
        if((uint32_t)(now - last_tx_ms[i]) >= CURRENT_PERIOD_MS) {
            /* 未发出的旧目标先取消，避免总线恢复后还排队发送过时的非零电流。 */
            cancel_old_current(i);
            if(submit_current(i, target)) {
                last_tx_ms[i] = now;
            } else {
                /* 邮箱忙时保留到期状态，下轮立即重试，并让 IMU 暂缓提交。 */
                pending = 1;
            }
        }
    }
    return pending;
}

void encos_current_receive(uint16_t motor_id, const uint8_t *data, uint8_t length)
{
    uint8_t i;
    uint8_t byte;

    if((8U != length) || (2U != (data[0] >> 5))) {
        return;
    }
    for(i = 0U; i < 2U; i++) {
        if(motor_id == motor_ids[i]) {
            uint32_t bits = ((uint32_t)data[1] << 24) | ((uint32_t)data[2] << 16) |
                            ((uint32_t)data[3] << 8) | data[4];
            int32_t raw = ((uint32_t)data[5] << 8) | data[6];
            float position;

            memcpy(&position, &bits, sizeof(position));
            if(0U != (raw & 0x8000)) {
                raw -= 65536;  /* 将大端有符号电流扩展为 int32，避免负值被当作正数 */
            }
            g_encos_current_test[i].position_deg = position;
            g_encos_current_test[i].current_a = (float)raw * 0.01f;
            g_encos_current_test[i].temperature_c = ((float)data[7] - 50.0f) * 0.5f;
            g_encos_current_test[i].error_code = data[0] & 0x1FU;
            for(byte = 0U; byte < 8U; byte++) {
                g_encos_current_test[i].last_reply[byte] = data[byte];
            }
            /* 最后更新接收计数，表示这一条反馈的字段已经全部保存。 */
            g_encos_current_test[i].rx_count++;
        }
    }
}
