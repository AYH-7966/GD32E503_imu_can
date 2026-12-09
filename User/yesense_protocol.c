#include "yesense_protocol.h"
#include <string.h>

/*
 * 串口帧：59 53 | TID低字节 TID高字节 | 数据域长度 | 数据域 | CK1 CK2。
 * 固定部分为 7 字节，数据域最多 255 字节，因此缓存能容纳一帧的最大长度 262 字节。
 * 这里缓存的是协议帧；BSP 的环形缓存用于暂存中断接收字节，两者用途不同。
 */
static uint8_t frame[YESENSE_MAX_FRAME_SIZE];
/* 当前协议缓存中已保存的字节数；遇到有效帧或坏帧后，会移走已经处理的部分。 */
static uint16_t used;
/* 正确帧同时通过校验和数据项长度检查；不包含可转发字段的正确帧也会计数。 */
volatile uint32_t g_yesense_valid_frames;
/* 校验不匹配与数据域结构错误分别计数，便于区分接收干扰和协议格式问题。 */
volatile uint32_t g_yesense_checksum_errors;
volatile uint32_t g_yesense_format_errors;

/* 对外保留完整有效帧和转换结果，避免临时 frame 被移走后无法查看完整接收信息。 */
volatile uint8_t g_yesense_last_frame[YESENSE_MAX_FRAME_SIZE];
volatile uint16_t g_yesense_last_frame_length;
volatile canfd_message_t g_yesense_last_can_messages[YESENSE_CAN_MESSAGES];
volatile uint8_t g_yesense_last_can_count;

/* 从连续四个字节读取有符号 32 位小端数，不要求输入地址按 4 字节对齐。 */
static int32_t read_i32(const uint8_t *data)
{
    /* 低字节放在低位；先转 uint32_t 再左移，避免最高字节左移时发生有符号溢出。 */
    uint32_t value = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                     ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    /* 保留相同的 32 位位模式，按有符号数解释，使串口中的负加速度和负角速度仍为负数。 */
    return (int32_t)value;
}

/*
 * 将串口的原始整数换成 CAN 的无符号编码：
 * CAN编码 = 四舍五入((raw + offset) * numerator / denominator)。
 * raw 和 offset 使用同一单位：物理值的百万分之一；numerator/denominator 完成量纲换算。
 * maximum 是该数据类型在手册中允许的最大编码值，不一定等于整数类型的最大值。
 */
static uint32_t encode_value(int32_t raw, int64_t offset, uint32_t numerator,
                             uint32_t denominator, uint32_t maximum)
{
    /* 角速度的偏移为 4000000000，已经超出 int32_t；加法和乘法都在 int64_t 中计算。 */
    int64_t value = ((int64_t)raw + offset) * numerator;
    if(value <= 0) {
        /* 加偏移后仍不大于零，表示达到或低于手册下限，编码限制为零。 */
        return 0U;
    }
    /* 当前 value 为正数，先加半个分母再做整数除法，实现四舍五入而非直接截断。 */
    value = (value + denominator / 2U) / denominator;
    /* 超出有效量程时取上限，避免强转到较小的 CAN 字段后回绕成错误值。 */
    return value > maximum ? maximum : (uint32_t)value;
}

/* CAN 的 16 位字段也使用小端格式：先保存低 8 位，再保存高 8 位。 */
static void write_u16(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

/* 数据域格式正确时返回 CAN 报文数 0～4；长度错误返回 -1，整帧不输出报文。 */
static int decode_payload(canfd_message_t messages[YESENSE_CAN_MESSAGES])
{
    /* 四个数组位置依次对应：加速度、角速度、欧拉角、四元数；串口 ID 与 CAN ID 一一对应。 */
    static const uint8_t ids[4] = {0x10U, 0x20U, 0x40U, 0x41U};
    static const uint32_t can_ids[4] = {0x0CF02D59U, 0x0CF02A59U, 0x0CF02959U, 0x0CF03059U};
    /* 只记录各数据项在当前 frame 中的位置，先检查完整数据域，之后统一转换。 */
    const uint8_t *values[4] = {0};
    /* 帧头占 0～1，TID 占 2～3，长度在 4，数据域从 5 开始；end 是数据域结束的后一位。 */
    uint16_t position = 5U;
    uint16_t end = 5U + frame[4];
    uint8_t count = 0U;
    uint8_t type;
    uint8_t axis;

    /* 先检查整个数据域，避免格式错误的帧只转发了一半。 */
    while(position < end) {
        uint8_t id;
        uint8_t length;
        /* 每个数据项至少有 DATA_ID 和 LEN 两个字节，剩余不足两个就不能继续读取。 */
        if(end - position < 2U) {
            g_yesense_format_errors++;
            return -1;
        }
        /* 读完 ID 和 LEN 后，position 指向这个数据项的第一个数据字节。 */
        id = frame[position++];
        length = frame[position++];
        /* LEN 不能超过数据域的剩余字节数，防止越界或把校验字节当作数据。 */
        if(length > end - position) {
            g_yesense_format_errors++;
            return -1;
        }
        /* 识别需要转发的数据项；其余 ID 只根据 LEN 跳过，不解释它们的内容。 */
        for(type = 0U; type < 4U; type++) {
            if(id == ids[type]) {
                /* 四元数为四个 int32_t，需 16 字节；三轴加速度、角速度和欧拉角需 12 字节。 */
                if(length != (type == 3U ? 16U : 12U)) {
                    g_yesense_format_errors++;
                    return -1;
                }
                /* 同一帧若重复出现该数据项，后一次位置覆盖前一次，最终使用最新一项。 */
                values[type] = &frame[position];
            }
        }
        /* 温度、时间戳等没有对应 CAN 报文的数据项直接跳过。 */
        /* 跨过本项全部数据，下一轮检查紧随其后的 DATA_ID/LEN。 */
        position += length;
    }

    /* 数据域检查全部通过后，按固定顺序生成本帧实际包含的报文。 */
    for(type = 0U; type < 4U; type++) {
        canfd_message_t *message;
        if(0 == values[type]) {
            /* 当前帧未包含此项就不发送，不借用上一帧的数据填补。 */
            continue;
        }
        /* count 紧凑排列输出数组，即使缺少某项也不会给主循环留下空报文。 */
        message = &messages[count++];
        message->id = can_ids[type];
        message->length = (type == 1U || type == 3U) ? 8U : 6U;
        /* 先清零，确保未使用字节和角速度报文最高 4 位有确定的值。 */
        memset(message->data, 0, sizeof(message->data));

        if(type == 1U) {
            /* 三个 20 位字段共占 60 位，用 uint64_t 容纳，不能使用 uint32_t。 */
            uint64_t packed = 0U;
            for(axis = 0U; axis < 3U; axis++) {
                /* 角速度原始值单位为 10^-6 deg/s；CAN 分辨率 1/128 deg/s、偏移 -4000。 */
                uint32_t value = encode_value(read_i32(values[type] + axis * 4U),
                                             4000000000LL, 128U, 1000000U, 1024000U);
                /* X 左移 0 位、Y 左移 20 位、Z 左移 40 位，按位或合并互不重叠的字段。 */
                packed |= (uint64_t)value << (axis * 20U);
            }
            /* 三个 20 位角速度按 Intel 顺序紧密排列，最高 4 位按约定填 0。 */
            for(axis = 0U; axis < 8U; axis++) {
                /* 从最低字节开始依次取出，得到 8 字节的小端报文。 */
                message->data[axis] = (uint8_t)(packed >> (axis * 8U));
            }
        } else {
            /* 四元数处理四个分量，其他类型处理三个分量；每个串口分量占 4 字节。 */
            for(axis = 0U; axis < (type == 3U ? 4U : 3U); axis++) {
                int32_t raw = read_i32(values[type] + axis * 4U);
                uint32_t value;
                if(type == 0U) {
                    /* 加速度：CAN=(a+320)/0.01，即 (raw+320000000)/10000，上限对应 320.55。 */
                    value = encode_value(raw, 320000000LL, 1U, 10000U, 64055U);
                } else if(type == 2U) {
                    /* 欧拉角：CAN=(角度+250)*128；俯仰、横滚、航向保持串口中的排列顺序。 */
                    value = encode_value(raw, 250000000LL, 128U, 1000000U, 64256U);
                } else {
                    /* 四元数先限制到 [-1,+1]，对应串口原始整数 [-1000000,+1000000]。 */
                    if(raw < -1000000) {
                        raw = -1000000;
                    } else if(raw > 1000000) {
                        raw = 1000000;
                    }
                    /*
                     * 按已确认的手册字面值：CAN=(q+1)/0.000030519。
                     * 将串口的百万分之一单位代入，得到 (raw+1000000)*1000/30519。
                     * 手册分辨率为近似值，原厂内部比例仍需抓包对照，不在此处另换比例。
                     */
                    value = encode_value(raw, 1000000LL, 1000U, 30519U, 65535U);
                }
                /* 每个 CAN 分量占 2 字节，依次写到偏移 0、2、4（四元数还有 6）。 */
                write_u16(&message->data[axis * 2U], value);
            }
        }
    }
    return count;
}

void yesense_reset(void)
{
    /* 丢字节后只清有效长度；旧数组内容会被后续接收覆盖，不再作为有效帧使用。 */
    used = 0U;
}

/* 移走已处理字节，保留它们后面的接收内容，用于继续寻找或组装下一帧。 */
static void discard_bytes(uint16_t count)
{
    used -= count;
    /* 源和目标在同一个数组中可能重叠，因此使用 memmove，不能用 memcpy。 */
    memmove(frame, frame + count, used);
}

/* 逐字节组帧：未组成有效帧返回 0；有可转发的完整帧时更新 messages 并返回报文数。 */
uint8_t yesense_receive_byte(uint8_t data, canfd_message_t messages[YESENSE_CAN_MESSAGES])
{
    /* 每次追加一个字节；长度最多 262，达到一帧声明长度后就会在下面处理并移走字节。 */
    frame[used++] = data;
    while(used >= 2U) {
        uint16_t length;
        uint16_t i;
        uint8_t checksum1 = 0U;
        uint8_t checksum2 = 0U;
        int count;

        /* 帧头不匹配时只移走一个字节，保留下一个可能为 0x59 的字节，避免漏掉重叠帧头。 */
        if(frame[0] != 0x59U || frame[1] != 0x53U) {
            discard_bytes(1U);
            continue;
        }
        if(used < 5U) {
            /* 还没收齐帧头、TID 和长度字段，暂时不知道整帧长度，等待下一次输入。 */
            break;
        }
        /* LEN 只包含数据域，不包含头、TID、LEN 自身和两个校验字节。 */
        length = (uint16_t)frame[4] + 7U;
        if(used < length) {
            /* 数据不完整时保存现场并返回，不在函数里阻塞等待串口。 */
            break;
        }
        /*
         * 校验从 frame[2] 的 TID 低字节开始，包含 TID、LEN 和整个数据域。
         * 不计算 59 53 帧头，也不计算末尾 CK1/CK2；i<length-2 对应这个范围。
         * CK1 累加每个字节，CK2 累加每次更新后的 CK1；转 uint8_t 实现模 256 回绕。
         */
        for(i = 2U; i < length - 2U; i++) {
            checksum1 = (uint8_t)(checksum1 + frame[i]);
            checksum2 = (uint8_t)(checksum2 + checksum1);
        }
        if(checksum1 != frame[length - 2U] || checksum2 != frame[length - 1U]) {
            /* 坏帧的长度字段也可能不可信；只移走一字节后重新找帧头，不直接跳过整段。 */
            g_yesense_checksum_errors++;
            discard_bytes(1U);
            continue;
        }
        /* 校验正确后才检查数据项并转换；decode_payload 返回 -1 表示数据域结构错误。 */
        count = decode_payload(messages);
        if(count >= 0) {
            /* 先标记快照正在更新；复制完成后再发布长度和帧计数，便于设置完整帧断点。 */
            g_yesense_last_frame_length = 0U;
            g_yesense_last_can_count = 0U;
            for(i = 0U; i < length; i++) {
                g_yesense_last_frame[i] = frame[i];
            }
            for(i = 0U; i < (uint16_t)count; i++) {
                g_yesense_last_can_messages[i] = messages[i];
            }
            g_yesense_last_can_count = (uint8_t)count;
            g_yesense_last_frame_length = length;
            /* count=0 可能是合法空帧或仅含不转发的数据项，仍属于有效帧。 */
            g_yesense_valid_frames++;
        }
        /* 快照已经保存；移走串口帧不会影响快照或 messages 中的结果。 */
        discard_bytes(length);
        if(count > 0) {
            /* 返回这一批报文，让主循环先完成提交，再继续向解析器输入字节。 */
            return (uint8_t)count;
        }
    }
    /* 当前还没有可转发的有效报文；缓存中的未完成帧继续保留。 */
    return 0U;
}
