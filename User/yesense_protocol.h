#ifndef YESENSE_PROTOCOL_H
#define YESENSE_PROTOCOL_H

#include "bsp_canfd.h"

/* 一帧最多包含加速度、角速度、欧拉角、四元数四类可转发数据。 */
#define YESENSE_CAN_MESSAGES 4U
/* 完整串口帧的最大长度：数据域最多 255 字节，固定字段共 7 字节。 */
#define YESENSE_MAX_FRAME_SIZE 262U

/*
 * 由主循环逐字节调用，messages 必须能容纳 YESENSE_CAN_MESSAGES 条报文。
 * 返回 1～4：本帧校验和数据项长度均正确，messages[0..返回值-1] 是待发送报文。
 * 返回 0：本次没有报文输出，可能是帧未收齐、帧错误，或合法帧没有可转发数据项。
 * 返回 0 时不要发送 messages 的旧内容；使用下方计数区分各种接收结果。
 */
uint8_t yesense_receive_byte(uint8_t data, canfd_message_t messages[YESENSE_CAN_MESSAGES]);
/* BSP 报告丢字节时调用；清除未完成帧，不清除历史统计计数。 */
void yesense_reset(void);

/* 校验及数据域格式正确的帧数，包含仅有温度、时间戳等不转发字段的帧。 */
extern volatile uint32_t g_yesense_valid_frames;
/* 收齐声明长度后，CK1 或 CK2 校验不匹配的次数。 */
extern volatile uint32_t g_yesense_checksum_errors;
/* 校验通过后发现数据域截断、数据项越界或已知数据项长度不符的次数。 */
extern volatile uint32_t g_yesense_format_errors;

/*
 * 最近一帧校验和数据项格式都正确的串口快照，包含 59 53、TID、LEN、数据域、CK1/CK2。
 * length=0 表示尚无有效帧或正在更新；非零时，只查看数组前 length 字节。
 * 坏帧和接收流重置不会清除上次快照，它保留到下一帧有效数据到来。
 */
extern volatile uint8_t g_yesense_last_frame[YESENSE_MAX_FRAME_SIZE];
extern volatile uint16_t g_yesense_last_frame_length;
/* 同一有效帧转换出的 CAN 报文；只查看前 count 条，count=0 表示该帧无可转发数据项。 */
extern volatile canfd_message_t g_yesense_last_can_messages[YESENSE_CAN_MESSAGES];
extern volatile uint8_t g_yesense_last_can_count;

#endif
