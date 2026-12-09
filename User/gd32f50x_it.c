/*!
    \file    gd32f50x_it.c
    \brief   中断处理函数

    \version 2025-12-17, V1.0.3, firmware for GD32F50x
*/

/*
    Copyright (c) 2025, GigaDevice Semiconductor Inc.

    Redistribution and use in source and binary forms, with or without modification, 
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this 
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice, 
       this list of conditions and the following disclaimer in the documentation 
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors 
       may be used to endorse or promote products derived from this software without 
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" 
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED 
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. 
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, 
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT 
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR 
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, 
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) 
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY 
OF SUCH DAMAGE.
*/

#include "gd32f50x_it.h"
#include "systick.h"
#include "bsp_usart.h"
#include "bsp_canfd.h"

/*!
    \brief      处理 NMI 异常
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void NMI_Handler(void)
{
    /* 出现 NMI（时钟监测或 SRAM ECC 等故障）时停止执行 */
    while(1) {
    }
}

/*!
    \brief      处理 硬故障 异常
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void HardFault_Handler(void)
{
    /* 出现硬故障异常时停止执行 */
    while (1){
    }
}

/*!
    \brief      处理 内存管理故障 异常
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void MemManage_Handler(void)
{
    /* 出现内存管理故障异常时停止执行 */
    while (1){
    }
}

/*!
    \brief      处理 总线故障 异常
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void BusFault_Handler(void)
{
    /* 出现总线故障异常时停止执行 */
    while (1){
    }
}

/*!
    \brief      处理 用法故障 异常
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void UsageFault_Handler(void)
{
    /* 出现用法故障异常时停止执行 */
    while (1){
    }
}

/*!
    \brief      处理 SVC 异常
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void SVC_Handler(void)
{
    /* 出现SVC异常时停止执行 */
    while(1) {
    }
}

/*!
    \brief      处理 调试监测 异常
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void DebugMon_Handler(void)
{
    /* 出现调试监测异常时停止执行 */
    while(1) {
    }
}

/*!
    \brief      处理 PendSV 异常
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void PendSV_Handler(void)
{
    /* 出现PendSV异常时停止执行 */
    while(1) {
    }
}

/*!
    \brief      处理 SysTick 异常
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void SysTick_Handler(void)
{
    /* 每毫秒推进时间基准和延时倒计时，不在中断中等待。 */
    delay_decrement();
}

/*
 * 此名称与启动文件向量表中的 USART1 中断入口一致，硬件触发后会调用这里。
 * 委托 BSP 读取数据和错误状态，并保存到环形缓存；不在中断中等待下一字节或 CAN 邮箱。
 * YESENSE 校验、数据换算及 CAN 发送由 main() 主循环完成，避免占用过长的中断时间。
 */
void USART1_IRQHandler(void)
{
    bsp_usart_irq_handler();
}

void CAN0_RX0_IRQHandler(void)
{
    can_receive_message_struct frame;

    while(0U != can_receive_message_length_get(CAN0, CAN_FIFO0)) {
        can_message_receive(CAN0, CAN_FIFO0, &frame);
        g_canfd_rx0_count++;
        /* 按 ID、帧类型和长度确认 IMU 启停命令；这里只更新状态，不等待发送。 */
        if((CAN_FF_EXTENDED == frame.rx_ff) && (CAN_FT_DATA == frame.rx_ft) &&
           (CANFD_CONTROL_ID == frame.rx_efid) && (1U == frame.rx_dlen) &&
           (frame.rx_data[0] <= 1U)) {
            g_canfd_forward_enabled = frame.rx_data[0];
            if(0U == frame.rx_data[0]) {
                g_canfd_stop_requested = 1U;
            }
        }
    }
}

