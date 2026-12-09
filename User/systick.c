/*!
    \file    systick.c
    \brief   SysTick 配置文件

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

#include "gd32f50x.h"
#include "systick.h"

/* 主程序写入倒计时，SysTick 中断每次减 1；volatile 保证等待循环重新读取这个共享值。 */
volatile static uint32_t delay;
/* SysTick 中断递增，主循环读取，用于不阻塞的查询超时判断。 */
static volatile uint32_t tick_ms;

/*!
    \brief      配置 SysTick
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void systick_config(void)
{
    /*
     * SysTick 每数满 SystemCoreClock/1000 个核心时钟触发一次中断，即每毫秒触发一次。
     * 调用前应更新 SystemCoreClock；若时钟改动而此变量未更新，实际中断周期会不正确。
     * SysTick_Config 内部会设置重装载值为传入计数减 1，并使能计数器和中断。
     */
    if (SysTick_Config(SystemCoreClock / 1000U)){
        /* 返回非零表示计数值超出 SysTick 重装载寄存器范围，不能继续按 1 ms 使用。 */
        while (1){
        }
    }
    /* 优先级数值越小越高；当前设为 0，使延时计数能及时更新。 */
    NVIC_SetPriority(SysTick_IRQn, 0x00U);
}

/*!
    \brief      按毫秒延时
    \param[in]  count：延时毫秒数
    \param[out] 无
    \retval     无
*/
void delay_1ms(uint32_t count)
{
    /* count=0 会立即返回；其他值等待 SysTick 执行相应次数的递减。 */
    delay = count;

    /*
     * 这是阻塞延时：主程序停在这里，但中断仍可执行，因此串口接收仍能进入缓存。
     * 必须已经使能 SysTick，并允许其触发中断；关闭中断或单步调试时可能一直等在这里。
     * 只有一个共享倒计时，不要在不同执行上下文中同时调用，也不要在阻止 SysTick
     * 执行的中断中调用，否则可能覆盖原倒计时或无法完成延时。
     */
    while(0U != delay){
    }
}

/*!
    \brief      更新延时计数
    \param[in]  无
    \param[out] 无
    \retval     无
*/
void delay_decrement(void)
{
    tick_ms++;
    /* 由 SysTick_Handler 每毫秒调用一次；只有非零时才减，避免从 0 下溢成很大的数。 */
    if (0U != delay){
        delay--;
    }
}

uint32_t systick_millis(void)
{
    return tick_ms;
}
