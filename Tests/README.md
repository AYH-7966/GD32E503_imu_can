# 固件验证

在 Keil 中 Rebuild，再运行 `test_firmware.py`。测试加载生成的 AXF，在 Unicorn
中执行实际 ARM 代码，并执行镜像散装载表中的初始化函数，恢复 RW 初值和 BSS。

依赖：Python 3、Unicorn 2.1.4、pyelftools 0.33。

```powershell
python -m pip install --target tmp/test_deps unicorn==2.1.4 pyelftools==0.33
python Tests/test_firmware.py
```

默认加载 `Project/Objects/gd32f503_template.axf`，当前正式版 22 项测试全部通过。
电机模块已从构建中移出；原电机测试用例随功能退出当前回归，只验证正式版的 IMU 功能。
新增检查确认镜像没有电机函数和调试变量，跨过旧触发时间及毫秒回绕也不发送电机报文。
已取消独立串口测试的条件编译，所有测试均验证同一个正式配置。
如需指定其他构建输出，可设置 `FIRMWARE_TEST_AXF` 为对应 AXF 的绝对路径。

覆盖内容：

- YESENSE 转换、符号与字节序、限幅、校验、噪声恢复、异常长度、最大帧和数据快照。
- USART 引脚、接收缓存回绕、硬件错误及缓存溢出。
- 系统时钟、CAN 位时序、FD/BRS、扩展帧发送、邮箱忙和总线关闭。
- CAN 接收中断向量、NVIC 和外设中断使能、FIFO 读空、IMU 命令校验。
- 上电 IMU 关闭、正常启停、停止后不补发旧批次、连续停止/启动时锁存停止动作。
- 正式镜像不含 encos_* / g_encos_*、标准帧发送和取消辅助函数。
- 运行跨过 1 秒、5 秒、长时间及毫秒回绕均不发送电机查询、电流或广播报文。
- 标准帧过滤器及 FIFO1 接收中断关闭，FIFO0 的 IMU 启停命令仍可正常处理。
- 电机功能关闭后，主循环仍能通过 01/00 启停 IMU FD+BRS 转发。

寄存器模型模拟时钟、CAN 初始化、FIFO 出队、邮箱取消和接收中断事件。
接收中断通过独立测试栈执行真实 ISR，保留被中断的主循环上下文，PRIMASK=1 时延后服务。
主循环暂停期间调用串口接收辅助函数也使用独立测试栈，避免覆盖暂停现场。
该模型不模拟真实 CAN 波形、ACK、传播延迟、收发器特性或全部异常嵌套时序，仍需实板验证。
