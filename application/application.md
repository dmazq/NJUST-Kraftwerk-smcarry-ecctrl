# 控制任务

程序从 Core/Src/main.c 进入 RobotInit。BSP 和四轮初始化后，MotionInit 初始化 IMU 和状态，ArmControlInit 注册机械臂驱动，HostInit 最后开启串口。FreeRTOS 的机器人任务每次循环后延时 5 ms，实际周期还包含 UART 阻塞发送和 CAN 等待。

| 执行顺序 | 源码 | 职责 |
|---|---|---|
| HostTask | [serial_cmd.c](cmd/serial_cmd.c) | DMA 回调只收字节。主循环每轮处理至多一行，检查参数并分发。接收故障时停止并丢弃残行 |
| MotionTask | [motion.c](chassis/motion.c) | 轨迹、航向补偿、里程、转向、状态机、主机超时及无进展检测 |
| ChassisTask | [chassis.c](chassis/chassis.c) | 读取反馈、四轮逆解、速度刷新、停车和发送诊断 |
| ArmControlTask | [arm_control.c](arm/arm_control.c) | 使能、Yaw 闭环、X/Z 位置反馈、动态超时及停止重试 |

运动指令只有 UART7 一个入口。底盘速度用同任务函数传递，不再通过多发布者队列。机械臂活动时拒绝底盘动作，底盘活动时拒绝机械臂运动。到位保持中的 Yaw 允许后续步骤。任务屏不参与运动闭环。

修改协议时同步更新 [协议表](../.Doc/arm_serial.md)、tests/host_integration.c 和上位机 motion_link.py。现场异常记录固件提交号、命令、回包、实际运动及停车状态。
