# 电机与传感器

| 源码 | 使用方式 |
|---|---|
| [step_motor.c](motor/step_motor/step_motor.c) | 张大头驱动，CAN2 扩展帧，1–4 为四轮、5 为 Z、6 为 X。0x36 反馈、0xF6 速度、0xFD 位置、0xFE 停止。位置命令拆为两个传输帧，驱动执行一次运动 |
| [dm_motor.c](motor/dm_motor.c) | Yaw，ID 8，主站 ID 0。确认启用状态和近期反馈后进入 MIT 位置控制 |
| [pwm_servo.c](motor/servo_motor/pwm_servo.c) | 舵机周期内的脉宽映射，当前配置 500–2500 μs 对应 0–180° |
| [mpu6500.c](mpu6500/mpu6500.c) | 角速度与姿态，校准超时可回退到预设偏置，启动期间车体保持静止 |
| [tjc_screen.c](display/tjc_screen.c) | 任务屏串口文本输出，无屏幕可读性反馈 |

X/Z 指令每圈 3200 脉冲、反馈每圈 65536 计数。交替轮询两轴，正常约每轴 50 ms 更新。实际毫米行程由丝杆和传动机构决定。DM 零点是固定参考，不会自动机械寻零。旧电机库与通用组件保留在源码树供查阅，当前构建以根目录 Makefile 为准。
