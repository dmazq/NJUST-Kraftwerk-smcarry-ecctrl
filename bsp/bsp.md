# 板级连接

| 通道 | A 板引脚 | 用途 |
|---|---|---|
| UART7 | PE8 TX、PE7 RX | USB-TTL 上位机，115200 8N1，收发交叉并共地 |
| USART6 | PG14 TX、PG9 RX | 任务显示屏，9600，t0 文本控件 |
| CAN2 | PB12 RX、PB13 TX | 通过板载收发器接电机 CAN 总线 |
| TIM2 CH1 | PA0 | 夹爪舵机 PWM |
| SWD | J-Link | 固件下载与调试，虚拟串口不作为控制口 |

引脚定义以 Core/Src 下的 usart.c、can.c、tim.c 为准。BSPInit 启动 168 MHz DWT、日志和 OLED。串口接收使用 DMA 空闲中断，实际长度由回调传递，发送采用阻塞模式。CANTransmit 成功只代表交给本地邮箱。若上电无回包，先检查上电时 IMU 静止和初始化、串口独占及 USB-TTL 对应的端口。
