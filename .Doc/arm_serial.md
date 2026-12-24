# UART7 上位机协议

115200 8N1，ASCII 行，结尾 CR、LF 或 CRLF，最多 47 个可打印字符。一次只下发一个动作，收到回包并确认动作结束后再操作。超时先停机核实，禁止盲目重发相对运动。裸数字、缺参、额外后缀均拒绝。

| 命令 | 含义 |
|---|---|
| help | 能力列表，连续版含 arm run、arm rotate、arm watch |
| stop | 撤销底盘和机械臂动作，夹爪保持原命令，检查实际停稳 |
| status | 底盘状态及底盘运动续约。运动时建议每 160 ms 发送，超过 900 ms 未续约则停止 |
| diag | 轮速命令发送情况和反馈计数，不代替 status |
| speed N | 设置速度参数 10 到 120 rpm，启动默认 30 |
| move X Y | 相对平移，厘米，X 正前 Y 正右，合成距离 0.5 到 200 cm |
| turn D | 相对转向，正顺时针，绝对值 2 到 90 度 |
| wheels T | 四轮同步位置测试，绝对值 0.05 到 10 圈，需持续 status |
| imu、imu on、imu off | 单次姿态、开启或关闭 10 Hz 输出。联调动作前关闭连续输出 |
| display CODE | 经 USART6 向 TJC 的 t0 文本控件写入任务码。接受 156+123 或 156+123+516+231 等合法码。display sent 仅代表本地串口发送成功 |
| arm status | 查 Yaw、两轴位置、夹爪命令与步进结果 |
| arm watch | 同上，另给 arm run、arm rotate 续约。运动中每 80 到 100 ms 发一次，超过 600 ms 退出。普通 arm status 无续约作用 |
| arm x N、arm z N | 短点动，非零整数脉冲，X 限 ±320，Z 限 ±800，超时 1200 ms |
| arm run x N、arm run z N | 单条连续相对位置命令，非零且最多 ±32000 脉冲。X 30 rpm、Z 90 rpm。按圈数和转速动态计算超时 |
| arm dyaw D、arm rotate D | 相对点动 ±3° 或相对连续旋转 ±180°，均以本次启动首次有效姿态限制累计行程 ±180°，不做角度绕回 |
| arm yaw D、arm zero | 固定软件零点 −2.4416 rad 下的绝对角度调试 ±30°，当前超出 ±32° 拒绝。zero 只查询 |
| arm grip open、arm grip close | 张开 125°、闭合 80°，无夹持检测 |
| arm stop | 取消 Yaw 控制及请求停止当前 X/Z，保持夹爪 |

## 回包与单位

底盘 state 为 0 空闲、1 运行、2 稳定确认、3 到位、4 反馈或保护故障。旋转中 status 返回 turn target_yaw、actual_yaw、error，完成时先发 turn done。故障时排查原因，发送 stop 后重新查询。ERR: 表示失败。accepted 表示接收，不能据此判定动作完成。

arm status 的 actual 和 target 以固定零点为参考。zero=1 表示该角度反馈有效。active=1 且 settled=1 表示到位并保持。x、z 是带符号位置反馈，每圈 65536 计数。两轴 reverse=true，正指令预期反馈减小，实物方向须测。grip_cmd 仅表示上一次舵机命令。

五圈对应 16000 个指令脉冲。X 理论匀速时间约 10 秒。arm run x 16000 应收到 arm run accepted，保持 arm watch 轮询，jog 从 x:moving 到 -:reached，预期反馈差约 −327680。长运动无进展超过 900 ms、反馈陈旧、反向或过冲均会请求停止。stop_retry 表示 CAN 停止发送尚未成功。遇到停止未确认时立即现场断开动力。单次十圈上限不代表机械可走十圈。
