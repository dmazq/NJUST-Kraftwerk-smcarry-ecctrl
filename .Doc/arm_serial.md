# A 板机械臂串口点动

基于 arm_yaw 分支。使用 UART7、115200、8N1，发送 ASCII 行，以 CR 或 LF 结束。保持底盘停止，单条下发，读回状态后再发下一条。上电初始化会使能电机、命令夹爪张开，等待 IMU 校准结束再读取反馈。

| 命令 | 作用 |
| --- | --- |
| arm status | 查询 Yaw、X/Z 原始位置、夹爪命令和点动结果 |
| arm x N | 伸缩相对 N 个指令脉冲，非零整数，绝对值最多 320，30 rpm |
| arm z N | 升降相对 N 个指令脉冲，非零整数，绝对值最多 800，90 rpm |
| arm grip open | 舵机张开命令 125° |
| arm grip close | 舵机闭合命令 80° |
| arm stop | 取消 Yaw 位置控制并请求停止在途 X/Z 点动，保持夹爪命令 |
| stop | 停止底盘并调用 arm stop |
| arm zero | 显示固定的软件参考值，不写驱动器 |
| arm yaw N | 沿用固定零点 -2.4416 rad，目标范围 ±30°，当前角度在调试区外时拒绝 |

X 为 CAN2 地址 6，Z 为 CAN2 地址 5。固件沿用两轴 reverse=true。按仓库参数，一圈对应 3200 指令脉冲，位置反馈为 65536 计数。x、z 是带符号的 0x36 原始计数，正指令预期反馈减小。具体方向、每圈位移和可靠行程须在实物上核实。没有自动寻零或实体限位输入，单次限幅不等于全行程限位。

x_ok/z_ok 表示最近 180 ms 内有对应轴的位置反馈。grip_cmd 仅是舵机命令，不表示夹持成功。accepted 表示已发送，轮询到 jog=-:reached 才判作位置进入容差并维持 100 ms。travel_fault、aborted、send_failed 和 stop_retry 均应停止后续动作，检查方向、传动、CAN、供电及反馈。控制逻辑丢失反馈或超过 1200 ms 会请求停机。不能依靠串口停止代替现场断电。

使用带 Arm GNU Toolchain 的终端运行 make -j6 all 编译。使用主机 GCC 和 Python 运行 python tests/arm_jog_test.py 可在不连接机器人时测试参数、点动、夹爪和异常路径。
