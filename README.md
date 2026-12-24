# 智能搬运 · RoboMaster A 板固件

南京理工大学江阴校区 Kraftwerk 小组。目标 STM32F427II，基于湖南大学跃鹿战队 basic_framework，保留原 [MIT 许可](LICENSE)。上位机通过 UART7 独占运动指令入口。机器人使用四个麦轮、X 伸缩、Z 升降、DM Yaw 和 PWM 夹爪。

## 明天上车

1. 断开执行器动力、支稳升降机构、架空四轮，保持控制板、J-Link 和信号参考地连接。复位会重新初始化并使能电机，夹爪初始命令为张开。Z 没有硬件限位输入，先确认所处位置。
2. 运行下方离线检查，确保生成新的 build/basic_framework_ATYPE.hex、.bin、.elf。HEX 自带地址。J-Link 选择 STM32F427II 和 SWD，先备份当前 Flash，使用下载及校验，BIN 基址 0x08000000。根目录的 [flash.jlink](flash.jlink) 仅供主动烧录时使用，从仓库根执行 `JLink.exe -Device STM32F427II -If SWD -Speed 1000 -ExitOnError 1 -CommandFile flash.jlink`。确认校验通过后再接动力，现场准备物理断电。没有车时不要执行这条命令。
3. 静置等 IMU 校准完成。先发 help、arm status、status、diag。等待 diag 的 ready=1、四个反馈计数持续增加，arm 的 zero、x_ok、z_ok 均为 1。检查 UART7 对应的 USB-TTL，J-Link 虚拟口不承担控制。
4. 在 [上位机仓库](https://github.com/VINCENT-WHO/super-moving-algorithm) 双击 tools/start_motion_panel.cmd。确认显示连续版。先低速短行程确认方向、停止和余量，再测多圈。上位机自动发送续约，单发长行程后不轮询会提前停。
5. 首先架空验证底盘四向、静止和停止，再落地用短距离测前进、横移和转角。记录轮位、尺量位移和回包。实测之前不能把仿真结果当成到位证明。

## 构建与测试

从仓库根执行。Windows 需要 ARM GNU Toolchain、MinGW GCC、mingw32-make、Python 3。若上位机 tools 在相邻目录，使用安装了 pyserial 的项目解释器运行联测。

~~~powershell
python tests/arm_jog_test.py
python tests/run_host.py
mingw32-make.exe -B -j8 all
~~~

这三条不打开串口，也不调用 J-Link。IDE 工程仅作辅助，发布以 Makefile 为准。build 在 Git 中忽略。模拟测试实际编译 UART 解析、机械臂、底盘轨迹、轮速分解及步进编码，替换了板级外设和负载。真实方向、堵转、负载、底盘打滑、上电时序和机械极限必须上车复核。

## 文档与维护

- [串口协议与状态](.Doc/arm_serial.md) 包含范围、时间限制、任务屏和停止行为。
- [任务结构](application/application.md) 说明单一控制入口和状态推进。
- [底盘标定及排错](application/chassis/chassis.md) 说明 diag、轮序、坐标和常见故障。
- [板级接线](bsp/bsp.md) 与 [驱动边界](modules/module.md) 对应当前编译清单。

本版移除手柄、遥控串口解码、旧云台示例和按键播放入口。原模板文档已合并重写，历史版本可查 f63cfe7。没有加入视觉或路径规划代码。
