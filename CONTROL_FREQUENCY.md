> Historical notes for the original nine-motor optimization. The GUI branch adds runtime counts, firmware acknowledgements, latched stops and live rate topics. See [GUI_GUIDE.md](GUI_GUIDE.md) for current behavior; fixed-nine and old stop/statistics descriptions below are superseded.

# 机械臂控制链路优化记录

本次针对 4 个双电机关节 + 1 个腕部电机，共 9 个电机。尚未上机验证。

## 已定位的问题

| 位置 | 原行为 | 影响 / 修改 |
|---|---|---|
| STM32 main.c 反馈轮询 | 25 ms 查询一次，每收到三次反馈才切换电机 | 9 个电机约 675 ms/轮，即约 1.48 Hz；改为每 2 ms 查询一个电机，轮询不中断，完整反馈最高 50 Hz |
| STM32 串口接收中断 | ProcessFrame 内逐电机 printf，之后才重新挂接 RX | 单条九电机指令约 250 字节调试输出，115200 波特率下约 22 ms；改为中断仅入环形缓冲，主循环处理，无逐指令打印 |
| ROS 串口接收 | 每读一次 sleep 100 ms | 改为 1 ms 定时检查 available，取消 detached 线程及共享缓冲数据竞争 |
| ROS motor_count | 配置为 4，而下位机等待 20 字节九电机帧 | 改为 9，所有角度命令检查长度和范围 |
| ROS exp_loop | 在订阅回调里执行整个实验并 sleep | 改为定时调度，p/s 可处理，最多一个服务请求在途，停止时清理待处理请求 |
| FDCAN 接收 | 任意非空帧复制 len-3 字节至状态结构，不检查源 ID | 根据项目 fdcan.md 校验 0x24/4/0 回包头及源 ID，仅复制 8 字节，剔除填充，按电机 ID 存储 |
| FDCAN 初始化 | 三路 MessageRAMOffset 都为 0，实际只调用 CAN1 | 停用未使用的 CAN2/3 初始化，避免消息 RAM 重叠 |
| FDCAN 发送 | 忽略 HAL 失败 | 增加最多 2 ms 的 FIFO 等待和 fdcan_tx_errors 计数；缓冲补齐避免 HAL 按字读取时越界 |

上表的 675 ms 是每次查询得到一帧有效回复、无其他回包干扰时的调度估算。原回调未区分包类型，实际频率还可能波动。

另外检查了 keyboard_func 和 step_motor_control：键盘节点的 100 ms 轮询会增加人工按键响应延迟，但不是连续轨迹带宽的瓶颈；步进电机使用独立 /dev/ttyXRUSB0，初始化寄存器的 50 ms 等待不在本次九电机串口链路内，因此没有改动其协议和时序。

## 保留与变化

- 5 个实际使用的 FDCAN 命令构造函数逐字对比原版完全一致：set_many_pos_int16、set_pos_int16、set_claw、set_motor_stop、read_motor_state_int16。
- 总线位时序、CAN ID、位置/夹爪编码和 UART 115200 波特率保留。未修改电机内部控制器、增益、限速参数。
- 原 ROS 服务名与消息定义保留。sum >= 0 仍表示串口写出的校验值；sum = -1 新增表示校验/写出失败。服务成功不代表电机已执行或到位。
- 增加 /motor_angle_command（std_msgs/msg/Int16MultiArray，QoS depth 1）供连续轨迹使用；数组固定 9 项。服务与话题不要由多个控制器同时驱动。
- Position/Torque 文本反馈保留；上位机仅在两项均完整时发布，单次读到多组时逐组发布。力矩按有符号 int16 解析。
- 串口 0x02 查询现在触发常规的完整 Position/Torque 反馈，不再输出旧的 motors position/torque 调试文本。
- 9 个电机都返回有效状态才输出完整快照；掉线时不把旧值伪装成完整新反馈。上位机超过 1 秒无完整反馈会报警，查询仍继续轮转。
- 急停修正为 ID 1–9，不再额外发送 ID 10；收到停止帧后丢弃当时已排队的串口字节。外部持续轨迹源也必须停止发送。
- 保留原 exp.yaml 的 12000 ms 间隔及 4 值示例，没有虚构额外电机位置。这个旧示例现在会被明确拒绝；必须先替换成实测确认的九电机轨迹。提高通信频率不等于把原来相隔 12 秒的大跨度目标每 10 ms 发送一次。
- 默认实验节点允许的最小指令间隔为 10 ms（100 Hz 目标）。需要足够密的轨迹点；发生服务延迟时跳过发送机会而非堆积请求。

## 预期频率与限制

命令帧 20 字节，115200/8N1 下传输时间约 1.74 ms。100 Hz 下命令方向占用约 17.4%。
反馈按完整九电机采样、每 20 ms 最多一次输出，即目标最高 50 Hz；单轮查询约 18 ms，不代表九个位置在同一时刻采样。
ASCII 反馈占用串口另一方向带宽，极值约 15 ms/帧以内。以上是通信预算，不是上机测量结果。
目前实现更快的主机目标下发和状态读取，不是新增高频闭环控制器。

## 构建和启动（Jetson / ROS 2 Humble）

从项目根目录执行（代码放在 jetson_code/COSRM-pkg-master 下）：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths jetson_code/COSRM-pkg-master --packages-up-to stm32_serial --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run stm32_serial motor_angle_set --ros-args -p config_file:="$(pwd)/jetson_code/COSRM-pkg-master/stm32_serial/config/config.yaml"
```

实验节点另开终端，先更新 exp.yaml 为每行 9 个合法位置：

```bash
source install/setup.bash
ros2 run stm32_serial exp_loop --ros-args -p config_file:="$(pwd)/jetson_code/COSRM-pkg-master/stm32_serial/config/config.yaml" -p exp_file:="$(pwd)/jetson_code/COSRM-pkg-master/stm32_serial/config/exp.yaml"
```

STM32 使用原 MDK-ARM/fdcan_h730.uvprojx 重新编译。旧 HEX/AXF 仍是旧版本，不能作为本次修改的固件。

## 验证结果（2026-12-01）

- python tests/test_control_pipeline.py：通过。直接提取实际固件函数编译测试，覆盖分包、中断无阻塞操作、十帧连续发送、错误校验、半帧超时、停止/队列清理、溢出、UART 错误恢复、反馈 ID/长度/符号、完整采样及异步 TX 缓冲寿命。
- python tests/test_host_serial.py：通过。直接提取实际主机方法测试，覆盖 20 字节编码、校验和、九电机验证、写出失败、逐字节分包、粘包、负力矩、缺失/非法/超时反馈及缓存恢复。
- 三个修改的固件 C 文件使用随项目 HAL/CMSIS 头文件执行 GCC C99 语法检查：通过。这不等于 ARM 链接成功。
- 本机 ARMCC 启动失败（系统 DLL 重定位错误）；WSL 返回拒绝访问。没有完成 Keil 完整编译或 ROS 2 colcon 编译，没有实机频率数据。

## 上机验收

1. 先编译两端，只连通信并保持已确认的位置，确认九电机反馈齐全。
2. 用 ros2 topic hz /motor_state 查看完整反馈频率，预期接近 50 Hz；观察主机每 5 秒 TX/反馈/错误统计。
3. 以经过确认的连续轨迹逐步测试 20/50/100 Hz。不要用未知位置测试，也不要仅缩短原大跨度目标的间隔。
4. 在调试器观察 command_frames、feedback_frames、uart_rx_overflows、uart_rx_errors、uart_bad_frames、fdcan_tx_errors、fdcan_rx_rejected。正常连续传输时错误/丢帧计数不应增长。
5. 用 CAN 分析仪核对 ID 0x8080 指令间隔与九电机回包。若 fdcan_rx_rejected 增长，按真实报文核对 fdcan.md 中的 0x24/4/0 响应格式；不能将未知包当状态。
6. 断开一个电机后，其余电机轮询应继续，上位机应报告完整反馈超时；测试 p（停止实验）和 s（停止实验并发送电机停止）响应。

## GitHub 分支

分支：improve/control-frequency-20261201。
仓库：https://github.com/farfnir3/COSRM-pkg。
本分支保留原 master 提交历史，并将上位机包统一放到 jetson_code/COSRM-pkg-master，下位机放到 stm32_code。
发布采用 GitHub 接口；本地工作目录来自 ZIP，当前会话的本地 Git 索引写入及网络连接仍受限制，不能将本地未提交状态当作远端发布状态。
publish_branch.ps1 是在普通 PowerShell 中使用的备用发布脚本，不能对已经存在的同名分支重复创建；需要另用新分支名。
