# 参考来源与实现决策

## 1. 需求优先级与范围

用户提供《目的.docx》描述全项目；用户最新明确STM32+ESP32 micro-ROS+电脑WSL2 ROS 2，取代原型STM32+泰山派和早期文档TCP透传方案。本轮完成STM32必需项及文档可选MPU/融合扩展，ESP32实现和ROS系统不在本轮代码范围。

用户后续明确 PWMB接PB0、PWMA接PA6，编码器B接PB6/PB7、A接PA1/PA0，并要求以原型底板硬件为准。因此实际引脚高于最初阶段1及任务文档的PA8/PA11方案。原型代码将A侧用作右轮、B侧用作左轮，本工程沿用该约定，实车安装方向由联调验证。

STBY在原型上直接接3.3V，不接PB5。软件实现ARM/DISARM停车，不能声称具备可切断STBY的全局硬件使能。第一阶段历史工程已备份，旧资料不用于当前接线。

## 2. 参考链接及版本

- 硬件原设计：imhaozi（立创账号 `32_haozi`）的[《泰山派ROS小车》](https://oshwhub.com/32_haozi/taishan-pie-ros-trolley)。原硬件页面标注 [CC BY-NC 3.0](https://creativecommons.org/licenses/by-nc/3.0/)。本项目沿用底板的供电、电机驱动和编码器接线思路，增加 MPU6050，并改用 ESP32-S3 和 ROS 2 主机架构。
- [TspRosCar STM32底板源码](https://gitee.com/imhaozi/TspRosCar/tree/master/2.Firmware/RosCarBase)（软件文件的许可另见下文）。
- 核对commit：`64f53d8498ac2627431a8a10121ccecb82cc04e0`。
- [同仓库 ROS 1 上位机源码](https://gitee.com/imhaozi/TspRosCar/tree/master/2.Firmware/RosCarWs)：参考 `base_ctrl_pkg` 的差速运动学和初始几何参数，以及 `lidar_pkg` 的 M1C1 Mini 数据格式。
- [STM32F103C8资料](https://www.st.com/en/microcontrollers-microprocessors/stm32f103c8.html)、RM0008；本地CubeMX 6.15.0器件数据库。

核对信息来自原型MCU/TB6612和电源原理图及STM32初始化/电机/编码器/电池源码。参考仓库下载内容保存在开发目录.reference，仅供核对，不打包为应用依赖。

2026-10-25按用户要求迁移到桌面ROS小车/mydesign并改用Keil5，参考用户本地 `2.Firmware/RosCarBase/MDK-ARM/RosCarBase.uvprojx` 的器件包、目标内存和ARM启动汇编。新建mydesign的Debug/Release/SelfTest三目标，编译现有App/Core/Drivers，不覆盖已经确认的控制和AA55协议。启动汇编直接复用原型ST文件并保留版权，栈由1KB调整为4KB；C8 scatter限制Flash64KB/RAM20KB。编译器采用本机ARM Compiler6.7，Arm C运行库禁用半主机，详见development/KEIL5_MIGRATION.md。

2026-10-23再次核对硬件项目页说明与用户本地仓库的电机驱动、电源、充电、通信端口原理图，结果见[硬件复核记录](HARDWARE_RECHECK.md)。PA9=TX、PA10=RX与原图一致。U9绿灯实际接充电STAT，PB12/LED_G只有预留网络；已将应用状态指示改为无故障蓝、锁存故障红。用户随后明确选用MPU6050：沿用PB10/PB11及现有驱动，原型图不作为已经实装该器件的证据。

### 源码参考与复用范围

| 上游文件 | 本项目的处理 |
| --- | --- |
| `RosCarBase/Icode/motor.c`、`pid.c` | 参考电机与编码器的硬件映射和分轮测速方法。轮速闭环、输出限制和停车保护由本项目实现，控制周期与 PID 参数按本项目设计。 |
| `RosCarBase/MDK-ARM/startup_stm32f103xb.s` | 沿用 ST 提供的启动汇编，保留原版权，将栈空间由 1 KiB 调整为 4 KiB。 |
| `RosCarWs/src/base_ctrl_pkg/src/base_ctrl.cpp` | 参考双轮速度分配和轮差里程计的计算方法，在 STM32 中实现；实车几何参数以本项目配置为准。 |
| `RosCarWs/src/lidar_pkg/src/m1c1_mini.cpp` | 参考雷达帧格式、采样值和距离相关的角度修正规则。当前由 [ESP32 串口网关](../../esp32/main/lidar_bridge.c)收包，上位机[解帧](../../ros2/lidar/capture_lidar.py)、[组帧](../../ros2/lidar/scan_stream.py)并[发布扫描](../../ros2/lidar/scan_ros.py)，未移植原 ROS 1 驱动。 |

## 3. 参数依据

| 参数 | 来源/处理 |
| --- | --- |
| PA6/PB0 PWM，4个方向脚，TIM2/TIM4编码器 | 用户最新确认及原型原理图/源码一致 |
| STBY=3.3V、PA2电压采样、200k/100k | 原型原理图与初始化代码 |
| 红灯PB13、蓝灯PB14、绿灯充电STAT | 原型通信端口/状态灯图；PB12的LED_G网不连接U9绿灯 |
| MPU6050，PB10/PB11，0x68/0x69 | 型号为用户最新选定；总线网络来自原型图，WHO=0x68需实物读取 |
| 轮距0.11m | 原型base_ctrl.launch初值，需标定 |
| 轮径0.0544m | 原型wheel_radius变量名与其“轮径”注释/周长公式不一致；采用其实际作为直径使用的语义，新代码明确命名diameter |
| 1400计数/输出轴圈 | 原型 `7×50×4`，已经包含四倍频，需实测 |
| TIM3 20kHz、TIM1 10ms、500ms超时 | 当前任务需求；不照搬原型旧控制节拍 |
| KP1/KI2/KD0、限幅/滤波、堵转判据 | 本工程起始配置，不是原项目实测结论 |
| 7.0V告警/6.4V停车/0.2V回差 | 针对2S的初始软件阈值，需结合电池/BMS和负载压降验证 |

## 4. 代码与协议取舍

HAL/CMSIS保持ST组件版权和许可证；新增ADC/I2C/IWDG使用同版本HAL。外设初始化框架参考原型ST生成文件并按本工程修改，保留ST文件头；HAL许可证见 `Drivers/STM32F1xx_HAL_Driver/LICENSE.txt`。

本轮直接读取用户本地 `TspRosCar-master/2.Firmware/RosCarBase`，结合已有工程复用原型外设配置、接线和编码器/电池参数，并沿用MPU寄存器配置方法。控制主体已在前轮实现并通过测试，保留10ms位置PID和保护，未替换为原型5ms、rad/s/CCR单位的控制器。两者PID数值不能直接互换。

本地原型的有效通信在Icode/motor.c中，是ROS头的8字节轮角速度命令和10字节增量编码器回传；comm.c还有H2L旧实现，不能一并纳入形成重复HAL回调。原型main只启动电机/电池/通信，未调用MPU初始化。原型MPU头的MPU_ADDR=69与硬件读写地址D0/D1不一致，硬件I2C调用长超时且有返回值检查缺项。因此新驱动采用相同寄存器语义，重新实现68/69自动检测、WHO识别、有界主循环事务及故障退避，不把旧阻塞实现放入控制ISR。

原型左轮STM32内部采用电机轴正号：编码器先取负，正输出PA5低/PA7高；泰山派base_ctrl.cpp再把左速度命令和编码器反馈取反。按两端合并后的车体前进语义，本工程左轮前进=PA5高/PA7低、左右原始编码器sign=+1；ESP32不得再次套用原型左轮负号。未装车时仍须手转/架空确认符号。

ST组件保留原许可证；原型自定义代码未见统一根LICENSE，Icode/eMPL的InvenSense文件头引用License.txt。未引入该DMP驱动或其固件镜像，新业务模块按本工程需求实现。来源信息记录事实，不给参考仓库补写或推定许可证；若后续另行复制第三方文件，应随文件保留其真实版权及许可。

帧头AA55与累加和遵循任务文档；命令载荷、ACK、STATUS/INFO及本轮新增IMU/MOTION、网关会话是本工程v1扩展定义，详见PROTOCOL。ESP32负责micro-ROS消息转换；STM32负责实时控制和数据采集，不接收ROS序列化数据。

编码器初值32768，但保持自由运行，用16位有符号模差分处理回绕；累计计数64位。PID采用位置式、测量微分和抗积分饱和；全局位姿按双轮精确弧段积分。串口RX单字节中断+环形队列，TX固定槽中断队列，控制ISR不解析或打印。异常退出、主循环卡住、通讯超时均有停车路径；CPU完全停机或电气故障仍需硬件断电能力。

## 5. 验证边界

构建与测试详见BUILD_REPORT。主机一阶电机模型验证闭环数值行为，不包含真实摩擦、死区、驱动延迟、电流或打滑。实际0.8m/s、<5%误差、1秒稳态及30分钟可靠性不能由模拟结果推定。后续先按BRINGUP逐项验收，再进行ESP32/ROS集成。
