# STM32F103C8T6 双轮底板固件

STM32 底板软件包含双轮 PID 速度闭环、差速运动学、里程计、USART1 二进制通信、电池检测和停车保护，以及 MPU6050 驱动、姿态互补滤波、可切换的轮速/陀螺仪融合。固件1.1.0，无RTOS；提供 ESP32 micro-ROS 网关所需的命令有效期、采样时戳和 SI 单位接口。ESP32/WSL2端程序由后续开发接入，STM32不运行micro-ROS。

**接线采用用户最新确认的原型底板。PWMA=PA6，PWMB=PB0；第一阶段 PA8/PA11 PWM、PB0/PB1 方向及 PB5 使能的方案已被替换。** 历史阶段1文档只作存档，不能用于当前接线。

## 1. 核对实际硬件

| 功能 | 外设 / 引脚 | 当前配置 |
| --- | --- | --- |
| A轮（右轮）PWM | PA6 / TIM3_CH1 | PWM1，高有效，20kHz |
| B轮（左轮）PWM | PB0 / TIM3_CH3 | PWM1，高有效，20kHz |
| A轮方向 | AIN1=PA4，AIN2=PA3 | 逻辑正向为低/高（电机极性-1，已完成短时前进复测），停止为低/低 |
| B轮方向 | BIN1=PA5，BIN2=PA7 | 逻辑正向为高/低（电机极性+1），停止为低/低 |
| A轮编码器 | PA0/PULSE_A2=TIM2_CH1；PA1/PULSE_A1=TIM2_CH2 | TI12 四倍频，上拉，滤波6 |
| B轮编码器 | PB6/PULSE_B1=TIM4_CH1；PB7/PULSE_B2=TIM4_CH2 | TI12 四倍频，上拉，滤波6 |
| 电机驱动 | TB6612FNG | STBY 由硬件直接接 3.3V |
| 电池采样 | PA2 / ADC1_IN2 | 上200kΩ、下100kΩ，分压比3；2S锂电 |
| ESP32网关 / 台架上位机 | PA9/TX、PA10/RX / USART1 | 115200、8N1、中断收发 |
| 状态灯 | PB13红、PB14蓝；绿灯接充电STAT | 低有效；故障红，无故障蓝；PB12/LED_G为预留网络 |
| 六轴IMU（用户选定MPU6050） | PB10/SCL、PB11/SDA / I2C2 | 100kHz；自动探测0x68/0x69，WHO=0x68，100Hz采样 |
| 控制节拍 | TIM1 更新中断 | 10ms，PSC=7199、ARR=99 |
| 系统时钟 | HSE 8MHz → PLL×9 | SYSCLK72MHz；APB1 36MHz、定时器72MHz |
| 下载调试 | PA13/SWDIO、PA14/SWCLK | Serial Wire；SysTick为HAL时基 |

验证点：原型电机、编码器、串口及电源接线与表格一致；B轮编码器使用 TIM4。MPU6050是用户确认的选型，原型图仅给出其总线网络。TB6612 的 STBY 没有软件控制线，协议 ARM/DISARM 通过 PWM 和方向实现软件启停，无法切断硬件使能。连接器脚位和复核依据见[硬件复核记录](docs/HARDWARE_RECHECK.md)。

2026-11-06台架记录：两轮手转车体前进方向时编码器计数均增加，编码器符号保持+1。首次正速度驱动时右轮反馈为负并触发0x0100停车，因此新增独立的电机极性配置：左+1、右-1。新版正反50mm/s、各1秒测试中，用户确认两轮方向正确、蓝灯保持，结束后查询确认已DISARM、两轮PWM及轮速均为0。后退5秒采样的最后2秒平均遥测轮速左-49.6、右-49.1mm/s，全程faults=0；右侧起转偏晚，响应仍待调校。该结果基于名义CPR/轮径，转向、起步同步、前进稳定速度及实际速度精度仍待实测。

## 2. 用Keil5打开并编译

当前工程目录：`C:\Users\LLL\Desktop\ROS小车\mydesign`。原D盘目录保留为迁移备份，后续在本目录开发。环境：**Keil µVision5 / MDK 5.24a**、**ARM Compiler 6.7**、**Keil.STM32F1xx_DFP 2.2.0**，HAL/CMSIS使用已随工程提供的STM32Cube FW_F1 **V1.8.7**。构建不依赖STM32CubeIDE；CubeMX仅在修改外设配置时可选使用。

1. 双击 `MDK-ARM/mydesign.uvprojx`；首次在Pack Installer确认安装STM32F1xx_DFP。此文件是工程入口，不能直接打开参考项目的RosCarBase.uvprojx替代它。
2. 在目标下拉框选择 `Debug`（正常应用）、`Release`（发布应用）或 `SelfTest`（独立Hello World/PWM/编码器自检），执行 `Project → Rebuild all target files`。各目标输出独立，不能用SelfTest驱动闭环。
3. `Options for Target → Target`：Device为 `STM32F103C8`，ARM Compiler选择V6.7；IROM1=0x08000000/0x10000、IRAM1=0x20000000/0x5000。宏为USE_HAL_DRIVER、STM32F103xB。不要切回Compiler5，现有环形缓冲使用Clang/GNU汇编语法。

PowerShell 入口：

```powershell
.\tools\build.ps1 -Configuration Debug
.\tools\build.ps1 -Configuration Release
# 自动定位失败时增加：-KeilPath '你的Keil安装目录'
```

验证点：`0 Error(s), 0 Warning(s)`；原生AXF/HEX在 `MDK-ARM/Objects-<目标名>/`。脚本另导出 `artifacts/firmware/` 下AXF、HEX、BIN及构建证据，并检查向量、容量与半主机陷阱。正常运行推荐 `artifacts/firmware/mydesign-release.hex`，BIN基址 `0x08000000`。实际结果见 [BUILD_REPORT.md](BUILD_REPORT.md)。

## 3. 检查 CubeMX 配置

打开 `mydesign.ioc`：RCC/HSE 选 Crystal，SYS/Debug 选 Serial Wire；HSE8MHz、PLL×9、AHB/1、APB1/2、APB2/1，ADC/6=12MHz。TIM3 的 CH1/CH3 输出 PWM，PSC=0、ARR=3599、初始Pulse=0；TIM2/TIM4 Encoder Mode=TI1 and TI2、PSC=0、ARR=65535；TIM1 产生100Hz更新中断。

USART1 中断抢占优先级0、TIM1_UP为1、I2C2_EV/ER为2、SysTick为15，不使用DMA。IMU的14字节周期采样采用I2C中断接收，避免F1阻塞批量读取尾部的关中断等待；探测/配置保留有界事务。外设初始化独立于 `main.c`，在 `adc/gpio/i2c/tim/usart.c`；IWDG由应用层启动，默认开启，名义约2秒，调试暂停时冻结IWDG。

重新生成前备份源码和MDK-ARM工程；保持 `Keep User Code`、不删除用户独立文件、Toolchain=`MDK-ARM V5`。生成后核对 `main.c` USER CODE中的应用启动、轮询和故障处理，并恢复App分组、App/Inc、三个编译目标及scatter/启动栈配置，执行完整构建与测试。`RobotApp_Init()`、HAL回调和应用模块应保留。历史CubeIDE元数据、GCC启动汇编、syscalls.c/sysmem.c保留作迁移资料，Keil不编译它们。

验证点：`SystemCoreClock=72000000`，TIM3频率20kHz，TIM1中断周期10ms；控制ISR内不执行串口打印、ADC轮询或I2C访问。

## 4. 上电和联调

完整分步骤操作及验证点见 [docs/BRINGUP.md](docs/BRINGUP.md)，包含 ST-Link 烧录、Hello World/PWM/编码器测试、速度闭环和保护验证、3类常见问题。

```powershell
python -m pip install pyserial
python tools/robot_cli.py --port COM6 info
python tools/robot_cli.py --port COM6 monitor --seconds 10
# 先架空轮子并确认方向、编码器符号及电压
python tools/robot_cli.py --port COM6 drive --v 50 --w 0 --seconds 2
python tools/robot_cli.py --port COM6 stop
```

正常固件上电保持 DISARM，20Hz发送状态，启动日志封装在 `0x90` 帧中。正式串口是二进制流，不能用 ASCII 串口助手直接判断是否打印正常；Hello World 属于单独自检固件。

验证点：INFO报告1400 CPR、轮径54400µm、轮距110000µm；电压与万用表一致；未ARM时电机不转；速度指令停止500ms后PWM关闭并撤销ARM。

## 5. 功能与配置入口

| 文件 | 用途 |
| --- | --- |
| `App/Inc/robot_config.h` | 原型几何参数、编码器符号、PID初值、限速、电池与看门狗配置 |
| `App/Src/robot_core.c` | 无HAL的控制核心：测速、PID调度、差速解算、位姿、故障状态机 |
| `App/Src/robot_pid.c` | 位置式PID，条件抗积分饱和、积分/输出限幅 |
| `App/Src/robot_protocol.c`、`byte_ring.c` | 拆包/粘包/校验恢复、256字节接收环形缓冲 |
| `App/Src/robot_app.c` | HAL适配、10ms控制ISR、非阻塞TX队列、电压检测、状态回传 |
| `App/Src/robot_mpu.c`、`robot_imu.c` | MPU识别/初始化/退避，静止零偏校准、SI换算、姿态滤波 |
| `App/Src/board_test.c` | 第一阶段串口、编码器、占空比与10秒自检接口 |
| `tools/robot_cli.py` | STM32串口测试客户端；支持离线生成HEX帧 |
| `tools/test.ps1`、`tests/` | 主机控制/协议测试和真实应用适配层的模拟HAL测试 |

闭环默认轮径54.4mm、轮距110mm、输出轴1400计数/圈，来自原型参数，必须实车标定。PID初值 `Kp=1、Ki=2、Kd=0` 仅作调试起点，不代表已经达到速度误差<5%和1秒响应指标。最大线速度0.8m/s、轮速1.2m/s、加速度0.8m/s²、占空比95%。

保护包括：500ms无有效速度指令停车、主循环失联/控制超时、急停锁存、堵转、编码器方向/跳变异常、低压和采样故障、RX溢出停车。默认电池告警7.0V、低于6.4V持续300ms锁存停车；故障消除且DISARM/停稳后显式清除。原型STBY始终高，调试器暂停CPU时PWM外设可能继续运行，应先DISARM再暂停或断开电机功率。

## 6. 接口与交付边界

[通信协议](docs/PROTOCOL.md)定义命令、字段单位、故障位、ACK、IMU/MOTION遥测及网关会话/序号/绝对有效期。沿用AA55累加和与原有v1帧，新功能使用新命令，不兼容原型ROS短帧。[ESP32 micro-ROS对接契约](docs/ESP32_MICROROS.md)给出WSL2→Agent→ESP32→STM32的消息映射、坐标、时戳、断连与重连处理；本轮不生成ESP32工程。

[参考与设计记录](docs/REFERENCE_NOTES.md)说明本地原型复用及与泰山派版本的差异。[需求与验收矩阵](docs/STM32_ACCEPTANCE.md)对应整个STM32任务。实物烧录、PID/几何/IMU安装标定、波形/电流与30分钟运行尚待实车验收，不能用主机模拟替代。

IMU缺失不阻止底盘运行；上电静止DISARM约2秒完成零偏校准。默认纯轮速里程，确认安装轴后才选择融合；六轴yaw是相对积分，不能提供绝对航向。所有配置/PID及融合选择均有明确入口，RAM修改复位恢复默认。

当前原型IMU安装映射为车体X=传感器Y、车体Y=−传感器X、车体Z=传感器Z（配置2/−1/3）。抬车头应主要改变pitch，抬左侧应主要改变roll；烧录后及改变安装方向后按BRINGUP第11节复核。

```powershell
python tools/robot_cli.py --port COM6 imu
python tools/robot_cli.py --port COM6 disable
python tools/robot_cli.py --port COM6 imu-calibrate
python tools/robot_cli.py --port COM6 fusion --mode imu
python tools/robot_cli.py --port COM6 gateway-drive --v 50 --seconds 2
```

按联调指南分别执行，校准后先静止检查，不要把上面命令当成无需等待的连续自动运动脚本。

## 7. 工程维护与可复用skill

已按[目录与分支规范](docs/development/STRUCTURE.md)分离生成代码和应用代码。首次使用运行环境检查，日常改动运行Verify，交付时运行Release；详见[脚本与skill使用说明](docs/development/WORKFLOW.md)。

```powershell
.\tools\workflow.ps1 -Action Doctor
.\tools\workflow.ps1 -Action Verify
.\tools\workflow.ps1 -Action Release
.\tools\install_skill.ps1
```

本项目skill源码在 `skills/stm32-robot-base/`；安装后可在支持的会话中使用 `$stm32-robot-base`。产物在 `artifacts/firmware/`，工程包在 `artifacts/packages/`，日志在 `build/logs/`。源码变化后旧固件会被标为stale，直接Package不会跳过检查。
