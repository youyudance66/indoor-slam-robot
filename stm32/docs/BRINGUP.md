# 底板烧录与分步验收

当前交付是STM32软件与验证工具。下述步骤用于实物验收；编译、单元测试和电机模型模拟结果不等于已完成实车验收。

## 1. 核对供电、接线和参数

按根目录README引脚表核对：A/右=PA6 PWM、PA4/PA3方向、PA0/PA1编码器；B/左=PB0 PWM、PA5/PA7方向、PB6/PB7编码器。使用2S锂电，电池输入不能接到MCU的3.3V脚。USART采用3.3V电平并共地；编码器输入电压应与MCU匹配。

TB6612 STBY直接接3.3V，PB5没有电机使能功能。首次调试把车轮架空，随时能断开电机功率。暂停CPU可能让PWM继续保持，先DISARM再暂停。软件急停不能替代硬件断电。

配置入口 `App/Inc/robot_config.h`：轮径54.4mm、轮距110mm、CPR1400为原型名义值；PID和低压阈值为初始软件配置。

验证点：无短路、3.3V正常；编码器左右对应；实际MCU是F103C8T6/8MHz晶体，STBY实物连接已核对。

## 2. 编译和选择固件

按README用Keil5打开 `MDK-ARM/mydesign.uvprojx`，选择ARM Compiler 6.7，Rebuild所需目标。普通应用使用 `artifacts/firmware/mydesign-release.hex` 或 `artifacts/firmware/mydesign-debug.hex`。自检使用 `artifacts/firmware/mydesign-debug-selftest.hex`，它不运行PID和通信协议；三个Keil目标分别为Release、Debug、SelfTest。

```powershell
.\tools\build.ps1 -Configuration Release
.\tools\build.ps1 -Configuration Debug -SelfTest
# 普通应用与自检独立输出；烧录普通固件才会恢复运行模式
.\tools\build.ps1 -Configuration Debug
```

验证点：0错误0警告；没有旧RCT6/xE宏、FreeRTOS任务、TIM6时基或重复启动文件。C8 Flash=64KB、RAM=20KB。

## 3. ST-Link烧录

1. BOOT0=0，目标板正常供电。SWDIO→PA13、SWCLK→PA14、GND→GND，建议NRST→NRST；VTref→板上3.3V，探针供电能力以其说明为准。
2. Keil选择Debug或Release目标，`Options for Target → Debug`，选择 `ST-Link Debugger`；Settings内Port选SW，初始频率1MHz，接NRST时使用硬件复位/Connect under Reset。探针序列号和窗口设置保存在本机，不随工程复制。
3. `Utilities`选择ST-Link，勾选使用Debug驱动；Flash Download添加对应STM32F10x Medium-density算法（常见名称STM32F10x 128kB Flash，算法覆盖该系列，不改变本工程64KB容量），勾选Program/Verify/Reset and Run。Rebuild后用 `Flash → Download`（F8）烧录；调试用Start/Stop Debug Session（Ctrl+F5），再Run。AXF在 `MDK-ARM/Objects-Debug/mydesign-debug.axf` 或对应Release目录。
4. 或用STM32CubeProgrammer连接SWD，选HEX下载并Verify，复位运行；BIN必须指定起始地址 `0x08000000`。

验证点：读取器件成功、写入及校验成功、可停在main并继续运行。正式使用Release或普通Debug，勿把自检版用于闭环运行。

## 4. 第一阶段Hello World、编码器及PWM复测

1. 电机功率断开，编码器逻辑仍供电。USB-TTL RX→PA9、TX→PA10、GND共地，串口115200/8N1/无流控。
2. 烧录 `artifacts/firmware/mydesign-debug-selftest.hex`，串口先打开后按Reset。
3. 应收到 `Hello World` 和约100ms一次的 `ENC L(TIM4)=... R(TIM2)=...`，共100次；初值32768，手转对应轮检查增减。
4. 示波器量PB0：20kHz/25%；PA6：20kHz/75%。周期50µs，高电平约12.5µs/37.5µs。该自检不驱动方向GPIO，验证的是MCU输出脚，不能据此判断电机已运动。
5. 约10秒后输出 `Self-test complete; PWM=0%`；发送耗时会使时长略长。确认两路归零，随后烧回普通固件。

验证点：文字正确、只有对应轮计数变化、正反转增减相反、波形频率占空比正确且到时归零。TI12的Rising配置表示不反相，仍是AB双边沿四倍频，不要改为Both Edges。

保留API：`Board_Print()`、`Encoder_Read()`、`Encoder_PrintTest()`、`PWM_SetDuty(left_permille,right_permille)`，占空比0..1000。仅供自检模式使用；正式应用由控制层独占PWM及USART，不能并行调用这些测试输出接口。

## 5. 正常应用协议与电压验证

关闭串口助手，安装Python串口依赖，再运行：

```powershell
python -m pip install pyserial
python tools/robot_cli.py --port COM6 info
python tools/robot_cli.py --port COM6 monitor --seconds 10
python tools/robot_cli.py --port COM6 status
```

工具默认115200，替换COM6为实际端口。正式固件日志是0x90帧，工具会打印LOG；普通ASCII终端看到二进制属于正常现象。INFO应报告CPR1400、轮径54400µm、轮距110000µm、10ms控制、20kHz PWM。

STATUS初始应配置有效、电池有效、ARM=0、faults=0、PWM=0；超时位上电为1。无锁存故障时蓝灯亮（待机/ARM均如此），锁存故障时红灯亮；ARM状态读取协议字段。绿灯接充电STAT，不受STM32控制。万用表测电池并比较battery_mv，理论：`Vbat=ADC/4095×Vdda×3`，采样每100ms取8次均值，ADC采样时间239.5周期。

如有偏差，先实测Vdda、分压电阻，再调整 `ROBOT_BATTERY_VDDA_MV` 和 `ROBOT_BATTERY_CALIBRATION=实测电池电压/原显示电压`。仅USB供逻辑、PA2没有电池电压时默认会报电池故障，不能ARM；可先做自检，不应为了整车运行绕过电池保护。

验证点：收发正常、ACK成功、诊断错误不持续增加，电压校准后误差满足项目所需测量精度。ADC饱和/零值或转换失败会锁存采样故障。

## 6. 编码器符号及每圈计数

保持DISARM，执行zero清里程后手转两轮：

```powershell
python tools/robot_cli.py --port COM6 disable
python tools/robot_cli.py --port COM6 zero
python tools/robot_cli.py --port COM6 monitor --seconds 20
```

按车体前进方向转动A轮，应只有counts_right增加；B轮只有counts_left增加。反向转动计数减少。若符号相反，在配置中改对应 `ROBOT_*_ENCODER_SIGN=-1`，重新编译烧录再查。不要在闭环接反的情况下用增大PID补偿。

输出轴转10圈，取计数绝对变化/10，应接近1400计数/圈。1400已包含 `7×50×4`，不要再乘4。计数器自由运行，每10ms用16位模差分跨回绕；初始32768，不按周期清零，累计量内部64位。

验证点：对应正确、前进为正、每圈CPR正确；均匀转动无异常跳变。单次采样真实位移必须小于32768计数。

## 7. 架空低速闭环与转向

确认电压正常、编码器符号正确、轮子可自由转动后，恢复电机功率：

```powershell
python tools/robot_cli.py --port COM6 drive --v 50 --w 0 --seconds 2
python tools/robot_cli.py --port COM6 drive --v -50 --w 0 --seconds 2
python tools/robot_cli.py --port COM6 drive --v 0 --w 500 --seconds 2
```

drive自动ARM、20Hz发命令，退出时发送零速度并DISARM。当前电机极性为右-1、左+1，正速度对应PA4低/PA3高、PA5高/PA7低；应验证两轮实际均使车体前进。正角速度时B/左轮反转、A/右轮正转。换向留一个10ms中性周期，避免CCR预装载中的旧占空比带入新方向。

若实际电机安装使正转方向相反，先断开功率修正电机接线，或修改 `robot_config.h` 的 `ROBOT_LEFT_MOTOR_SIGN` / `ROBOT_RIGHT_MOTOR_SIGN`（仅允许+1/-1），重新编译烧录。电机极性只改变GPIO电气方向；如果已手转确认前进计数为正，保持对应ENCODER_SIGN=+1。出现ENCODER故障时优先查符号、CPR、接触和噪声。

2026-11-06首次台架正速度50mm/s测试，右轮反馈速度为负，faults=256（0x0100），两路PWM归零、红灯亮；与已确认的手转前进计数为正相矛盾，因此将右电机极性改为-1。故障发生前左轮PWM最高约9%，有少量正计数，当时不能据此判断左电机损坏。保持方向保护及PID起始值后，新版50mm/s、1秒复测中，用户确认两轮均向前、保持蓝灯；最后一帧轮速左32、右25mm/s，faults及通信/控制错误计数均为0。随后独立查询确认DISARM、目标/轮速/PWM均为0、faults=0。

随后-50mm/s、1秒测试确认两轮均后退、保持蓝灯，右侧起转较晚；用户确认两轮完全悬空且无外物接触。保持参数延长后退测试至5秒，最后2秒的9个状态样本平均轮速左-49.6、右-49.1mm/s，平均PWM幅值约10.1%/11.0%；全程faults=0，UART错误累计数保持1且未新增，其余通信/控制错误计数为0。测试后独立查询确认DISARM、两轮目标/轮速/PWM为0。该数据支持闭环在起转后接近目标，但仍有起转延迟；速度结果基于名义CPR/轮径，不能替代实际速度标定。前进稳定速度、起步同步、转向及停车时延仍待实测。

验证点：左右对应、前后/左转方向正确、速度反馈与目标同号；退出命令后PWM为0、ARM=0，无非预期运动。此阶段只检查可控运动，不验收最高车速。

## 8. PID与几何标定

默认位置式PID按秒积分，积分限幅0.5、输出限幅±0.95、速度滤波alpha0.35。先降低Ki到0，从小Kp逐步增加到跟随稳定，再少量加入Ki消除稳态误差；Kd初始0，必要时再启用测量微分。

```powershell
python tools/robot_cli.py --port COM6 disable
python tools/robot_cli.py --port COM6 pid --wheel both --kp 1.0 --ki 0.0 --kd 0.0
python tools/robot_cli.py --port COM6 drive --v 100 --seconds 3
```

左右可单独调参；每次修改都先DISARM。串口PID仅RAM有效，定型后写回配置文件。先架空再低速落地，逐级测试50/100/200mm/s并记录稳态误差、超调和电流，不直接跳到800mm/s。

轮径可用 `新轮径=原轮径×实测直线距离/里程计距离` 校正；CPR先独立确认。轮距用 `新轮距=原轮距×里程计旋转角/实测旋转角` 校正，左右多圈平均，避免轮胎打滑。位姿用双轮弧段积分，不会自动修正打滑或地面误差。

验证点：在所需电池电压/载荷下，速度稳态误差<5%，阶跃1秒内稳定等指标须用实测记录验收。当前默认加速度0.8m/s²，0→0.8m/s斜坡本身需1秒；最高速阶跃指标需结合机械能力和斜坡策略调参，不能据此直接宣称达标。

## 9. 保护验证与恢复

| 项目 | 操作 | 验证点 |
| --- | --- | --- |
| 500ms超时 | 低速运行时强制结束客户端进程，或用自定义发送器只发一次速度；持续查询不能续命 | 最后一条有效速度约500ms后PWM关闭、ARM=0；再次需ARM。正常Ctrl+C会先主动停车，不用于量超时 |
| 急停锁存 | 低速时由当前发送器发送 `AA 55 04 00 03`；独立测试可用CLI stop | 立即停PWM、faults含0x0002、重复ARM被拒绝 |
| 堵转 | 使用限流电源，短时间受控限制单轮转动，避免持续大电流 | 目标>50mm/s、占空比>35%、实测<10mm/s持续800ms后锁存对应轮故障 |
| 低压 | 用可调限流电源模拟2S输入，渐降至低于6.4V | 持续300ms锁存0x0010；7.0V以下告警，电压恢复不自动运动 |
| 主循环异常 | 调试测试仅阻止主循环、保留TIM1中断 | 超过100ms由ISR停车；IWDG名义约2秒复位。全CPU暂停不等价于该测试 |
| 长时运行 | 已标定后，在安全场地逐级加速、正反转、串口持续交互30分钟 | 无异常复位/失控，状态计数受控，检查器件温升、电流及供电 |

串口不能被多个进程同时占用。要在drive过程中发急停，应让同一个发送器发送；若先Ctrl+C再单独运行stop，验证的是停车后的锁存，不是运动中急停时延。

若uart_errors增加，查看CLI的 `LOG: UART RX n=... flags=0x...`：08表示接收溢出，应同时排查中断延迟和数据突发；02/04表示噪声/帧错误，应核对共地、电平、波特率、接触和走线。不能仅凭错误总数认定电机干扰。日志在恢复前保存错误位、由主循环限频发送；突发时仅展示最近一次原因。2026-11-06静止9字节查询对照捕获6次0x08，确认类型为ORE。现将IMU的14字节采样改为中断接收，移除F1阻塞批量读取尾部的关中断等待风险，是否消除实物ORE仍待相同条件复测。

IMU保持100kHz总线、100Hz启动周期；接收缓冲区驻留RobotMPU，回调只发布完成时间/结果，主循环处理样本。10ms未完成或出现I2C错误时取消当前接收，屏蔽并清理I2C2事件/错误中断、复位外设后退避1秒再探测；取消/完成互斥，不重复使用活动缓冲区。接收开始及消费时均须静止才计入零偏校准。CubeMX再生后核对I2C2_EV/ER优先级2、NVIC使能和HAL中断入口；结构检查也会检出遗漏。

故障恢复：消除机械/电气原因→DISARM→停稳→恢复电压至少6.6V→clear→读status确认faults=0→重新ARM并发送速度。原型STBY保持高，软件停车不是硬件断使能。

```powershell
python tools/robot_cli.py --port COM6 disable
python tools/robot_cli.py --port COM6 clear
python tools/robot_cli.py --port COM6 status
```

## 10. 三个常见问题

| 问题 | 排查顺序 | 恢复验证点 |
| --- | --- | --- |
| 编译报错 | 打开MDK-ARM/mydesign.uvprojx；确认Compiler6.7及STM32F1xx_DFP已安装、App/Inc与HAL头路径、USE_HAL_DRIVER/STM32F103xB宏、64KB scatter、ARM启动文件；不编译GCC启动/syscalls/sysmem。缺符号时查对应源及HAL模块；Rebuild；许可/容量错误查看实际工具提示 | 三目标均0错误0警告，Flash/RAM不越界 |
| 烧录失败 | 查供电/共地/PA13/PA14/BOOT0；关闭占用探针的软件，检查ST-Link驱动/固件；SWD降到100kHz～1MHz；接NRST后Connect Under Reset，确认保留SWD | 能读器件、下载校验成功、复位运行 |
| 串口无输出 | RX接PA9/TX接PA10、3.3V、共地、115200/8N1、正确COM；关闭其他串口进程；区分正常二进制与自检ASCII；Resume后复位，检查Error_Handler、8MHz HSE、72MHz和SysTick；示波器测PA9 | 自检Hello World；正常模式INFO/STATUS能被CLI解码，ACK成功 |

## 11. IMU与融合验证（1.1.0）

1. 本项目使用用户选定的MPU6050。断电连接：PB10=SCL、PB11=SDA，3.3V及共地；AD0接GND时7位地址0x68，接3.3V时0x69，不悬空。确认SCL/SDA有合适的3.3V上拉（模块已带上拉时先核对，裸芯片可从4.7kΩ起选）。驱动自动探测两地址，MPU6050的WHO_AM_I均为0x68；INT不使用，100Hz采集在主循环完成。驱动保留MPU6500兼容，但当前实物验收按MPU6050进行。
2. 烧录正常固件，上电保持小车静止且DISARM至少3秒；运行 `python tools/robot_cli.py --port COM6 imu`。验证点：83 flags bit0/1/2均置位，calibration_samples=200；平放z加速度约9.80665m/s²，gyro接近0，温度合理。flags=0表示无设备；检查地址、供电、上拉、型号及I2C错误计数，缺IMU仍可调底盘。

   零偏校准只估计陀螺仪偏置，不校正加速度。静止加速度模长判定采用8.8～10.8m/s²，与姿态修正的有效重力区间一致，以容纳尚未标定的加速度偏差；仍要求DISARM、编码器静止、各轴角速度幅值不超过0.10rad/s，连续200个样本并通过角速度方差检查。实车曾静止读到模长约10.40m/s²，旧9.3～10.3区间使样本反复清零；即使新版陀螺仪校准成功，该加速度偏差仍需单独记录和标定，不能当作加速度精度验收通过。

3. 单独手转/倾斜检查方向：车体+x前、+y左、+z上，平面逆时针gyro_z为正。安装不同则修改robot_config.h的有符号轴映射（三轴须右手），重新构建/烧录。验证点：六轴方向、roll/pitch一致；yaw是相对角，会漂移，不能当磁北航向。

   当前原型采用车体轴`X=传感器Y、Y=−传感器X、Z=传感器Z`，即`ROBOT_IMU_AXIS_X=2、Y=−1、Z=3`。2026-11-08两次明确抬车头的日志在旧恒等映射下主要表现为正roll、正ay，结合已验证的逆时针正gyro_z及平放正az，确定需要绕Z旋转水平轴，保留右手坐标。新版烧录后应复测：抬车头时pitch相对平放值减小，抬左侧时roll增大，放回后回到各自基线附近；这只是安装方向检查，不证明倾角或加速度精度。更换安装方向后重新核对，不能照搬该映射。
4. 确认静止后可用 `imu-calibrate`重新校准，再等samples达到200；运动会重新计数。先 `disable`/停稳，再 `fusion --mode imu`。验证点：83 bit4表请求融合、bit5实际融合；84 bit2实际融合，位姿连续。未校准/过期/倾斜时启用返回ACK3。
5. 架空低速或静态手转测试，观察轮速/gyro选定角速度；拔下IMU仅在合适的测试接线和安全条件下进行。验证点：无新样本100ms内退出融合、回退轮速，位姿不重置；本驱动读失败时会立即标记无效并退避1秒重探测。重新识别后保持DISARM静止重新校准；需要重新静止校准时先停车。请求模式会保留，监视实际融合位，六轴融合不能消除所有打滑或长期偏航漂移。
6. `fusion --mode wheel`恢复默认纯轮速。模式/PID/零偏只在RAM，上电重新校准；要ROS侧做滤波融合时，先明确两侧观测来源，见ESP32_MICROROS.md。

## 12. ESP32网关接口台架验证

1. ESP未接管UART时，通过USB-TTL运行 `python tools/robot_cli.py --port COM6 gateway-drive --v 50 --w 0 --seconds 2`。CLI先DISARM并建立0A会话，再通过07主动取得MOTION控制采样时戳，确认新鲜后才03 ARM及发送09，避免握手ACK早于首帧周期MOTION时启动失败。验证点：会话、查询、ARM和速度ACK成功，20Hz更新，结束零速度/DISARM，等实际轮子停稳再退出会话。MOTION缺失或超过200ms仍拒绝运动；若退出未确认，可停稳后 `gateway-close`；旧drive在会话激活时非零命令会被拒绝。
2. 用同一串口发送器构造09：同session/sequence重复、反序号、过期deadline、未来超过500ms、错session。验证点：ACK2或3，无效帧不续命；首个序号任意，65535→0合法。主机测试已覆盖这些路径，实物需核PWM和ARM状态。
3. 最后一次09给300ms期限，之后只查询，不再送速度。验证点：期限到达后在下一个10ms控制周期停车并撤ARM；与旧01的500ms超时区分。串口发送器正常退出会主动停车，测超时要停止发送而保留观测。
4. 后续ESP32接管UART，按ESP32_MICROROS.md分别测试WiFi掉线、Agent退出、WSL2上游停止cmd_vel、ESP复位、STM32复位。验证点：缓存速度失效、旧期限不被重发延长、重连不自动ARM；只能由新的操作和新命令恢复。此步是系统集成实测，本轮没有宣称已验证WiFi/ROS链路。
