# 底板硬件复核记录

复核日期：2026-10-23。依据[泰山派ROS小车项目页](https://oshwhub.com/32_haozi/taishan-pie-ros-trolley)（页面标示更新于2026-03-27）、用户本地TspRosCar仓库 `5.Docs/Images/` 下的电机驱动、电源、充电、通信端口及上位机控制电路原图，并对照本工程IOC和HAL初始化。用户最新确认IMU选用MPU6050。此记录为资料与软件核对，不代表已测量实物PCB通断或完成烧录。

## 1. 引脚和供电结论

| 功能 | 原型接线 / 本项目配置 | 核对结果 |
| --- | --- | --- |
| MCU | STM32F103C8T6，Flash64KB、RAM20KB | 图中U6型号一致 |
| USART1 | PA9（封装30脚）=TX，PA10（31脚）=RX | 原图网名、IOC、HAL方向一致；115200/8N1 |
| A轮/右轮PWM | PWMA=PA6/TIM3_CH1 | 一致；20kHz为本工程配置 |
| B轮/左轮PWM | PWMB=PB0/TIM3_CH3 | 一致；不使用旧PA8/PA11方案 |
| A轮方向 | AIN1=PA4、AIN2=PA3 | 一致 |
| B轮方向 | BIN1=PA5、BIN2=PA7 | 一致 |
| A轮编码器 | PULSE_A2=PA0/TIM2_CH1、PULSE_A1=PA1/TIM2_CH2 | 一致；TI12四倍频 |
| B轮编码器 | PULSE_B1=PB6/TIM4_CH1、PULSE_B2=PB7/TIM4_CH2 | 一致；TIM4，不能用TIM3映射这两个脚 |
| TB6612FNG | VM接5V、VCC接3.3V、STBY硬接3.3V | 一致；PB5没有使能作用 |
| 编码器接口 | CN1/CN2给出3.3V、GND及两相信号 | 按信号名核对电机线序，不能照搬线色 |
| 电池采样 | PA2/ADC1_IN2；R3上200kΩ、R9下100kΩ | 分压比3，2S满电8.4V时ADC输入约2.8V |
| 电源 | 2S锂电；ME3118降5V、ME6211降3.3V | 项目正文与电源/充电图一致 |
| MPU6050 | PB10/I2C2_SCL、PB11/I2C2_SDA、3.3V、GND | 型号为用户选定；原型图仅标MPU_SCL/MPU_SDA网络 |
| 调试 | PA13/SWDIO、PA14/SWCLK，BOOT0经10kΩ下拉 | 与SWD配置一致 |
| 时钟 | 本工程及原型软件采用HSE8MHz→PLL×9 | MCU裁图仅见OSC-IN/OUT网络，晶体频率仍须核对实物/完整BOM |

A=右、B=左沿用原型软件约定；实际前进方向、编码器符号、轮径54.4mm、轮距110mm和1400计数/圈仍须按BRINGUP实车确认。页面列N20电机额定6V/300RPM，而原型驱动VM为5V；软件0.8m/s限值不等于已验证的实际最高速度。

## 2. 串口连接器X2

| X2脚号 | 原图信号 | STM32/ESP接法 |
| --- | --- | --- |
| 1 | +5V | 电源；不能接ESP的3V3或UART信号脚 |
| 2 | USART1_TX | PA9输出→ESP UART RX |
| 3 | USART1_RX | PA10输入←ESP UART TX |
| 4 | GND | 共地 |

外壳焊脚接GND。脚号以原图符号及实物焊盘为准，插头正反面会改变目视顺序。MCU图中上方31脚PA10接RX、下方30脚PA9接TX，不能因相邻文字误读而交换固件方向。底板Type-C接充电芯片，不是STM32 USB串口。若ESP独立USB供电，X2-1先不连接；需要由底板供电时按ESP开发板电源规格设计。

## 3. 状态灯修正

原型U9为共阳灯，红色经LED_R接PB13、蓝色经LED_B接PB14，均低有效；绿色经STAT接充电管理芯片。MCU上的PB12虽标LED_G，但该网络未连接U9绿色端。

本工程已修正为无锁存故障亮蓝、锁存故障亮红，PB12保持高；待机与ARM都亮蓝，实际使能状态读取STATUS帧。绿灯由充电硬件控制，不能用来验证ARM。Core中保留的LED_G引脚名不表示它连接实物绿灯。

## 4. MPU6050接线和验证

1. 断电连接VCC=3.3V、GND、SCL=PB10、SDA=PB11。SCL/SDA上拉到3.3V，先确认模块是否自带上拉；INT不使用。
2. AD0接GND选7位地址0x68，接3.3V选0x69，不悬空。现有驱动自动探测两地址；读取寄存器0x75的WHO_AM_I应为0x68，不能把地址0x69误当WHO值。
3. I2C2为100kHz，采集100Hz，±2g、±500°/s。上电保持DISARM且静止至少3秒，运行 `python tools/robot_cli.py --port COM6 imu`，检查识别、200样本零偏校准、静置加速度约1g及角速度接近0。
4. 按车体+x前、+y左、+z上核对安装轴，逆时针转动gyro_z应为正，再启用融合。默认纯轮速；未连接/未校准IMU时不会输出有效IMU数据，底盘仍可按轮速工作。完整实物验收见BRINGUP第11节。

资料只能确认总线安排；用户选型、软件支持与实物识别三者分别记录，不能把原型图的MPU网络当成已焊接传感器的证据。
