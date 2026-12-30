# STM32 与 ESP32 网关接口

STM32 负责轮速控制、里程计和停车保护，通过 USART1 与 ESP32-S3 交换[底板二进制帧](PROTOCOL.md)。ESP32 与电脑上的 micro-ROS Agent 通信，把底板遥测转换为 ROS 2 消息，并把速度目标转换成底板命令。网关构建和网络配置见 [ESP32-S3 网关说明](../../esp32/README.md)。

## 串口接线

| STM32 | ESP32-S3 | 信号 |
| --- | --- | --- |
| PA9（USART1_TX） | GPIO5（UART1_RX） | 底板发送 |
| PA10（USART1_RX） | GPIO4（UART1_TX） | 底板接收 |
| GND | GND | 共地 |

串口使用 115200 baud、8N1 和 3.3 V 逻辑电平。接插件的 5 V 是供电引脚，接线前应按实际板卡丝印或原理图确认脚序。测试时，USB 转串口与 ESP32 的 TX 不能同时连接到 STM32 的 RX。雷达使用 ESP32 的独立 UART2。

## 消息映射

| ROS 2 接口 | 底板帧 | 处理 |
| --- | --- | --- |
| `/robot/cmd_vel_stamped` · `geometry_msgs/TwistStamped` | `0x09` 速度命令 | 使用 `base_link` 下的 `linear.x` 和 `angular.z`，从 m/s、rad/s 转换为 mm/s、mrad/s。 |
| `/odom` · `nav_msgs/Odometry` | `0x84` 运动遥测 | 位姿在 `odom` 坐标系，速度在 `base_link` 坐标系；毫米和毫弧度转换为 SI 单位。 |
| `/imu/data_raw` · `sensor_msgs/Imu` | `0x83` IMU 遥测 | 发布 `imu_link` 下的加速度与角速度；加速度由 mg 转为 m/s²，角速度由 mrad/s 转为 rad/s。 |
| `/battery_state` · `sensor_msgs/BatteryState` | `0x81` 底板状态 | 电压由 mV 转为 V。 |
| `/diagnostics` · `diagnostic_msgs/DiagnosticArray` | 底板与网关状态 | 用于检查链路、控制和遥测。 |

ROS 消息发布见 [`ros_probe.c`](../../esp32/main/ros_probe.c)，消息字段填充见 [`ros_messages.c`](../../esp32/main/ros_messages.c)。底盘串口入口见 [`uart_probe.c`](../../esp32/main/uart_probe.c)。

## 速度有效期与停车

使能时网关先建立底板会话，再发送 ARM。`0x09` 帧携带会话号、递增序号和以底板单调时钟为基准的绝对失效时间；重发已有命令不会延长原期限。网关检查带时戳速度消息与底板遥测的新鲜度，底板独立检查会话、序号和有效期。链路中断或命令过期时停止输出；恢复连接后需要新的使能操作。实现见 [`control_gate.c`](../../esp32/main/control_gate.c)，台架检查见[烧录与联调](BRINGUP.md)。
